// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "sensor_scan_generation/sensor_scan_generation.hpp"

#include <chrono>
#include <cmath>

#include "pcl_ros/transforms.hpp"
#include "tf2_ros/create_timer_ros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sensor_scan_generation
{

namespace
{

constexpr double kPositionJitterThreshold = 0.002;
constexpr double kYawJitterThreshold = 0.002;

double normalizeAngle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

// Nav2's base_footprint is a planar frame.  Point-LIO estimates a full 6DoF
// pose for the tilted lidar, but passing its z/roll/pitch noise to the planar
// robot frame makes the robot model bob relative to a 2D map.
tf2::Transform planarize(const tf2::Transform & transform)
{
  tf2::Transform planar = tf2::Transform::getIdentity();
  const auto & origin = transform.getOrigin();
  planar.setOrigin(tf2::Vector3(origin.x(), origin.y(), 0.0));
  tf2::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, tf2::getYaw(transform.getRotation()));
  planar.setRotation(rotation);
  return planar;
}

// Point-LIO still has millimetre-level XY and yaw noise after planarization.
// Keep that noise from moving the RViz model while the robot is stationary,
// while allowing any meaningful motion to pass through unchanged.
tf2::Transform suppressJitter(const tf2::Transform & transform, bool robot_frame)
{
  static tf2::Transform last_chassis_transform;
  static tf2::Transform last_robot_transform;
  static bool chassis_initialized = false;
  static bool robot_initialized = false;
  auto & last_transform = robot_frame ? last_robot_transform : last_chassis_transform;
  auto & initialized = robot_frame ? robot_initialized : chassis_initialized;

  if (!initialized) {
    last_transform = transform;
    initialized = true;
    return transform;
  }

  const auto & origin = transform.getOrigin();
  const auto & last_origin = last_transform.getOrigin();
  const double dx = origin.x() - last_origin.x();
  const double dy = origin.y() - last_origin.y();
  const double yaw_delta = normalizeAngle(
    tf2::getYaw(transform.getRotation()) - tf2::getYaw(last_transform.getRotation()));

  if (std::hypot(dx, dy) < kPositionJitterThreshold && std::abs(yaw_delta) < kYawJitterThreshold) {
    return last_transform;
  }

  last_transform = transform;
  return transform;
}

}  // namespace

SensorScanGenerationNode::SensorScanGenerationNode(const rclcpp::NodeOptions & options)
: Node("sensor_scan_generation", options)
{
  this->declare_parameter<std::string>("lidar_frame", "");
  this->declare_parameter<std::string>("base_frame", "");
  this->declare_parameter<std::string>("robot_base_frame", "");
  this->declare_parameter<bool>("publish_tf", true);
  // 方案 §4.1.1：实车把 robot_base_frame 换成 gimbal_yaw 之后，`lidar -> robot_base_frame`
  // 是一段**固定外参**（gimbal_yaw -> livox_frame -> livox_imu），可以开机查一次就缓存；
  // 而 `lidar -> base_frame`（gimbal_yaw -> base_link）要经过关节角，关节角断流时必然查不到。
  // 打开本参数后：前者只查一次，后者失败只跳过 odom->base_link 的 TF 并告警，/odometry 照常发。
  // 默认 false = 保持仿真/旧链行为完全不变（每帧查两次，任一失败整帧跳过）。
  this->declare_parameter<bool>("cache_robot_base_transform", false);
  // 方案 §4.1 补漏：TF 树可以反转（URDF gimbal_is_root，云台为根、底盘挂末端）。
  // 打开后直接发 odom -> robot_base_frame，**不再**碰 base_frame 的 TF。
  this->declare_parameter<bool>("publish_robot_base_tf", false);
  this->declare_parameter<double>("max_sample_gap", 0.20);
  this->declare_parameter<double>("max_position_jump", 0.75);
  this->declare_parameter<double>("max_yaw_jump", 1.20);
  const auto external_odom_frame = this->declare_parameter<std::string>("external_odom_frame", "");

  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("publish_tf", publish_tf_);
  this->get_parameter("cache_robot_base_transform", cache_robot_base_transform_);
  this->get_parameter("publish_robot_base_tf", publish_robot_base_tf_);
  this->get_parameter("max_sample_gap", max_sample_gap_);
  this->get_parameter("max_position_jump", max_position_jump_);
  this->get_parameter("max_yaw_jump", max_yaw_jump_);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  pub_laser_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sensor_scan", 2);

  rmw_qos_profile_t qos_profile = {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false};

  laser_cloud_sub_.subscribe(this, "registered_scan", qos_profile);
  if (!external_odom_frame.empty()) {
    // 外部真值节点管理 odom 及其 TF；异步等待与雷达严格同时间戳的 TF，避免误配成相近时刻的里程计位姿。
    tf_buffer_->setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
        get_node_base_interface(), get_node_timers_interface()));
    cloud_tf_filter_ = std::make_unique<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>>(
      laser_cloud_sub_, *tf_buffer_, external_odom_frame, 4, get_node_logging_interface(),
      get_node_clock_interface(), std::chrono::milliseconds(150));
    cloud_tf_filter_->registerCallback(
      [this, external_odom_frame](const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud) {
        publishCloudAtStamp(cloud, external_odom_frame);
      });
    return;
  }

  pub_chassis_odometry_ = this->create_publisher<nav_msgs::msg::Odometry>("odometry", 2);
  odometry_sub_.subscribe(this, "lidar_odometry", qos_profile);

  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(100), odometry_sub_, laser_cloud_sub_);
  sync_->registerCallback(std::bind(
    &SensorScanGenerationNode::laserCloudAndOdometryHandler, this, std::placeholders::_1,
    std::placeholders::_2));
}

void SensorScanGenerationNode::publishCloudAtStamp(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud,
  const std::string & odom_frame)
{
  try {
    const auto stamped = tf_buffer_->lookupTransform(
      odom_frame, cloud->header.frame_id,
      rclcpp::Time(cloud->header.stamp, this->get_clock()->get_clock_type()));
    tf2::Transform transform;
    tf2::fromMsg(stamped.transform, transform);
    sensor_msgs::msg::PointCloud2 out;
    pcl_ros::transformPointCloud(odom_frame, transform, *cloud, out);
    pub_laser_cloud_->publish(out);
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Scan TF unavailable: %s", exception.what());
  }
}

void SensorScanGenerationNode::laserCloudAndOdometryHandler(
  const nav_msgs::msg::Odometry::ConstSharedPtr & odometry_msg,
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & pcd_msg)
{
  tf2::Transform tf_lidar_to_chassis;
  tf2::Transform tf_odom_to_chassis;
  tf2::Transform tf_odom_to_robot_base;
  tf2::Transform tf_odom_to_lidar;

  tf2::fromMsg(odometry_msg->pose.pose, tf_odom_to_lidar);

  // TF 查询失败时明确放弃本次输出：既不用单位变换伪装成有效定位，也不发布错误的
  // odom->base_link，避免规划器把失效状态继续用于控制（方案 §2.3 修正项 4）。
  bool used_latest = false;
  std::string tf_error;
  // `lidar -> robot_base_frame`：默认每帧都查（仿真/旧链行为不变）；打开
  // cache_robot_base_transform 后它是固定外参，查一次就缓存（方案 §4.1.1）。
  const bool robot_base_cached = cache_robot_base_transform_ && robot_base_transform_cached_;
  if (!robot_base_cached) {
    if (!getTransform(
          lidar_frame_, robot_base_frame_, pcd_msg->header.stamp, tf_lidar_to_robot_base_,
          used_latest, tf_error)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "跳过本次里程计/TF 输出：%s <- %s 查询失败 (%s)", lidar_frame_.c_str(),
        robot_base_frame_.c_str(), tf_error.c_str());
      last_transform_used_latest_ = false;
      return;
    }
    if (cache_robot_base_transform_) {
      robot_base_transform_cached_ = true;
      RCLCPP_INFO(
        this->get_logger(), "已缓存固定外参 %s <- %s（之后不再逐帧查询）",
        robot_base_frame_.c_str(), lidar_frame_.c_str());
    }
  }
  bool chassis_used_latest = false;
  // 缓存模式下这条查询只是"给 RViz 画底盘"用的**可选**项，而 tf2 在目标帧根本不存在时
  // 也会等满 timeout（实测 0.5 s/帧，直接把 /odometry 拖到 2 Hz）。所以给它一个很短的
  // 超时：关节角断流时宁可这一帧丢 TF，也不能拖慢导航依赖的 /odometry。
  //
  // publish_robot_base_tf=true（TF 树反转）时**根本不查** base_frame：`base_link` 现在是
  // `gimbal_yaw` 的子节点，它的位姿由 /joint_states 给出，本节点不该再发 odom->base_link。
  const double chassis_tf_timeout = cache_robot_base_transform_ ? 0.02 : 0.5;
  const bool have_chassis_tf = !publish_robot_base_tf_ && getTransform(
    lidar_frame_, base_frame_, pcd_msg->header.stamp, tf_lidar_to_chassis, chassis_used_latest,
    tf_error, chassis_tf_timeout);
  if (!have_chassis_tf && !publish_robot_base_tf_) {
    if (!cache_robot_base_transform_) {
      // 仿真/旧链：保持原行为 —— 缺 base_frame 就整帧跳过。
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "跳过本次里程计/TF 输出：%s <- %s 查询失败 (%s)", lidar_frame_.c_str(), base_frame_.c_str(),
        tf_error.c_str());
      last_transform_used_latest_ = false;
      return;
    }
    // 实车（方案 §4.1.1）：关节角断流时只丢 odom->base_link 的 TF，/odometry 照常发。
    // 否则导航会跟着 RViz 一起停 —— 底盘位姿本来就不该依赖关节角。
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "跳过 odom->%s 的 TF 发布：%s <- %s 查询失败 (%s)；/odometry 仍按点云频率输出",
      base_frame_.c_str(), lidar_frame_.c_str(), base_frame_.c_str(), tf_error.c_str());
  }
  last_transform_used_latest_ = used_latest || chassis_used_latest;

  tf_odom_to_robot_base = tf_odom_to_lidar * tf_lidar_to_robot_base_;
  if (have_chassis_tf) {
    tf_odom_to_chassis = tf_odom_to_lidar * tf_lidar_to_chassis;
  }

  auto robot_base_planar = planarize(tf_odom_to_robot_base);
  if (publish_robot_base_tf_) {
    // 树反转：机器人系是云台，它在地面上方 robot_base_height_ 处。
    // 压平只该压 roll/pitch，z 必须保留（否则底盘整块沉到地面下）。
    if (!has_robot_base_height_) {
      has_robot_base_height_ = resolveRobotBaseHeight(pcd_msg->header.stamp);
    }
    robot_base_planar.setOrigin(tf2::Vector3(
        robot_base_planar.getOrigin().x(), robot_base_planar.getOrigin().y(),
        robot_base_height_));
  }
  const auto robot_base_transform = suppressJitter(robot_base_planar, true);

  if (publish_tf_) {
    if (publish_robot_base_tf_) {
      // 树反转：TF 与 /odometry 共用同一个（未再压平的）机器人位姿。
      publishTransform(
        robot_base_transform, odometry_msg->header.frame_id, robot_base_frame_,
        pcd_msg->header.stamp);
    } else if (have_chassis_tf) {
      const auto chassis_transform = suppressJitter(planarize(tf_odom_to_chassis), false);
      publishTransform(
        chassis_transform, odometry_msg->header.frame_id, base_frame_, pcd_msg->header.stamp);
    }
  }
  publishOdometry(
    robot_base_transform, odometry_msg->header.frame_id, robot_base_frame_, pcd_msg->header.stamp);

  // Use the same filtered planar pose as the TF published above.  Transforming
  // the cloud with the raw Point-LIO pose while publishing a filtered base TF
  // makes a static scene appear to slide by a few millimetres in RViz.
  // 输出统一为**里程计坐标系**表达。
  //
  // 消费者约定（terrain_analysis / terrain_analysis_ext）是：点云在 odom 下，并用
  // `lidar_odometry` 给出的雷达位姿逐点相减得到相对坐标。因此这里必须保证 odom 表达：
  //   * Point-LIO / loam_interface 的 registered_scan 本来就是 odom -> 直接透传；
  //   * 仿真的 Gazebo 点云是雷达系（velodyne_points）-> 必须用同一采样时刻的雷达位姿
  //     变换到 odom，否则地形算法会把雷达系坐标当 odom 用，生成错误地形图。
  // 变换一律使用**未过滤**的 tf_odom_to_lidar：suppressJitter 只服务于 RViz 显示，
  // 不能污染传给地形分析的几何。
  const std::string & cloud_frame = pcd_msg->header.frame_id;
  const std::string & odom_frame = odometry_msg->header.frame_id;
  sensor_msgs::msg::PointCloud2 out;
  if (cloud_frame == odom_frame || cloud_frame == "odom") {
    out = *pcd_msg;
  } else if (!publish_tf_) {
    // Ground truth already owns odom TF. ApproximateTime pairs nearby samples,
    // so its lidar pose can be several degrees off at full chassis spin.
    // Interpolate TF at the cloud stamp. A latest-pose fallback would mark
    // rotated walls as new obstacles in the terrain map.
    try {
      const auto cloud_transform = tf_buffer_->lookupTransform(
        odom_frame, cloud_frame,
        rclcpp::Time(pcd_msg->header.stamp, this->get_clock()->get_clock_type()),
        rclcpp::Duration::from_seconds(0.08));
      tf2::Transform tf_odom_to_cloud;
      tf2::fromMsg(cloud_transform.transform, tf_odom_to_cloud);
      pcl_ros::transformPointCloud(odom_frame, tf_odom_to_cloud, *pcd_msg, out);
    } catch (const tf2::TransformException & exception) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "跳过点云：%s <- %s 在采样时刻的 TF 不可用 (%s)",
        odom_frame.c_str(), cloud_frame.c_str(), exception.what());
      return;
    }
  } else if (cloud_frame == lidar_frame_) {
    pcl_ros::transformPointCloud(odom_frame, tf_odom_to_lidar, *pcd_msg, out);
  } else {
    tf2::Transform tf_odom_to_cloud;
    bool used_latest = false;
    std::string transform_error;
    if (!getTransform(
          odom_frame, cloud_frame, pcd_msg->header.stamp, tf_odom_to_cloud, used_latest,
          transform_error)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "跳过本次 sensor_scan 发布：%s <- %s 查询失败 (%s)", odom_frame.c_str(),
        cloud_frame.c_str(), transform_error.c_str());
      return;
    }
    pcl_ros::transformPointCloud(odom_frame, tf_odom_to_cloud, *pcd_msg, out);
  }
  pub_laser_cloud_->publish(out);
}

bool SensorScanGenerationNode::resolveRobotBaseHeight(const rclcpp::Time & stamp)
{
  if (base_frame_.empty() || base_frame_ == robot_base_frame_) {
    // 没有"地面系"可参照（或两者相同）：保持 0，等价于旧行为。
    robot_base_height_ = 0.0;
    return true;
  }
  tf2::Transform tf_base_to_robot;
  bool used_latest = false;
  std::string error;
  if (!getTransform(
        robot_base_frame_, base_frame_, stamp, tf_base_to_robot, used_latest, error, 0.2)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "暂时解析不了 %s 相对 %s 的高度（%s）：odom 的 z 先按 0 处理，不影响导航",
      robot_base_frame_.c_str(), base_frame_.c_str(), error.c_str());
    return false;
  }
  // T(robot_base <- base_frame).z 是负的"离地高度"（base_frame 原点在地面）。
  robot_base_height_ = -tf_base_to_robot.getOrigin().z();
  RCLCPP_INFO(
    this->get_logger(), "%s 在地面上方 %.4f m（odom 的 z 按它发布，底盘不会再沉到地下）",
    robot_base_frame_.c_str(), robot_base_height_);
  return true;
}

bool SensorScanGenerationNode::getTransform(
  const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & time,
  tf2::Transform & transform, bool & used_latest, std::string & error, double timeout_seconds)
{
  used_latest = false;
  error.clear();
  try {
    auto transform_stamped = tf_buffer_->lookupTransform(
      target_frame, source_frame, time, rclcpp::Duration::from_seconds(timeout_seconds));
    tf2::fromMsg(transform_stamped.transform, transform);
    return true;
  } catch (tf2::TransformException & ex) {
    // Gazebo 的传感器消息会略早于 robot_state_publisher，精确时刻查询可能因为
    // “向未来外推”而失败。此时退化为最新可用变换是**显式**的降级，不是静默回退：
    // used_latest 会向上暴露，且失败时不再返回单位变换。
    try {
      auto transform_stamped = tf_buffer_->lookupTransform(
        target_frame, source_frame, tf2::TimePointZero, tf2::durationFromSec(timeout_seconds));
      tf2::fromMsg(transform_stamped.transform, transform);
      used_latest = true;
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "TF at %.3f unavailable (%s); using the latest transform for %s <- %s", time.seconds(),
        ex.what(), target_frame.c_str(), source_frame.c_str());
      return true;
    } catch (tf2::TransformException & latest_ex) {
      error = std::string(ex.what()) + "; latest lookup also failed: " + latest_ex.what();
      return false;
    }
  }
}

void SensorScanGenerationNode::publishTransform(
  const tf2::Transform & transform, const std::string & parent_frame,
  const std::string & child_frame, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = stamp;
  transform_msg.header.frame_id = parent_frame;
  transform_msg.child_frame_id = child_frame;
  transform_msg.transform = tf2::toMsg(transform);
  br_->sendTransform(transform_msg);
}

void SensorScanGenerationNode::publishOdometry(
  const tf2::Transform & transform, const std::string & parent_frame,
  const std::string & child_frame, const rclcpp::Time & stamp)
{
  nav_msgs::msg::Odometry out;
  out.header.stamp = stamp;
  out.header.frame_id = parent_frame;
  out.child_frame_id = child_frame;

  const auto & origin = transform.getOrigin();
  out.pose.pose.position.x = origin.x();
  out.pose.pose.position.y = origin.y();
  out.pose.pose.position.z = origin.z();
  out.pose.pose.orientation = tf2::toMsg(transform.getRotation());

  // 差分分母使用消息采样时间差（不是回调到达时间差），因此仿真倍速/暂停/回放时
  // 速度不会因为“到达节奏”变化而产生错误量级（方案 §2.3 修正项 1）。
  const double dt = has_previous_odometry_ ? (stamp - previous_odometry_stamp_).seconds() : 0.0;
  const double current_yaw = tf2::getYaw(transform.getRotation());

  bool velocity_valid = false;
  if (has_previous_odometry_ && dt > 1.0e-6) {
    const auto delta = transform.getOrigin() - previous_odometry_transform_.getOrigin();
    const double previous_yaw = tf2::getYaw(previous_odometry_transform_.getRotation());
    const double dyaw = normalizeAngle(current_yaw - previous_yaw);
    const double position_residual = std::hypot(
      delta.x() - last_valid_parent_linear_x_ * dt,
      delta.y() - last_valid_parent_linear_y_ * dt);
    const double yaw_residual = normalizeAngle(dyaw - last_valid_angular_z_ * dt);

    if (dt > max_sample_gap_) {
      // 间隔过大（暂停、丢包、回放跳段）：不给速度，避免把长间隔噪声放大成尖峰。
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "里程计采样间隔 %.3f s 超过 max_sample_gap %.3f s，本次不输出差分速度", dt,
        max_sample_gap_);
    } else if (position_residual > max_position_jump_ || std::abs(yaw_residual) > max_yaw_jump_) {
      // Use the prediction residual so normal travel across a missing frame
      // does not look like a coordinate reset.
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "里程计运动预测残差过大 (%.3f m, %.3f rad)，本次沿用上次父系速度",
        position_residual, yaw_residual);
    } else {
      last_valid_parent_linear_x_ = delta.x() / dt;
      last_valid_parent_linear_y_ = delta.y() / dt;
      last_valid_angular_z_ = dyaw / dt;
      velocity_valid = true;
    }
  }

  if (has_previous_odometry_ && !velocity_valid) {
    // 重复时间戳/时间倒退/跳变/长间隔：沿用上一次有效速度，而不是清零造成
    // “速度瞬间归零”的假象，也不是把异常差分当速度输出。
    last_odometry_velocity_valid_ = false;
  } else {
    last_odometry_velocity_valid_ = velocity_valid;
  }
  // The twist and pose share the current stamp and child frame. Using the
  // previous yaw rotates the velocity again when a consumer returns to odom.
  const double c = std::cos(current_yaw);
  const double s = std::sin(current_yaw);
  out.twist.twist.linear.x = c * last_valid_parent_linear_x_ + s * last_valid_parent_linear_y_;
  out.twist.twist.linear.y = -s * last_valid_parent_linear_x_ + c * last_valid_parent_linear_y_;
  out.twist.twist.linear.z = 0.0;
  out.twist.twist.angular.x = 0.0;
  out.twist.twist.angular.y = 0.0;
  out.twist.twist.angular.z = last_valid_angular_z_;

  if (stamp > previous_odometry_stamp_ || !has_previous_odometry_) {
    previous_odometry_transform_ = transform;
    previous_odometry_stamp_ = stamp;
    has_previous_odometry_ = true;
  }

  pub_chassis_odometry_->publish(out);
}

}  // namespace sensor_scan_generation

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(sensor_scan_generation::SensorScanGenerationNode)
