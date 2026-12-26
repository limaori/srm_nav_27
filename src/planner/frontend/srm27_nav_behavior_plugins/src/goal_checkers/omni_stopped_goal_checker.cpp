// Copyright 2026 SRM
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

#include "srm27_nav_behavior_plugins/goal_checkers/omni_stopped_goal_checker.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>

#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace srm27_nav_plugins
{

void OmniStoppedGoalChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  plugin_name_ = plugin_name;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("OmniStoppedGoalChecker: parent node is not available");
  }
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  costmap_ = costmap_ros;

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".xy_goal_tolerance", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".yaw_goal_tolerance", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".trans_stopped_velocity", rclcpp::ParameterValue(0.25));
  // 故意**不声明** rot_stopped_velocity：本类的契约就是角速度不参与判定。
  // 参数文件里若残留这一项，它不会被声明、也就不会被读取；
  // "配置里不该出现它"这件事由 scripts/srm_minco_real_preflight.py 在 YAML 文本层拦
  // （在 ROS 参数语义里做这个检查是不可靠的：未声明的键不会成为参数）。
  (void)logger_;

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".stateful", rclcpp::ParameterValue(false));
  node->get_parameter(plugin_name + ".stateful", stateful_);
  node->get_parameter(plugin_name + ".xy_goal_tolerance", xy_goal_tolerance_);
  node->get_parameter(plugin_name + ".yaw_goal_tolerance", yaw_goal_tolerance_);
  node->get_parameter(plugin_name + ".trans_stopped_velocity", trans_stopped_velocity_);
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".passage_xy_tolerance", rclcpp::ParameterValue(0.0));
  node->get_parameter(plugin_name + ".passage_xy_tolerance", passage_xy_tolerance_);

  if (!(xy_goal_tolerance_ >= 0.0) || !std::isfinite(xy_goal_tolerance_)) {
    throw std::runtime_error("OmniStoppedGoalChecker: xy_goal_tolerance must be non-negative");
  }
  if (!(yaw_goal_tolerance_ >= 0.0) || !std::isfinite(yaw_goal_tolerance_)) {
    throw std::runtime_error("OmniStoppedGoalChecker: yaw_goal_tolerance must be non-negative");
  }
  if (!(trans_stopped_velocity_ >= 0.0) || !std::isfinite(trans_stopped_velocity_)) {
    throw std::runtime_error("OmniStoppedGoalChecker: trans_stopped_velocity must be non-negative");
  }
  if (!std::isfinite(passage_xy_tolerance_) || passage_xy_tolerance_ < 0.0) {
    throw std::runtime_error("OmniStoppedGoalChecker: passage_xy_tolerance must be non-negative");
  }
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".require_localization", rclcpp::ParameterValue(false));
  if (node->get_parameter(plugin_name + ".require_localization").as_bool()) {
    localization_state_ = node->create_subscription<std_msgs::msg::String>(
      "backend_node/localization_state", rclcpp::QoS(10).reliable().durability_volatile(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        const std::string fields = ";" + msg->data + ";";
        if (fields.find(";status=NORMAL;") != std::string::npos &&
          fields.find(";pose_trusted=true;") != std::string::npos &&
          fields.find(";tf_frozen=false;") != std::string::npos)
        {
          // A status-only heartbeat cannot renew the last valid TF.
          if (fields.find(";tf_published=false;") != std::string::npos) {return;}
          const auto key = fields.find(";stamp_ns=");
          if (key != std::string::npos && fields.find(";tf_published=true;") != std::string::npos) {
            const auto begin = key + sizeof(";stamp_ns=") - 1;
            const auto end = fields.data() + fields.find(';', begin);
            std::int64_t stamp = 0;
            const auto parsed = std::from_chars(fields.data() + begin, end, stamp);
            const auto now = clock_->now().nanoseconds();
            if (parsed.ec == std::errc{} && parsed.ptr == end && stamp > 0 &&
              stamp <= now && now - stamp <= 250000000)
            {
              // A new projection may reach this subscriber before the TF listener.
              // Require two distinct stamps and wait for the local buffer to catch up.
              const auto first = first_trusted_stamp_.load();
              if (first == 0 || stamp < first) {
                first_trusted_stamp_.store(stamp);
                trusted_until_.store(Clock::time_point{});
                invalidate_capture_.store(true);
              } else if (stamp > first) {
                trusted_until_.store(Clock::now() + std::chrono::milliseconds(250));
              }
              return;
            }
          }
        }
        first_trusted_stamp_.store(0);
        trusted_until_.store(Clock::time_point{});
        invalidate_capture_.store(true);
      });
  }
  if (passage_xy_tolerance_ > 0.0) {
    passage_commit_ = node->create_subscription<std_msgs::msg::Header>(
      "passage/commit", 1, [this](std_msgs::msg::Header::ConstSharedPtr msg) {
        if (msg->frame_id.empty()) {
          passage_active_until_.store(Clock::time_point{});
          return;
        }
        const auto now = Clock::now();
        passage_active_until_.store(now + std::chrono::milliseconds(350));
        // 出洞制动后短时收紧末段到点误差，为恢复先验配准的位姿修正预留余量。
        passage_approach_until_.store(now + std::chrono::seconds(6));
      });
  }
}

void OmniStoppedGoalChecker::reset()
{
  xy_reached_ = false;
}

bool OmniStoppedGoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity)
{
  // LOST can fit between two checks. Never keep a pre-loss XY latch.
  if (invalidate_capture_.exchange(false)) {
    xy_reached_ = false;
  }
  // Frozen transforms still carry fresh stamps.
  if (localization_state_ && Clock::now() >= trusted_until_.load()) {
    xy_reached_ = false;
    return false;
  }
  if (Clock::now() < passage_active_until_.load()) {
    return false;
  }
  const double dx = goal_pose.position.x - query_pose.position.x;
  const double dy = goal_pose.position.y - query_pose.position.y;
  const auto poseIsValid = [](const geometry_msgs::msg::Pose & pose) {
      const auto & q = pose.orientation;
      const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
      return std::isfinite(pose.position.x) && std::isfinite(pose.position.y) &&
             std::isfinite(norm) && norm > 0.5;
    };
  if (!poseIsValid(goal_pose) || !poseIsValid(query_pose)) {
    return false;
  }
  if (goal_pose.position.x != last_goal_.x || goal_pose.position.y != last_goal_.y) {
    xy_reached_ = false;
  }
  last_goal_ = goal_pose.position;
  const double tolerance = xyTolerance();
  if (!stateful_ || !xy_reached_ || tolerance < xy_goal_tolerance_) {
    if (std::hypot(dx, dy) > tolerance) {return false;}
  }
  // Humble 的目标 TF 转换失败时可能传入默认位姿。确认目标变换新鲜后再锁存到达。
  if (!goalTransformFresh()) {
    return false;
  }
  xy_reached_ = true;

  // 航向只作**位姿**比较（实车把 yaw_goal_tolerance 取到 6.28 = 不约束朝向，
  // 因为哨兵的机头朝向由自转链路/下位机决定）。
  const double d_yaw = tf2::getYaw(goal_pose.orientation) - tf2::getYaw(query_pose.orientation);
  const double normalized = std::atan2(std::sin(d_yaw), std::cos(d_yaw));
  if (std::abs(normalized) > yaw_goal_tolerance_) {
    return false;
  }

  // 只判**平动**是否停稳。角速度（velocity.angular.z）刻意不参与：
  // 导航不拥有自转，拿它否掉到达结论等于把下位机的状态当成导航的失败。
  return std::abs(velocity.linear.x) <= trans_stopped_velocity_ &&
         std::abs(velocity.linear.y) <= trans_stopped_velocity_;
}

bool OmniStoppedGoalChecker::goalTransformFresh() const
{
  const auto costmap = costmap_.lock();
  if (!costmap || costmap->getGlobalFrameID() == "map") {
    return true;
  }
  try {
    const auto transform = costmap->getTfBuffer()->lookupTransform(
      costmap->getGlobalFrameID(), "map", tf2::TimePointZero);
    const rclcpp::Time stamp(transform.header.stamp, clock_->get_clock_type());
    if (localization_state_ && stamp.nanoseconds() < first_trusted_stamp_.load()) {
      return false;
    }
    return stamp.nanoseconds() == 0 ||
           std::abs((clock_->now() - stamp).seconds()) <= costmap->getTransformTolerance();
  } catch (const tf2::TransformException &) {
    return false;
  }
}

double OmniStoppedGoalChecker::xyTolerance() const
{
  return Clock::now() < passage_approach_until_.load() ?
         std::min(xy_goal_tolerance_, passage_xy_tolerance_) : xy_goal_tolerance_;
}

bool OmniStoppedGoalChecker::getTolerances(
  geometry_msgs::msg::Pose & pose_tolerance, geometry_msgs::msg::Twist & vel_tolerance)
{
  // 未测量的分量按基类约定填 lowest()。
  pose_tolerance.position.x = xyTolerance();
  pose_tolerance.position.y = pose_tolerance.position.x;
  pose_tolerance.position.z = std::numeric_limits<double>::lowest();
  pose_tolerance.orientation.x = std::numeric_limits<double>::lowest();
  pose_tolerance.orientation.y = std::numeric_limits<double>::lowest();
  pose_tolerance.orientation.z = std::numeric_limits<double>::lowest();
  pose_tolerance.orientation.w = std::numeric_limits<double>::lowest();

  vel_tolerance.linear.x = trans_stopped_velocity_;
  vel_tolerance.linear.y = trans_stopped_velocity_;
  vel_tolerance.linear.z = std::numeric_limits<double>::lowest();
  // 角速度容差明确标记为"未测量"：它不参与判定，所以没有一个有意义的数值可给。
  vel_tolerance.angular.x = std::numeric_limits<double>::lowest();
  vel_tolerance.angular.y = std::numeric_limits<double>::lowest();
  vel_tolerance.angular.z = std::numeric_limits<double>::lowest();

  return true;
}

}  // namespace srm27_nav_plugins

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(srm27_nav_plugins::OmniStoppedGoalChecker, nav2_core::GoalChecker)
