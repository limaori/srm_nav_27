// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <mutex>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_util/node_utils.hpp"
#include "srm27_costmap_plugins/layers/intensity_voxel_layer.hpp"
#include "srm27_map_core/passage_walls.hpp"
#include "srm27_minco_controller/minco_mpc_controller.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace srm27_minco_controller
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kPoseTimeout = 0.25;
constexpr double kAxialSafetyMargin = 0.06;

bool increasingSeparation(
  const Eigen::Vector2d & obstacle, const Eigen::Vector2d & body_axis,
  const Eigen::Vector2d & half_size, const Eigen::Vector2d & travel, double half_cell,
  double corner_cut)
{
  const Eigen::Vector2d body_normal(-body_axis.y(), body_axis.x());
  const std::array<Eigen::Vector2d, 6> axes{
    Eigen::Vector2d::UnitX(),
    Eigen::Vector2d::UnitY(),
    body_axis,
    body_normal,
    (body_axis + body_normal).normalized(),
    (body_axis - body_normal).normalized()};
  double widest_gap = -std::numeric_limits<double>::infinity();
  double separating_travel = 0.0;
  for (std::size_t i = 0; i < (corner_cut > 0.0 ? axes.size() : 4); ++i) {
    const auto & axis = axes[i];
    const double signed_distance = axis.dot(obstacle);
    const double x = std::abs(axis.dot(body_axis)), y = std::abs(axis.dot(body_normal));
    const double extent = x * half_size.x() + y * half_size.y() - corner_cut * std::min(x, y);
    const double gap = std::abs(signed_distance) - half_cell * axis.cwiseAbs().sum() - extent;
    const double motion = -std::copysign(1.0, signed_distance) * axis.dot(travel);
    if (gap > widest_gap) {
      widest_gap = gap;
      separating_travel = motion;
    } else if (std::abs(gap - widest_gap) < 1e-7) {
      separating_travel = std::max(separating_travel, motion);
    }
  }
  return widest_gap <= 0.0 && separating_travel > 1e-6;
}

// 仅在已配准的侧壁带，将占用格朝通道内侧的边界细化到实际标障点。
struct ObservedWall
{
  const srm27_nav_costmap::IntensityVoxelLayer * layer;
  Eigen::Vector2d center;
  Eigen::Vector2d normal;
  double inner_band;
  double along_min;
  double along_max;
  int checked_side{0};
  double static_half_width{0.0};
};

bool footprintClear(
  const nav2_costmap_2d::Costmap2D & grid, const Eigen::Vector2d & position,
  const Eigen::Vector2d & axis, const Eigen::Vector2d & half_size,
  const Eigen::Vector2d & half_displacement, Eigen::Vector2d * obstacle, double corner_cut,
  bool block_unknown = true, bool permit_separation = false, const ObservedWall * wall = nullptr)
{
  const double resolution = grid.getResolution();
  const double radius = half_size.norm() + half_displacement.norm() + resolution * 0.5;
  int x0, x1, y0, y1;
  grid.worldToMapNoBounds(position.x() - radius, position.y() - radius, x0, y0);
  grid.worldToMapNoBounds(position.x() + radius, position.y() + radius, x1, y1);
  for (int j = y0; j <= y1; ++j) {
    for (int i = x0; i <= x1; ++i) {
      const bool outside = i < 0 || j < 0 || i >= static_cast<int>(grid.getSizeInCellsX()) ||
                           j >= static_cast<int>(grid.getSizeInCellsY());
      if (!outside) {
        const auto cost = grid.getCost(i, j);
        if (
          cost < nav2_costmap_2d::LETHAL_OBSTACLE ||
          (!block_unknown && cost == nav2_costmap_2d::NO_INFORMATION)) {
          continue;
        }
      }
      const Eigen::Vector2d cell(
        grid.getOriginX() + (i + 0.5) * resolution, grid.getOriginY() + (j + 0.5) * resolution);
      if (srm27_map_core::intersectsCell(
            cell - position, axis, half_size, resolution * 0.5, half_displacement, corner_cut)) {
        if (wall && !outside && grid.getCost(i, j) == nav2_costmap_2d::LETHAL_OBSTACLE) {
          const double side = wall->normal.dot(cell - wall->center);
          const Eigen::Vector2d tangent(wall->normal.y(), -wall->normal.x());
          const double along = tangent.dot(cell - wall->center);
          const bool on_wall = along >= wall->along_min && along <= wall->along_max &&
                               std::abs(side) >= wall->inner_band;
          // 单侧配准时，这一边已在校正后的完整先验图上检查，原位另查对侧及洞中实体。
          if (on_wall && wall->checked_side * side > 0.0) {
            continue;
          }
          if (on_wall) {
            const Eigen::Vector2d outward = std::copysign(1.0, side) * wall->normal;
            const Eigen::Vector2d body_normal(-axis.y(), axis.x());
            const double extent = std::abs(outward.dot(axis)) * half_size.x() +
                                  std::abs(outward.dot(body_normal)) * half_size.y() +
                                  std::abs(outward.dot(half_displacement));
            if (
              wall->static_half_width > 0.0 &&
              outward.dot(position - wall->center) + extent < wall->static_half_width) {
              continue;
            }
            const auto * bounds = wall->layer ? wall->layer->observedBounds(i, j) : nullptr;
            if (bounds) {
              const Eigen::Vector2d closest(
                (*bounds)[outward.x() >= 0 ? 0 : 2], (*bounds)[outward.y() >= 0 ? 1 : 3]);
              if (outward.dot(closest - position) > extent + 0.01) {
                continue;
              }
            }
          }
        }
        const Eigen::Vector2d from_start = cell - (position - half_displacement);
        if (
          permit_separation && !outside &&
          increasingSeparation(
            from_start, axis, half_size, half_displacement, resolution * 0.5, corner_cut)) {
          // 近场新标出的占用格若已重叠，只允许扩大间距，仍禁止扫入其它占用格。
          continue;
        }
        *obstacle = cell;
        return false;
      }
    }
  }
  return true;
}

using srm27_map_core::detectSideWalls;
using srm27_map_core::matchSideWalls;
using srm27_map_core::WallMatch;

bool sweepClear(
  const nav2_costmap_2d::Costmap2D & grid, const Eigen::Vector2d & position,
  const Eigen::Vector2d & axis, const Eigen::Vector2d & half_size, const Eigen::Vector2d & velocity,
  double reaction_time, double brake_deceleration, Eigen::Vector2d * obstacle, double corner_cut,
  bool block_unknown = true, bool permit_separation = false, const ObservedWall * wall = nullptr)
{
  const double speed = velocity.norm();
  const Eigen::Vector2d displacement =
    velocity * (reaction_time + speed / (2.0 * brake_deceleration));
  const Eigen::Vector2d half_displacement = displacement * 0.5;
  return footprintClear(
    grid, position + half_displacement, axis, half_size, half_displacement, obstacle, corner_cut,
    block_unknown, permit_separation, wall);
}

bool isolatedObservation(const nav2_costmap_2d::Costmap2D & grid, const Eigen::Vector2d & obstacle)
{
  unsigned int x, y;
  if (
    !grid.worldToMap(obstacle.x(), obstacle.y(), x, y) || x == 0 || y == 0 ||
    x + 1 >= grid.getSizeInCellsX() || y + 1 >= grid.getSizeInCellsY()) {
    return false;
  }
  int occupied = 0;
  for (unsigned int row = y - 1; row <= y + 1; ++row) {
    for (unsigned int col = x - 1; col <= x + 1; ++col) {
      if (grid.getCost(col, row) >= nav2_costmap_2d::LETHAL_OBSTACLE) {
        ++occupied;
      }
    }
  }
  return occupied <= 2;
}

}  // namespace

PlanarCommandLimits MincoMpcController::planarLimits() const
{
  return {limits_.max_linear_speed, limits_.max_linear_accel};
}

void MincoMpcController::configurePassages(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  const auto param = plugin_name_ + ".passage.model";
  nav2_util::declare_parameter_if_not_declared(
    node, param, rclcpp::ParameterValue(std::vector<double>{}));
  passage_lanes_ = srm27_map_core::parsePassages(node->get_parameter(param).as_double_array());
  passage_retry_at_.assign(passage_lanes_.size(), 0.0);
  if (passage_lanes_.empty()) {
    return;
  }
  const double frequency = costmap_ros_->get_parameter("update_frequency").as_double();
  passage_costmap_period_ = frequency > 0.0 ? 1.0 / frequency : 0.0;
  const auto width = plugin_name_ + ".passage.static_half_width";
  nav2_util::declare_parameter_if_not_declared(node, width, rclcpp::ParameterValue(0.0));
  passage_static_half_width_ = node->get_parameter(width).as_double();
  if (!std::isfinite(passage_static_half_width_) || passage_static_half_width_ < 0.0) {
    throw std::invalid_argument("侧壁标定半宽必须为有限非负数");
  }
  const auto heading = plugin_name_ + ".passage.chassis_alignment";
  nav2_util::declare_parameter_if_not_declared(node, heading, rclcpp::ParameterValue(false));
  if (node->get_parameter(heading).as_bool()) {
    heading_pub_ = node->create_publisher<HeadingRequest>("passage/heading_request", 1);
    heading_sub_ = node->create_subscription<HeadingFeedback>(
      "passage/heading_feedback", 1,
      [this](HeadingFeedback::ConstSharedPtr msg) { std::atomic_store(&heading_feedback_, msg); });
  }
  chassis_speed_sub_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
    "chassis_speed", 1, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
      std::atomic_store(&chassis_speed_, msg);
    });
  const auto footprint = plugin_name_ + ".passage.half_size";
  nav2_util::declare_parameter_if_not_declared(
    node, footprint, rclcpp::ParameterValue(std::vector<double>{}));
  const auto size = node->get_parameter(footprint).as_double_array();
  if (size.size() != 2 || !std::all_of(size.begin(), size.end(), [](double value) {
        return std::isfinite(value) && value > 0.0 && value <= 1.0;
      })) {
    throw std::invalid_argument("通道足迹半尺寸无效");
  }
  passage_half_size_ = {size[0], size[1]};
  const auto corner = plugin_name_ + ".passage.corner_cut";
  nav2_util::declare_parameter_if_not_declared(node, corner, rclcpp::ParameterValue(0.0));
  passage_corner_cut_ = node->get_parameter(corner).as_double();
  if (
    !std::isfinite(passage_corner_cut_) || passage_corner_cut_ < 0.0 ||
    passage_corner_cut_ >= passage_half_size_.minCoeff()) {
    throw std::invalid_argument("通道足迹切角无效");
  }
  passage_rotation_pub_ =
    node->create_publisher<geometry_msgs::msg::TwistStamped>("passage/rotation_override", 1);
  passage_occupancy_pub_ =
    node->create_publisher<geometry_msgs::msg::PolygonStamped>("passage/occupied_region", 1);
  passage_exclusion_pub_ =
    node->create_publisher<std_msgs::msg::UInt32>("passage/blocked_lane", 10);
  passage_commit_pub_ = node->create_publisher<std_msgs::msg::Header>("passage/commit", 1);
}

void MincoMpcController::publishPassageCommit(const rclcpp::Time & stamp, bool committed)
{
  std_msgs::msg::Header lease;
  lease.stamp = stamp;
  if (committed) {
    lease.frame_id = "map";
  }
  passage_commit_pub_->publish(lease);
}

void MincoMpcController::publishHeading(const rclcpp::Time & stamp, double yaw, bool enabled)
{
  if (heading_pub_) {
    HeadingRequest request;
    request.stamp = stamp;
    request.request_id = passage_heading_id_;
    request.enabled = enabled;
    request.yaw = yaw;
    heading_pub_->publish(request);
  }
}

void MincoMpcController::releasePassage(const rclcpp::Time & stamp)
{
  if (!passage_preview_) {
    return;
  }
  publishHeading(stamp, passage_heading_, false);
  passage_preview_.reset();
  passage_locked_ = false;
  passage_registration_.reset();
  passage_occupied_ = false;
  passage_pose_stamp_ = -1.0;
  passage_yaw_rate_ = 0.0;
  geometry_msgs::msg::TwistStamped release;
  release.header.stamp = stamp;
  if (passage_egress_) {
    // 恢复全局重规划时继续保持底盘航向，直到出口外的规划接管。
    release.header.frame_id = "base_link";
  }
  passage_rotation_pub_->publish(release);
  publishPassageCommit(stamp, false);
}

void MincoMpcController::publishPassageOccupancy(
  const srm27_map_core::Passage & lane, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::PolygonStamped region;
  region.header.stamp = stamp;
  region.header.frame_id = "map";
  const double envelope = passage_half_size_.norm() + 0.06;
  const double xmin = lane.wall_begin - envelope;
  const double xmax = lane.wall_end + envelope;
  // 顶点按通道轴正向和左法向依次排列，取消任务后仲裁器仍可恢复正确航向。
  for (const auto & point :
       {lane.point(xmin, -lane.half_width), lane.point(xmax, -lane.half_width),
        lane.point(xmax, lane.half_width), lane.point(xmin, lane.half_width)}) {
    geometry_msgs::msg::Point32 vertex;
    vertex.x = point.x();
    vertex.y = point.y();
    region.polygon.points.push_back(vertex);
  }
  passage_occupancy_pub_->publish(region);
}

std::optional<geometry_msgs::msg::TwistStamped> MincoMpcController::computePassageCommand(
  const State2D & state, double reaction_time, double brake_deceleration,
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  if (passage_lanes_.empty()) {
    return std::nullopt;
  }

  const auto stamp = node->now();
  const double now = stamp.seconds();
  geometry_msgs::msg::TwistStamped rotation;
  rotation.header.stamp = stamp;
  rotation.header.frame_id = "base_link";
  const auto hold = [&]() -> std::optional<geometry_msgs::msg::TwistStamped> {
    if (!passage_preview_ && (!passage_egress_ || now >= passage_egress_->replan_deadline)) {
      return std::nullopt;
    }
    if (passage_locked_) {
      publishPassageCommit(stamp, true);
    }
    passage_rotation_pub_->publish(rotation);
    return stopCommand(node, "通道定位或地图暂不可用", now);
  };

  geometry_msgs::msg::TransformStamped base, planning;
  try {
    base = tf_->lookupTransform("map", "base_link", tf2::TimePointZero);
    planning = tf_->lookupTransform(planning_frame_, "map", tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return hold();
  }
  const rclcpp::Time pose_stamp(base.header.stamp, stamp.get_clock_type());
  const double age = (stamp - pose_stamp).seconds();
  const double yaw = tf2::getYaw(base.transform.rotation);
  const Eigen::Vector2d position(base.transform.translation.x, base.transform.translation.y);
  if (age < -0.05 || age > kPoseTimeout || !std::isfinite(yaw) || !position.allFinite()) {
    return hold();
  }

  const double rotation_clearance = passage_half_size_.norm() + 0.06;
  if (!passage_locked_) {
    std::optional<PassagePreview> candidate;
    bool wait_for_exit_plan = false;
    {
      std::lock_guard<std::mutex> lock(path_mutex_);
      if (
        raw_path_.header.frame_id == "map" && !raw_path_.poses.empty() &&
        !recovery_decider_.isRecovering()) {
        candidate = previewPassage(raw_path_, passage_lanes_, position);
        if (passage_egress_) {
          wait_for_exit_plan = passage_egress_->waitForPlan(
            candidate, passage_lanes_[passage_egress_->completed.lane],
            pathPoint(raw_path_.poses.back()), path_version_, now);
        }
      }
    }
    if (wait_for_exit_plan) {
      passage_rotation_pub_->publish(rotation);
      return stopCommand(node, "等待出口外的新路径", now);
    }
    passage_egress_.reset();
    if (!candidate) {
      releasePassage(stamp);
      return std::nullopt;
    }
    if (now < passage_retry_at_[candidate->lane]) {
      releasePassage(stamp);
      return stopCommand(node, "通道暂缓重进，等待绕行路径", now);
    }
    const auto & lane = passage_lanes_[candidate->lane];
    if (
      !passage_preview_ || candidate->lane != passage_preview_->lane ||
      candidate->direction != passage_preview_->direction) {
      const double lane_heading = std::atan2(lane.axis.y(), lane.axis.x());
      passage_heading_id_ =
        std::max(passage_heading_id_ + 1, static_cast<uint64_t>(stamp.nanoseconds()));
      passage_motion_check_ = PassageMotionCheck{};
      passage_heading_ = yaw - std::remainder(yaw - lane_heading, kPi);
      passage_registration_.reset();
      passage_progress_.begin(candidate->direction * lane.project(position).x(), now);
    }
    passage_preview_ = candidate;
  }
  if (!passage_preview_) {
    return std::nullopt;
  }
  const auto index = passage_preview_->lane;
  const auto & lane = passage_lanes_[index];
  const int direction = passage_preview_->direction;
  const Eigen::Vector2d sl = lane.project(position);
  const double along = direction * sl.x();
  const double end_pad = passage_half_size_.x() + kAxialSafetyMargin;
  const double wall_entry = direction * (direction > 0 ? lane.wall_begin : lane.wall_end) - end_pad;
  const double wall_exit =
    // 对齐车体的后沿离开侧壁即可交接平移，自转仲裁继续保持到旋转包络出洞。
    direction * (direction > 0 ? lane.wall_end : lane.wall_begin) + end_pad;
  const double portal_clear =
    direction * (direction > 0 ? lane.portal_end : lane.portal_begin) + end_pad;
  double exit = wall_exit;
  std::optional<double> goal_room;
  {
    std::lock_guard<std::mutex> lock(path_mutex_);
    if (raw_path_.header.frame_id == "map" && !raw_path_.poses.empty()) {
      const Eigen::Vector2d goal = lane.project(pathPoint(raw_path_.poses.back()));
      const double target_s = direction * goal.x();
      goal_room = (goal - sl).norm();
      if (std::abs(goal.y()) <= lane.half_width && target_s >= portal_clear) {
        // 门洞后但侧壁内的目标允许停稳，驻车期间继续保留底盘航向。
        exit = std::min(wall_exit, std::max(portal_clear, target_s - 0.06));
      }
    }
  }
  passage_occupied_ = lane.overlaps(position, rotation_clearance);
  if (passage_occupied_) {
    publishPassageOccupancy(lane, stamp);
  }

  const auto wheels = std::atomic_load(&chassis_speed_);
  if (
    passage_locked_ && wheels && wheels->header.frame_id == "base_link" &&
    std::abs(pose_stamp.seconds() - rclcpp::Time(wheels->header.stamp).seconds()) < 0.15) {
    const Eigen::Vector2d measured(wheels->twist.linear.x, wheels->twist.linear.y);
    const double wheel_speed = lane.axis.dot(Eigen::Rotation2Dd(yaw) * measured);
    if (
      std::isfinite(wheel_speed) &&
      !passage_motion_check_.observe(
        sl.x(), pose_stamp.seconds(), wheel_speed, limits_.max_linear_accel)) {
      publishPassageCommit(stamp, true);
      passage_rotation_pub_->publish(rotation);
      return stopCommand(node, "等待轮速与通道轴向定位重新一致", now);
    }
  }
  const double dt = pose_stamp.seconds() - passage_pose_stamp_;
  if (dt > 0.0) {
    passage_yaw_rate_ = passage_pose_stamp_ >= 0.0 && dt < kPoseTimeout
                          ? std::remainder(yaw - passage_yaw_, 2.0 * kPi) / dt
                          : 0.0;
    passage_yaw_ = yaw;
    passage_pose_stamp_ = pose_stamp.seconds();
  }

  // 路径尚在绕到入口时保留常规 MPC，进入轴线邻域后才进行地面系置中。
  const double speed = state.velocity.norm();
  const double brake_distance = speed * reaction_time + speed * speed / (2.0 * brake_deceleration);
  if (
    !passage_locked_ && (wall_entry - along > std::max(1.10, brake_distance + 0.40) ||
                         std::abs(sl.y()) > lane.half_width)) {
    // 轨迹已预告洞口时提前停旋，平移继续交给常规 MPC。
    publishHeading(stamp, passage_heading_, true);
    passage_rotation_pub_->publish(rotation);
    return std::nullopt;
  }

  if (!passage_locked_) {
    invalidateTrajectory("通道接管", now);
    passage_locked_ = true;
    passage_progress_.begin(along, now);
    RCLCPP_INFO(
      node->get_logger(), "锁存过洞通道 %zu，方向 %d，路径版本 %lu，等待入口对齐", index, direction,
      static_cast<unsigned long>(path_version_));
  }
  // 对齐也拥有路径，规划和定位后端从本周期开始接收同一个短时授权。
  publishPassageCommit(stamp, true);

  const Eigen::Rotation2Dd to_planning(tf2::getYaw(planning.transform.rotation));
  const Eigen::Vector2d translation(
    planning.transform.translation.x, planning.transform.translation.y);
  const Eigen::Vector2d base_position = to_planning * position + translation;
  const Eigen::Vector2d axis = to_planning * lane.axis;
  const Eigen::Vector2d normal(-axis.y(), axis.x());
  const Eigen::Vector2d body_axis = to_planning * Eigen::Vector2d(std::cos(yaw), std::sin(yaw));
  auto * grid = costmap_ros_->getCostmap();
  if (!grid || !base_position.allFinite() || !axis.allFinite() || !costmap_ros_->isCurrent()) {
    return hold();
  }
  const std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
  // 车头抵达侧壁之前就从洞内截面估计中线，避免地图横向误差耗尽入口一侧的余量。
  const double wall_span = lane.wall_end - lane.wall_begin;
  const double section_offset = std::min(0.20, wall_span / 3.0);
  const double wall_buffer = std::min(0.26, wall_span * 0.45);
  const double sample_s = std::clamp(
    sl.x() + direction * passage_half_size_.x(), lane.wall_begin + wall_buffer,
    lane.wall_end - wall_buffer);
  const Eigen::Vector2d wall_center = base_position + (sample_s - sl.x()) * axis - sl.y() * normal;
  std::shared_ptr<nav2_costmap_2d::CostmapLayer> prior_grid, observed_grid;
  for (const auto & layer : *costmap_ros_->getLayeredCostmap()->getPlugins()) {
    const auto & name = layer->getName();
    const auto separator = name.rfind('.');
    const auto type = separator == std::string::npos ? name : name.substr(separator + 1);
    if (type == "static_layer") {
      prior_grid = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(layer);
    } else if (type == "intensity_voxel_layer") {
      observed_grid = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(layer);
    } else if (type != "inflation_layer" && type != "passage_layer") {
      prior_grid.reset();
      observed_grid.reset();
      break;
    }
  }
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> prior_lock, observation_lock;
  std::optional<double> map_bias;
  double center_shift = 0.0;
  const bool independent_layers = prior_grid && observed_grid;
  const auto * lidar_layer =
    dynamic_cast<const srm27_nav_costmap::IntensityVoxelLayer *>(observed_grid.get());
  if (lidar_layer) {
    const double sampled = lidar_layer->lastObservationTime();
    if (sampled <= 0.0 || now - sampled > kPoseTimeout) {
      return hold();
    }
    // 在执行器延迟之外计入标障点云的实测年龄及下一次近场栅格刷新窗口。
    reaction_time += std::max(0.0, now - sampled) + passage_costmap_period_;
  }
  const double registration_range = 0.5 * lane.half_width;
  const bool can_sample_walls = std::abs(sample_s - sl.x()) <= 1.2;
  if (can_sample_walls) {
    if (independent_layers) {
      prior_lock = std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>(*prior_grid->getMutex());
      observation_lock =
        std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>(*observed_grid->getMutex());
      std::optional<WallMatch> match;
      for (int section = 0; section < 5; ++section) {
        const double offset = section * passage_half_size_.x();
        const double s = std::clamp(
          sample_s + direction * offset, lane.wall_begin + wall_buffer,
          lane.wall_end - wall_buffer);
        if (std::abs(s - sl.x()) > 2.0) {
          break;
        }
        const auto prior = detectSideWalls(
          *prior_grid, lane.point(s), lane.axis, lane.half_width, passage_half_size_.y(),
          grid->getResolution(), nav2_costmap_2d::LETHAL_OBSTACLE, section_offset);
        const auto live = detectSideWalls(
          *observed_grid, wall_center + (s - sample_s) * axis, axis, lane.half_width,
          passage_half_size_.y(), registration_range, nav2_costmap_2d::LETHAL_OBSTACLE,
          section_offset);
        const auto candidate =
          matchSideWalls(prior, live, 2.0 * grid->getResolution(), registration_range);
        if (candidate && (!match || !candidate->single_wall)) {
          match = candidate;
        }
        if (match && !match->single_wall) {
          break;
        }
      }
      if (
        match &&
        (!passage_registration_ || passage_registration_->single_wall || !match->single_wall)) {
        const double observed_center = normal.dot(wall_center) + match->observed_shift;
        auto & registration = passage_registration_;
        if (!registration || (registration->single_wall && !match->single_wall)) {
          registration = PassageRegistration{
            observed_center, match->prior_shift, match->single_wall, match->observed_side, 0.0};
          RCLCPP_INFO(
            node->get_logger(), "通道%s配准，横向偏移 %.3f m",
            match->single_wall ? "单侧连续边界" : "两侧截面",
            match->observed_shift - match->prior_shift);
        } else if (std::abs(observed_center - registration->live_center) <= grid->getResolution()) {
          registration->live_center += 0.15 * (observed_center - registration->live_center);
        }
        if (!match->single_wall) {
          // 对比同样的栅格截面，抵消侧墙离散化引入的固定角度误差。
          const double heading = std::clamp(match->heading_offset, -0.06, 0.06);
          registration->heading_offset += 0.08 * (heading - registration->heading_offset);
        }
      }
      if (passage_registration_) {
        const double registered_shift =
          passage_registration_->live_center - normal.dot(wall_center);
        // 穿越中沿用里程计系观测，避免先验纠偏后中线跳变。
        // 只移动先验栅格的查验位置，实时障碍始终按原位检查。
        center_shift = registered_shift;
        const double bias = registered_shift - passage_registration_->prior_center;
        if (std::abs(bias) <= registration_range) {
          map_bias = bias;
        }
      }
    } else {
      const auto walls = detectSideWalls(
        *grid, wall_center, axis, lane.half_width, passage_half_size_.y(), grid->getResolution(),
        nav2_costmap_2d::LETHAL_OBSTACLE, section_offset);
      center_shift = walls.pair ? walls.pair->shift : 0.0;
    }
  }
  const double lateral_error = sl.y() - center_shift;
  const double wall_heading = passage_registration_ ? passage_registration_->heading_offset : 0.0;
  const double yaw_error = std::remainder(yaw - passage_heading_ - wall_heading, 2.0 * kPi);
  publishHeading(stamp, passage_heading_, true);
  const auto feedback = std::atomic_load(&heading_feedback_);
  const double feedback_age = feedback ? now - rclcpp::Time(feedback->stamp).seconds() : 1.0;
  const bool confirmed = feedback && feedback->request_id == passage_heading_id_ &&
                         feedback_age >= -0.05 && feedback_age <= 0.15 &&
                         std::isfinite(feedback->yaw_rate_command);
  const bool chassis_ready = !heading_pub_ || (confirmed && feedback->aligned);
  const bool yaw_ready =
    heading_pub_ ? chassis_ready : std::abs(yaw_error) < 0.05 && std::abs(passage_yaw_rate_) < 0.16;
  // 静态和实时图叠加后的两条内边可能来自不同图层，不能用作车体对中的观测。
  const bool registered = !independent_layers || map_bias.has_value();
  if (!registered && along >= wall_entry - 0.25) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1500,
      "入口缺少有效的边界配准，距离侧壁预留边界 %.3f m", wall_entry - along);
  }
  // 已配准时按实际横偏对中；缺少侧壁观测时，每次只追一格的中心误差。
  const double side_error =
    registered ? lateral_error
               : std::clamp(lateral_error, -grid->getResolution(), grid->getResolution());
  const double lateral = std::clamp(
    -2.0 * side_error - 0.20 * normal.dot(state.velocity), -limits_.max_linear_speed,
    limits_.max_linear_speed);
  const bool ready = registered && yaw_ready && std::abs(lateral_error) < 0.045;
  const double predicted_yaw_error = std::min(kPi / 2, std::abs(passage_yaw_rate_) * reaction_time);
  // 求交已计入完整占用格和制动位移，余量只需覆盖执行窗口内可能的额外偏航。
  const Eigen::Vector2d half_size =
    passage_half_size_.array() + passage_half_size_.norm() * std::sin(predicted_yaw_error);
  const ObservedWall observed_wall{
    lidar_layer,
    wall_center + center_shift * normal,
    normal,
    lane.half_width - 0.5 * grid->getResolution(),
    lane.wall_begin - sample_s,
    lane.wall_end - sample_s};
  Eigen::Vector2d obstacle = Eigen::Vector2d::Zero();
  const char * blocking_grid = "合成图";
  bool isolated_live_obstacle = false;
  const auto sweep = [&](
                       const Eigen::Vector2d & velocity, const Eigen::Vector2d & heading,
                       const Eigen::Vector2d & size, bool permit_separation) {
    // 纵向定位误差按本次足迹的朝向投影，转向和直行使用同一套先验及观测证据。
    const Eigen::Vector2d perpendicular(-heading.y(), heading.x());
    const Eigen::Vector2d prior_size =
      size + kAxialSafetyMargin *
               Eigen::Vector2d(std::abs(axis.dot(heading)), std::abs(axis.dot(perpendicular)));
    isolated_live_obstacle = false;
    if (!map_bias) {
      blocking_grid = "合成图";
      return sweepClear(
        *grid, base_position, heading, prior_size, velocity, reaction_time, brake_deceleration,
        &obstacle, passage_corner_cut_, true, permit_separation);
    }
    if (!sweepClear(
          *observed_grid, base_position, heading, size, velocity, reaction_time, brake_deceleration,
          &obstacle, passage_corner_cut_, false, permit_separation, &observed_wall)) {
      blocking_grid = "实时图";
      unsigned int x, y;
      const bool held = observed_wall.layer &&
                        observed_grid->worldToMap(obstacle.x(), obstacle.y(), x, y) &&
                        !observed_wall.layer->observedBounds(x, y);
      isolated_live_obstacle = held || isolatedObservation(*observed_grid, obstacle);
      return false;
    }
    const Eigen::Vector2d map_axis = to_planning.inverse() * heading;
    const Eigen::Vector2d map_velocity = to_planning.inverse() * velocity;
    const ObservedWall original_wall{
      nullptr,
      lane.point(sample_s),
      lane.normal(),
      observed_wall.inner_band,
      observed_wall.along_min,
      observed_wall.along_max,
      passage_registration_->observed_side};
    if (
      passage_registration_->single_wall &&
      !sweepClear(
        *prior_grid, position, map_axis, prior_size, map_velocity, reaction_time,
        brake_deceleration, &obstacle, passage_corner_cut_, true, permit_separation,
        &original_wall)) {
      blocking_grid = "单侧配准的原位先验图";
      obstacle = to_planning * obstacle + translation;
      return false;
    }
    // 仅修正先验图覆盖侧壁的边格；梁下中线上的实体与未知格照常否决。
    const ObservedWall prior_wall{
      nullptr,
      lane.point(sample_s),
      lane.normal(),
      passage_static_half_width_ - std::sqrt(2.0) * prior_grid->getResolution(),
      observed_wall.along_min,
      observed_wall.along_max,
      0,
      passage_static_half_width_};
    const Eigen::Vector2d shifted = position - *map_bias * lane.normal();
    const bool ok = sweepClear(
      *prior_grid, shifted, map_axis, prior_size, map_velocity, reaction_time, brake_deceleration,
      &obstacle, passage_corner_cut_, true, permit_separation, &prior_wall);
    if (!ok) {
      blocking_grid = "先验图";
      obstacle = to_planning * obstacle + translation + *map_bias * normal;
    }
    return ok;
  };
  const auto safe = [&](const Eigen::Vector2d & velocity, bool permit_separation = false) {
    return sweep(velocity, body_axis, half_size, permit_separation);
  };
  const auto chooseVelocity = [&](
                                double longitudinal, double transverse,
                                bool centering = false) -> std::optional<Eigen::Vector2d> {
    const Eigen::Vector2d axial = direction * longitudinal * axis;
    const Eigen::Vector2d tracking = axial + transverse * normal;
    if (safe(tracking, true)) {
      return tracking;
    }
    if (centering && std::abs(transverse) > 1e-6 && safe(transverse * normal, true)) {
      return transverse * normal;
    }
    if (std::abs(transverse) > 1e-6 && std::abs(longitudinal) > 1e-6 && safe(axial, true)) {
      return axial;
    }
    // 对同一方向缩短制动包络，二分求当前截面允许的速度。
    double low = 0.0, high = 1.0;
    while ((high - low) * tracking.norm() > 0.015) {
      const double mid = 0.5 * (low + high);
      if (safe(mid * tracking, true)) {
        low = mid;
      } else {
        high = mid;
      }
    }
    if (low > 0.0) {
      return low * tracking;
    }
    return std::nullopt;
  };
  // 从上一拍实际下发的参考速度按加速度积分，避免坡阻和里程计滞后反复压低油门。
  const auto limits = planarLimits();
  const double dt_control = now - last_control_stamp_;
  const bool fresh_input =
    has_previous_input_ && has_last_control_stamp_ && dt_control > 0.0 && dt_control < kPoseTimeout;
  const double axial_reference =
    direction *
    axis.dot(fresh_input ? Eigen::Vector2d(previous_applied_input_.head<2>()) : state.velocity);
  const double increment = limits.accel * (fresh_input ? dt_control : prediction_dt_);
  const double traverse_speed =
    std::clamp(std::max(0.0, axial_reference) + increment, 0.0, limits.speed);
  const auto forward = chooseVelocity(traverse_speed, lateral);
  const bool forward_clear = forward.has_value();
  // 助跑末端已对齐且制动距离内通畅时锁定本次穿越，避免栅格闪动撤销入洞。
  const auto phase = passage_progress_.step(
    along, wall_entry - 0.35, wall_entry, exit, ready, forward_clear, now, isolated_live_obstacle,
    std::abs(lateral_error) +
      half_size.norm() * (std::abs(yaw_error) + reaction_time * std::abs(passage_yaw_rate_)));
  if (
    phase == PassagePhase::traverse && path_request_pub_ &&
    exit - along <= passage_half_size_.norm() + brake_distance) {
    // 过洞控制继续持有速度输出，规划端提前用最新定位生成出口衔接轨迹。
    publishExternalRequestIfDue(limits);
  }
  if (phase == PassagePhase::clear) {
    const bool parked_inside_wall = exit < wall_exit && lane.overlaps(position, rotation_clearance);
    if (!parked_inside_wall) {
      std::lock_guard<std::mutex> path_lock(path_mutex_);
      passage_egress_ = PassageEgress{*passage_preview_, path_version_, now + 1.0};
    }
    releasePassage(stamp);
    if (parked_inside_wall) {
      return stopCommand(node, "出梁后在侧壁范围内停车", now);
    }
    return std::nullopt;
  }
  if (phase == PassagePhase::blocked) {
    std_msgs::msg::UInt32 exclusion;
    exclusion.data = index;
    passage_exclusion_pub_->publish(exclusion);
    passage_retry_at_[index] = now + 12.0;
    releasePassage(stamp);
    invalidateTrajectory("通道已临时绕开", now);
    return stopCommand(node, "通道堵塞，等待新路径", now);
  }

  const auto rotation_clear = [&]() {
    const int samples = std::max(1, static_cast<int>(std::ceil(std::abs(yaw_error) / 0.04)));
    const Eigen::Vector2d padded = passage_half_size_.array() + 0.014;
    for (int i = 0; i <= samples; ++i) {
      const Eigen::Vector2d heading = Eigen::Rotation2Dd(-yaw_error * i / samples) * body_axis;
      if (!sweep(Eigen::Vector2d::Zero(), heading, padded, false)) {
        return false;
      }
    }
    return true;
  };
  if ((std::abs(yaw_error) <= 0.06 && forward_clear) || rotation_clear()) {
    rotation.twist.angular.z =
      heading_pub_ ? (confirmed ? feedback->yaw_rate_command : 0.0)
                   : std::clamp(-3.0 * yaw_error - 0.15 * passage_yaw_rate_, -1.5, 1.5);
  }
  passage_rotation_pub_->publish(rotation);

  // v*t + v²/(2a) 不能超过到停车边界的距离。
  const auto speedForRoom = [&](double room) {
    room = std::max(0.0, room);
    return room > 0.0
             ? 2.0 * room /
                 (reaction_time +
                  std::sqrt(reaction_time * reaction_time + 2.0 * room / brake_deceleration))
             : 0.0;
  };
  double expected_longitudinal;
  if (phase == PassagePhase::reverse) {
    const double retreat = std::min(
      {limits.speed, std::max(0.0, -axial_reference) + increment,
       speedForRoom(along - wall_entry + 0.18)});
    expected_longitudinal = yaw_ready ? -retreat : 0.0;
  } else if (phase == PassagePhase::traverse || ready) {
    const bool heading_held = heading_pub_ ? chassis_ready : std::abs(yaw_error) < 0.08;
    expected_longitudinal = heading_held ? traverse_speed : 0.0;
  } else {
    const double alignment_room =
      yaw_ready ? 0.0 : passage_half_size_.norm() - passage_half_size_.x();
    const double room = std::max(0.0, wall_entry - along - 0.06 - alignment_room);
    expected_longitudinal = std::min(traverse_speed, speedForRoom(room));
    if (std::abs(lateral_error) >= 0.045) {
      // 到入口时同时完成横向位移，避免先冲到侧唇再用极小斜向指令磨蹭。
      expected_longitudinal =
        std::min(expected_longitudinal, room * std::abs(lateral / lateral_error));
    }
  }
  if (goal_room && expected_longitudinal > 0.0) {
    expected_longitudinal = std::min(expected_longitudinal, speedForRoom(*goal_room));
  }
  if (exit < wall_exit && expected_longitudinal > 0.0) {
    expected_longitudinal =
      std::min(expected_longitudinal, 1.4 * std::max(0.0, exit - along + 0.04));
  }
  // 扫掠体只限制会碰撞的速度和方向，保留仍合法的慢速轴向运动，避免误判为卡滞。
  const auto selection =
    expected_longitudinal == traverse_speed && phase != PassagePhase::align
      ? forward
      : chooseVelocity(expected_longitudinal, lateral, phase == PassagePhase::align && !ready);
  Eigen::Vector2d desired = selection.value_or(Eigen::Vector2d::Zero());
  if ((state.velocity.norm() >= 0.04 && !safe(state.velocity, true)) || !selection) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "通道制动扫掠体触及%s，车体 (%.3f, %.3f)，占用格 (%.3f, %.3f)，横偏 %.3f m", blocking_grid,
      base_position.x(), base_position.y(), obstacle.x(), obstacle.y(), lateral_error);
    const double blocked_side = normal.dot(obstacle - base_position);
    double recenter_speed = std::clamp(lateral, -0.06, 0.06);
    if (std::abs(blocked_side) >= 0.75 * half_size.y()) {
      const double away = -std::copysign(0.06, blocked_side);
      if (std::abs(lateral_error + away * 0.5) <= 0.08) {
        // 静止时可以离开压住足迹的侧唇；倒车与避唇平移在不同控制周期执行。
        recenter_speed = away;
      }
    }
    const Eigen::Vector2d recenter = recenter_speed * normal;
    const bool stationary = state.velocity.norm() < 0.04;
    desired = stationary && safe(recenter, true) ? recenter : Eigen::Vector2d::Zero();
  }
  const double desired_speed = desired.norm();
  if (desired_speed > limits_.max_linear_speed) {
    desired *= limits_.max_linear_speed / desired_speed;
  }
  const Eigen::Vector2d output = velocityInCommandFrame(desired, state.yaw, command_frame_mode_);
  geometry_msgs::msg::TwistStamped command;
  command.header.stamp = stamp;
  command.header.frame_id = command_frame_;
  command.twist.linear.x = output.x();
  command.twist.linear.y = output.y();
  previous_applied_input_ = Eigen::VectorXd::Zero(mpc_model_.inputDim());
  previous_applied_input_.head<2>() = desired;
  has_previous_input_ = true;
  last_control_stamp_ = now;
  has_last_control_stamp_ = true;
  diagnostics_.requested_vx = output.x();
  diagnostics_.requested_vy = output.y();
  diagnostics_.command_owner =
    phase == PassagePhase::align
      ? "passage_align"
      : (phase == PassagePhase::traverse ? "passage_traverse" : "passage_reverse");
  diagnostics_.stop_reason = desired.squaredNorm() > 1e-8 ? "none" : "通道制动";
  diagnostics_.planning_result = diagnostics_.command_owner;
  return command;
}

}  // namespace srm27_minco_controller
