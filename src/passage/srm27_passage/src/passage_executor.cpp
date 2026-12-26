// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include "srm27_passage/passage_executor.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_util/node_utils.hpp"
#include "srm27_costmap_plugins/layers/intensity_voxel_layer.hpp"
#include "srm27_passage/passage_walls.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace srm27_passage
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kPoseTimeout = 0.25;
// Terrain processing and the costmap tick add latency beyond the pose stream.
// The actual observation age is also included in every braking sweep below.
constexpr double kPointCloudTimeout = 0.35;
constexpr double kAxialSafetyMargin = 0.06;
constexpr double kDecisionCmdTimeout = 0.50;
constexpr double kPassageCruiseFloor = 0.80;
// Leave extra longitudinal room beyond the circumscribed footprint at a
// narrow portal. The first revised margin still left the first few yaw-sweep
// samples intersecting the mapped side wall, so staging backs off another
// 0.20 m before the final swept-footprint authorization.
constexpr double kRotationStageExtraMargin = 0.65;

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
  // Bound the swept OBB by its projected half extents. A circumscribed square
  // scans several times more costmap cells for this long, narrow chassis,
  // especially during braking sweeps. The cell half-width is retained on each
  // world axis so the candidate set remains conservative before exact tests.
  const Eigen::Vector2d perpendicular(-axis.y(), axis.x());
  const double extent_x = std::abs(axis.x()) * half_size.x() +
                          std::abs(perpendicular.x()) * half_size.y() +
                          std::abs(half_displacement.x()) + 0.5 * resolution;
  const double extent_y = std::abs(axis.y()) * half_size.x() +
                          std::abs(perpendicular.y()) * half_size.y() +
                          std::abs(half_displacement.y()) + 0.5 * resolution;
  int x0, x1, y0, y1;
  grid.worldToMapNoBounds(position.x() - extent_x, position.y() - extent_y, x0, y0);
  grid.worldToMapNoBounds(position.x() + extent_x, position.y() + extent_y, x1, y1);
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
      if (intersectsCell(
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

bool sweepClear(
  const nav2_costmap_2d::Costmap2D & grid, const Eigen::Vector2d & position,
  const Eigen::Vector2d & axis, const Eigen::Vector2d & half_size, const Eigen::Vector2d & velocity,
  double reaction_time, double deceleration, Eigen::Vector2d * obstacle, double corner_cut,
  bool block_unknown = true, bool permit_separation = false, const ObservedWall * wall = nullptr)
{
  const double speed = velocity.norm();
  if (speed < 1e-6) {
    return footprintClear(
      grid, position, axis, half_size, Eigen::Vector2d::Zero(), obstacle, corner_cut, block_unknown,
      false, wall);
  }
  const double stopping = deceleration > 0.0
                            ? speed * reaction_time + speed * speed / (2.0 * deceleration)
                            : speed * reaction_time;
  const Eigen::Vector2d half_displacement = 0.5 * stopping * (velocity / speed);
  return footprintClear(
    grid, position + half_displacement, axis, half_size, half_displacement, obstacle, corner_cut,
    block_unknown, permit_separation, wall);
}

bool isolatedObservation(const nav2_costmap_2d::Costmap2D & grid, const Eigen::Vector2d & point)
{
  unsigned int cx, cy;
  if (!grid.worldToMap(point.x(), point.y(), cx, cy)) {
    return false;
  }
  int occupied = 0;
  for (int dy = -2; dy <= 2; ++dy) {
    for (int dx = -2; dx <= 2; ++dx) {
      const int x = static_cast<int>(cx) + dx, y = static_cast<int>(cy) + dy;
      if (
        x >= 0 && y >= 0 && x < static_cast<int>(grid.getSizeInCellsX()) &&
        y < static_cast<int>(grid.getSizeInCellsY()) &&
        grid.getCost(x, y) >= nav2_costmap_2d::LETHAL_OBSTACLE) {
        ++occupied;
      }
    }
  }
  return occupied <= 3;
}

std::uint8_t phaseToMsg(PassagePhase phase)
{
  using Msg = srm27_minco_interfaces::msg::PassageState;
  switch (phase) {
    case PassagePhase::align:
      return Msg::PHASE_ALIGN;
    case PassagePhase::traverse:
      return Msg::PHASE_TRAVERSE;
    case PassagePhase::reverse:
      return Msg::PHASE_REVERSE;
    case PassagePhase::blocked:
      return Msg::PHASE_BLOCKED;
    case PassagePhase::clear:
      return Msg::PHASE_IDLE;
  }
  return Msg::PHASE_IDLE;
}

}  // namespace

void PassageExecutor::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & plugin_name,
  const std::shared_ptr<tf2_ros::Buffer> & tf,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros)
{
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  const auto param = plugin_name + ".passage.model";
  nav2_util::declare_parameter_if_not_declared(
    node, param, rclcpp::ParameterValue(std::vector<double>{}));
  lanes_ = parsePassages(node->get_parameter(param).as_double_array());
  retry_at_.assign(lanes_.size(), 0.0);
  if (lanes_.empty()) {
    return;
  }
  const double frequency = costmap_ros_->get_parameter("update_frequency").as_double();
  costmap_period_ = frequency > 0.0 ? 1.0 / frequency : 0.0;
  const auto width = plugin_name + ".passage.static_half_width";
  nav2_util::declare_parameter_if_not_declared(node, width, rclcpp::ParameterValue(0.0));
  static_half_width_ = node->get_parameter(width).as_double();
  if (!std::isfinite(static_half_width_) || static_half_width_ < 0.0) {
    throw std::invalid_argument("侧壁标定半宽必须为有限非负数");
  }
  const auto forward = plugin_name + ".passage.forward_yaw";
  nav2_util::declare_parameter_if_not_declared(node, forward, rclcpp::ParameterValue(0.0));
  forward_yaw_ = node->get_parameter(forward).as_double();
  if (!std::isfinite(forward_yaw_)) {
    throw std::invalid_argument("过洞前向角必须为有限值");
  }
  const auto gimbal = plugin_name + ".passage.lower_gimbal";
  nav2_util::declare_parameter_if_not_declared(node, gimbal, rclcpp::ParameterValue(true));
  lower_gimbal_enabled_ = node->get_parameter(gimbal).as_bool();

  heading_pub_ = node->create_publisher<HeadingRequest>("passage/heading_request", 1);
  heading_sub_ = node->create_subscription<HeadingFeedback>(
    "passage/heading_feedback", 1,
    [this](HeadingFeedback::ConstSharedPtr msg) {std::atomic_store(&heading_feedback_, msg);});
  state_pub_ = node->create_publisher<PassageStateMsg>("passage/state", 1);
  decision_cmd_sub_ = node->create_subscription<PassageCommandMsg>(
    "passage/decision_command", 1,
    [this](PassageCommandMsg::ConstSharedPtr msg) {std::atomic_store(&decision_cmd_, msg);});
  const auto footprint = plugin_name + ".passage.half_size";
  nav2_util::declare_parameter_if_not_declared(
    node, footprint, rclcpp::ParameterValue(std::vector<double>{}));
  const auto size = node->get_parameter(footprint).as_double_array();
  if (size.size() != 2 || !std::all_of(size.begin(), size.end(), [](double value) {
        return std::isfinite(value) && value > 0.0 && value <= 1.0;
      })) {
    throw std::invalid_argument("通道足迹半尺寸无效");
  }
  half_size_ = {size[0], size[1]};
  const auto lateral = plugin_name + ".passage.lateral_offset";
  nav2_util::declare_parameter_if_not_declared(node, lateral, rclcpp::ParameterValue(0.0));
  lateral_offset_ = node->get_parameter(lateral).as_double();
  if (!std::isfinite(lateral_offset_) || std::abs(lateral_offset_) >= half_size_.y()) {
    throw std::invalid_argument("过洞横向偏置必须小于车体半宽");
  }
  const auto corner = plugin_name + ".passage.corner_cut";
  nav2_util::declare_parameter_if_not_declared(node, corner, rclcpp::ParameterValue(0.0));
  corner_cut_ = node->get_parameter(corner).as_double();
  if (
    !std::isfinite(corner_cut_) || corner_cut_ < 0.0 ||
    corner_cut_ >= half_size_.minCoeff()) {
    throw std::invalid_argument("通道足迹切角无效");
  }
  occupancy_pub_ =
    node->create_publisher<geometry_msgs::msg::PolygonStamped>("passage/occupied_region", 1);
  exclusion_pub_ = node->create_publisher<std_msgs::msg::UInt32>("passage/blocked_lane", 10);
  commit_pub_ = node->create_publisher<std_msgs::msg::Header>("passage/commit", 1);
}

void PassageExecutor::activate()
{
  if (heading_pub_) {heading_pub_->on_activate();}
  if (state_pub_) {state_pub_->on_activate();}
  if (occupancy_pub_) {occupancy_pub_->on_activate();}
  if (exclusion_pub_) {exclusion_pub_->on_activate();}
  if (commit_pub_) {commit_pub_->on_activate();}
}

void PassageExecutor::deactivate(const rclcpp::Time & stamp)
{
  release(stamp);
  if (heading_pub_) {heading_pub_->on_deactivate();}
  if (state_pub_) {state_pub_->on_deactivate();}
  if (occupancy_pub_) {occupancy_pub_->on_deactivate();}
  if (exclusion_pub_) {exclusion_pub_->on_deactivate();}
  if (commit_pub_) {commit_pub_->on_deactivate();}
}

void PassageExecutor::cleanup()
{
  heading_active_ = false;
  heading_pub_.reset();
  heading_sub_.reset();
  std::atomic_store(&heading_feedback_, HeadingFeedback::ConstSharedPtr{});
  state_pub_.reset();
  decision_cmd_sub_.reset();
  std::atomic_store(&decision_cmd_, PassageCommandMsg::ConstSharedPtr{});
  occupancy_pub_.reset();
  exclusion_pub_.reset();
  commit_pub_.reset();
  lanes_.clear();
  retry_at_.clear();
  preview_.reset();
  egress_.reset();
  registration_.reset();
  locked_ = false;
  occupied_ = false;
  pose_stamp_ = -1.0;
  yaw_rate_ = 0.0;
  last_state_pub_stamp_ = -1.0;
  last_wall_scan_stamp_ = -1.0;
}

bool PassageExecutor::shouldIgnoreSameGoalPlan(
  const nav_msgs::msg::Path & incoming, const nav_msgs::msg::Path & current,
  const std::string & current_frame, double goal_tolerance) const
{
  if (!locked_ || current_frame != incoming.header.frame_id || current.poses.empty() ||
      incoming.poses.empty()) {
    return false;
  }
  const auto & new_goal = incoming.poses.back().pose.position;
  const auto & old_goal = current.poses.back().pose.position;
  return std::hypot(old_goal.x - new_goal.x, old_goal.y - new_goal.y) <= goal_tolerance;
}

void PassageExecutor::onNewGoal(const nav_msgs::msg::Path & new_path, const rclcpp::Time & stamp)
{
  if (!locked_ || !preview_) {
    return;
  }
  if (!occupied_ && progress_.phase() == PassagePhase::align) {
    release(stamp);
    return;
  }
  // 车身已在通道内且新目标位于入口后方，若未过通道中点则改为受控轴向退回，避免向反方向硬穿整条长洞。
  if (occupied_ && tf_ && new_path.header.frame_id == "map" && !new_path.poses.empty()) {
    try {
      const auto base = tf_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const Eigen::Vector2d pos(base.transform.translation.x, base.transform.translation.y);
      const auto & lane = lanes_[preview_->lane];
      const int dir = preview_->direction;
      const double along = dir * lane.project(pos).x();
      const double goal_along = dir * lane.project(pathPoint(new_path.poses.back())).x();
      const double wall_entry_raw = dir * (dir > 0 ? lane.wall_begin : lane.wall_end);
      const double wall_mid = 0.5 * dir * (lane.wall_begin + lane.wall_end);
      if (goal_along < wall_entry_raw && along < wall_mid) {
        progress_.requestReverse(along, stamp.seconds());
      }
    } catch (const tf2::TransformException &) {
      // TF 暂不可用时保持原方向安全出洞。
    }
  }
}

void PassageExecutor::onControlGap(double call_gap, const rclcpp::Time & stamp)
{
  if (locked_ && !occupied_ && call_gap > 0.5) {
    release(stamp);
  }
}

void PassageExecutor::publishCommit(const rclcpp::Time & stamp, bool committed)
{
  if (!commit_pub_) {
    return;
  }
  std_msgs::msg::Header lease;
  lease.stamp = stamp;
  if (committed) {
    lease.frame_id = "map";
  }
  commit_pub_->publish(lease);
}

void PassageExecutor::publishHeading(
  const rclcpp::Time & stamp, double yaw, bool enabled, bool lower_gimbal)
{
  if (!heading_pub_) {
    return;
  }
  HeadingRequest request;
  request.stamp = stamp;
  request.request_id = heading_id_;
  request.enabled = enabled;
  request.yaw = yaw;
  request.lower_gimbal = enabled && lower_gimbal;
  heading_pub_->publish(request);
  heading_active_ = enabled;
}

void PassageExecutor::publishOccupancy(const Passage & lane, const rclcpp::Time & stamp)
{
  if (!occupancy_pub_) {
    return;
  }
  const double pad = std::hypot(half_size_.x(), half_size_.y() + std::abs(lateral_offset_)) + 0.06;
  const double begin = lane.wall_begin - pad;
  const double end = lane.wall_end + pad;
  const double width = lane.half_width;
  geometry_msgs::msg::PolygonStamped region;
  region.header.stamp = stamp;
  region.header.frame_id = "map";
  for (const auto & corner : {
         lane.point(begin, -width), lane.point(end, -width), lane.point(end, width),
         lane.point(begin, width)}) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(corner.x());
    point.y = static_cast<float>(corner.y());
    region.polygon.points.push_back(point);
  }
  occupancy_pub_->publish(region);
}

void PassageExecutor::publishState(
  const rclcpp::Time & stamp, std::uint8_t phase_code, int lane_index, int direction,
  double target_yaw, double distance_to_entry, bool committed, bool under_beam,
  bool lower_gimbal_requested, bool chassis_ready, std::uint32_t blocked_lane)
{
  if (!state_pub_) {
    return;
  }
  PassageStateMsg msg;
  msg.stamp = stamp;
  msg.phase = phase_code;
  msg.lane_index = lane_index;
  msg.direction = static_cast<int8_t>(direction);
  msg.target_yaw = target_yaw;
  msg.distance_to_entry = distance_to_entry;
  msg.committed = committed;
  msg.under_beam = under_beam;
  msg.lower_gimbal_requested = lower_gimbal_requested;
  msg.chassis_ready = chassis_ready;
  msg.blocked_lane = blocked_lane;
  state_pub_->publish(msg);
  last_state_pub_stamp_ = stamp.seconds();
}

bool PassageExecutor::isUnderAnyBeam(const Eigen::Vector2d & position, double clearance) const
{
  for (const auto & lane : lanes_) {
    if (lane.overlaps(position, clearance)) {
      return true;
    }
  }
  return false;
}

void PassageExecutor::release(const rclcpp::Time & stamp)
{
  // 梁下保护可以在预览和锁存都已释放后单独接管航向。
  if (!preview_ && !locked_ && !heading_active_) {
    return;
  }
  publishHeading(stamp, heading_, false, false);
  preview_.reset();
  locked_ = false;
  rotation_authorized_ = false;
  registration_.reset();
  occupied_ = false;
  pose_stamp_ = -1.0;
  yaw_rate_ = 0.0;
  last_wall_scan_stamp_ = -1.0;
  publishCommit(stamp, false);
  publishState(
    stamp, PassageStateMsg::PHASE_IDLE, -1, 0, heading_, 0.0, false, false, false, false, 0);
}

std::optional<PassageExecutor::StepOutput> PassageExecutor::step(
  const StepInput & input, const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  if (lanes_.empty()) {
    return std::nullopt;
  }

  const auto stamp = node->now();
  const double now = stamp.seconds();
  const auto hold = [&](const char * reason) -> std::optional<StepOutput> {
    if (!preview_ && (!egress_ || now >= egress_->replan_deadline)) {
      return std::nullopt;
    }
    if (locked_) {
      publishCommit(stamp, true);
    }
    StepOutput out;
    out.command = input.make_stop_command(reason, now);
    out.owner = locked_ ? "passage_hold" : "passage_egress";
    out.stop_reason = reason;
    return out;
  };

  geometry_msgs::msg::TransformStamped base, planning;
  try {
    base = tf_->lookupTransform("map", "base_link", tf2::TimePointZero);
    planning = tf_->lookupTransform(input.planning_frame, "map", tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return hold("通道定位或地图暂不可用");
  }
  const rclcpp::Time pose_stamp(base.header.stamp, stamp.get_clock_type());
  const double age = (stamp - pose_stamp).seconds();
  const double yaw = tf2::getYaw(base.transform.rotation);
  const Eigen::Vector2d position(base.transform.translation.x, base.transform.translation.y);
  if (age < -0.05 || age > kPoseTimeout || !std::isfinite(yaw) || !position.allFinite()) {
    return hold("通道定位或地图暂不可用");
  }

  const double rotation_clearance = std::hypot(half_size_.x(), half_size_.y() + std::abs(lateral_offset_)) + 0.06;
  const bool under_any_beam = isUnderAnyBeam(position, rotation_clearance);

  // 读取决策层下发的过洞协同指令（新鲜窗口 0.5 s）。
  const auto decision_cmd = std::atomic_load(&decision_cmd_);
  const bool decision_cmd_fresh =
    decision_cmd &&
    std::abs(now - rclcpp::Time(decision_cmd->stamp).seconds()) <= kDecisionCmdTimeout;
  const std::uint8_t decision_action =
    decision_cmd_fresh ? decision_cmd->action : PassageCommandMsg::ACTION_ALLOW;
  const bool lower_gimbal_req =
    lower_gimbal_enabled_ && (!decision_cmd_fresh || decision_cmd->lower_gimbal || under_any_beam);

  if (!locked_) {
    std::optional<PassagePreview> candidate;
    bool wait_for_exit_plan = false;
    if (
      input.raw_path && input.raw_path->header.frame_id == "map" &&
      !input.raw_path->poses.empty() && !input.recovering) {
      candidate = previewPassage(*input.raw_path, lanes_, position);
      if (egress_) {
        wait_for_exit_plan = egress_->waitForPlan(
          candidate, lanes_[egress_->completed.lane], pathPoint(input.raw_path->poses.back()),
          input.path_version, now);
      }
    }
    if (!under_any_beam && !preview_ && heading_active_) {
      release(stamp);
    }
    if (wait_for_exit_plan) {
      publishState(
        stamp, PassageStateMsg::PHASE_IDLE, static_cast<int>(egress_->completed.lane),
        egress_->completed.direction, heading_, 0.0, false, under_any_beam, under_any_beam, false);
      StepOutput out;
      out.command = input.make_stop_command("等待出口外的新路径", now);
      out.owner = "passage_egress";
      out.stop_reason = "等待出口外的新路径";
      return out;
    }
    egress_.reset();

    // 决策在洞外显式取消准备时立刻撤回预告并交还普通导航。
    if (!candidate || (decision_action == PassageCommandMsg::ACTION_ABORT_OUTSIDE && !under_any_beam)) {
      if (preview_ || !under_any_beam) {
        release(stamp);
      }
      if (under_any_beam) {
        // 即使当前没有穿洞路径，只要车身仍在梁/侧壁包络内仍需保持机械安全锁。
        publishHeading(stamp, yaw, true, lower_gimbal_enabled_);
      }
      if (now - last_state_pub_stamp_ >= 0.08 || under_any_beam) {
        publishState(
          stamp, PassageStateMsg::PHASE_IDLE, -1, 0, yaw, 0.0, false, under_any_beam,
          under_any_beam && lower_gimbal_enabled_, false);
      }
      return std::nullopt;
    }
    if (now < retry_at_[candidate->lane]) {
      release(stamp);
      publishState(
        stamp, PassageStateMsg::PHASE_BLOCKED, static_cast<int>(candidate->lane),
        candidate->direction, heading_, candidate->distance, false, under_any_beam, under_any_beam,
        false, static_cast<std::uint32_t>(candidate->lane));
      StepOutput out;
      out.command = input.make_stop_command("通道暂缓重进，等待绕行路径", now);
      out.owner = "passage_blocked";
      out.stop_reason = "通道暂缓重进，等待绕行路径";
      return out;
    }
    const auto & lane = lanes_[candidate->lane];
    if (
      !preview_ || candidate->lane != preview_->lane ||
      candidate->direction != preview_->direction) {
      const double lane_heading = std::atan2(lane.axis.y(), lane.axis.x());
      heading_id_ = std::max(heading_id_ + 1, static_cast<uint64_t>(stamp.nanoseconds()));
      // Follow the route's actual passage direction. The chassis yaw offset
      // accounts for the designated forward wheel, including reverse traversal.
      heading_ = srm27_passage::passageHeading(lane_heading, candidate->direction, forward_yaw_);
      registration_.reset();
      progress_.begin(candidate->direction * lane.project(position).x(), now);
    }
    preview_ = candidate;
  }
  if (!preview_) {
    return std::nullopt;
  }

  const auto index = preview_->lane;
  const auto & lane = lanes_[index];
  const int direction = preview_->direction;
  const Eigen::Vector2d sl = lane.project(position);
  const double along = direction * sl.x();
  const double end_pad = half_size_.x() + kAxialSafetyMargin;
  const double wall_entry = direction * (direction > 0 ? lane.wall_begin : lane.wall_end) - end_pad;
  const double portal_entry =
    direction * (direction > 0 ? lane.portal_begin : lane.portal_end) - end_pad;
  // 非对称护墙通道（如一侧护墙远伸出、另一侧为开阔入口）允许全局路径在门洞前从开阔侧斜切入中线；
  // 将对齐与锁存入口前移到路径实际切入走廊处（不超过门洞前安全边界），消除 MINCO 失效与未锁存的死区。
  const double align_entry =
    std::clamp(
      preview_->entry_along - end_pad,
      direction * (direction > 0 ? lane.wall_begin : lane.wall_end) - rotation_clearance -
      kRotationStageExtraMargin,
      std::max(wall_entry, portal_entry));
  const double latch_entry =
    std::clamp(
      preview_->entry_along,
      direction * (direction > 0 ? lane.wall_begin : lane.wall_end) - rotation_clearance -
      kRotationStageExtraMargin,
      std::max(wall_entry, portal_entry));
  const double wall_exit = direction * (direction > 0 ? lane.wall_end : lane.wall_begin) + end_pad;
  const double portal_clear =
    direction * (direction > 0 ? lane.portal_end : lane.portal_begin) + end_pad;
  double exit = wall_exit;
  std::optional<double> goal_room;
  if (input.raw_path && input.raw_path->header.frame_id == "map" && !input.raw_path->poses.empty()) {
    const Eigen::Vector2d goal = lane.project(pathPoint(input.raw_path->poses.back()));
    const double target_s = direction * goal.x();
    goal_room = (goal - sl).norm();
    if (std::abs(goal.y()) <= lane.half_width && target_s >= portal_clear) {
      // 门洞后但侧壁内的目标允许停稳，驻车期间继续保留底盘航向。
      exit = std::min(wall_exit, std::max(portal_clear, target_s - 0.06));
    }
  }
  occupied_ = lane.overlaps(position, rotation_clearance);
  const bool under_beam = occupied_ || under_any_beam;
  if (occupied_) {
    publishOccupancy(lane, stamp);
  }

  // 决策层主动指令：洞外取消或洞内受控轴向退洞。
  if (decision_action == PassageCommandMsg::ACTION_ABORT_OUTSIDE && !under_beam) {
    release(stamp);
    return std::nullopt;
  }
  if (decision_action == PassageCommandMsg::ACTION_REVERSE_EXIT && locked_) {
    progress_.requestReverse(along, now);
  }

  const double dt = pose_stamp.seconds() - pose_stamp_;
  if (pose_stamp_ < 0.0 || dt >= kPoseTimeout) {
    yaw_ = yaw;
    pose_stamp_ = pose_stamp.seconds();
    yaw_rate_ = 0.0;
  } else if (dt >= 0.015) {
    // 对高频率 TF 偏航差分做一阶低通滤波，抑制坡道微抖或时间戳量化放大出的假角速度尖峰。
    const double raw_rate = std::remainder(yaw - yaw_, 2.0 * kPi) / dt;
    const double alpha = std::clamp(dt / 0.08, 0.15, 1.0);
    yaw_rate_ += alpha * (raw_rate - yaw_rate_);
    yaw_ = yaw;
    pose_stamp_ = pose_stamp.seconds();
  }

  const auto feedback = std::atomic_load(&heading_feedback_);
  const double feedback_age = feedback ? now - rclcpp::Time(feedback->stamp).seconds() : 1.0;
  const bool confirmed = feedback && feedback->request_id == heading_id_ &&
                         feedback_age >= -0.05 && feedback_age <= 0.18 &&
                         std::isfinite(feedback->yaw_rate_command);
  const bool feedback_ready =
    confirmed && feedback->aligned &&
    (!lower_gimbal_req || (feedback->gimbal_lowered && feedback->ready));

  // 入口外只发布预告，不提前驱动底盘转向。锁存后先在扫掠安全范围内完成粗 yaw 对齐，
  // 再用稳定朝向下的雷达观测配准边界，避免斜向视野不足时边走边配准。
  const double speed = input.velocity.norm();
  const double brake_distance =
    speed * input.reaction_time + speed * speed / (2.0 * input.brake_deceleration);
  if (
    !locked_ &&
    (std::abs(sl.y()) > 0.12 ||
     !shouldLatchPassage(
       along, sl.y(), latch_entry, lane.half_width, std::max(2.00, brake_distance + 0.40)))) {
    publishState(
      stamp, PassageStateMsg::PHASE_PREVIEW, static_cast<int>(index), direction, heading_,
      std::max(0.0, align_entry - along), false, under_beam, false, false);
    return std::nullopt;
  }

  if (!locked_) {
    if (input.invalidate_trajectory) {
      input.invalidate_trajectory("通道接管", now);
    }
    locked_ = true;
    progress_.begin(along, now);
    RCLCPP_INFO(
      node->get_logger(), "锁存过洞通道 %zu，方向 %d，路径版本 %lu，等待入口对齐与下位机就绪",
      index, direction, static_cast<unsigned long>(input.path_version));
  }
  // 对齐也拥有路径，规划和定位后端从本周期开始接收同一个短时授权。
  publishCommit(stamp, true);

  const Eigen::Rotation2Dd to_planning(tf2::getYaw(planning.transform.rotation));
  const Eigen::Vector2d translation(
    planning.transform.translation.x, planning.transform.translation.y);
  const Eigen::Vector2d base_position = to_planning * position + translation;
  const Eigen::Vector2d axis = to_planning * lane.axis;
  const Eigen::Vector2d normal(-axis.y(), axis.x());
  const double footprint_yaw = yaw + forward_yaw_;
  const Eigen::Vector2d body_axis =
    to_planning * Eigen::Vector2d(std::cos(footprint_yaw), std::sin(footprint_yaw));
  auto * grid = costmap_ros_->getCostmap();
  if (!grid || !base_position.allFinite() || !axis.allFinite() || !costmap_ros_->isCurrent()) {
    return hold("通道定位或地图暂不可用");
  }
  // The controller runs at 50 Hz beside the costmap update thread. Never wait
  // for the master-grid mutex here. A busy map means this cycle cannot certify
  // a safe swept command, so hold zero and retry on the next controller tick.
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> grid_lock(
    *grid->getMutex(), std::try_to_lock);
  if (!grid_lock.owns_lock()) {
    return hold("通道代价地图正在更新");
  }

  // 车头抵达侧壁之前就从洞内截面估计中线，避免地图横向误差耗尽入口一侧的余量。
  const double wall_span = lane.wall_end - lane.wall_begin;
  const double section_offset = std::min(0.20, wall_span / 3.0);
  const double wall_buffer = std::min(0.26, wall_span * 0.45);
  const double sample_s = std::clamp(
    sl.x() + direction * half_size_.x(), lane.wall_begin + wall_buffer,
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
  double reaction_time = input.reaction_time;
  const bool independent_layers = prior_grid && observed_grid;
  const auto * lidar_layer =
    dynamic_cast<const srm27_nav_costmap::IntensityVoxelLayer *>(observed_grid.get());
  if (lidar_layer) {
    const double sampled = lidar_layer->lastObservationTime();
    const double observation_age = now - sampled;
    if (sampled <= 0.0 || observation_age < -0.05 || observation_age > kPointCloudTimeout) {
      return hold("通道近场点云暂不可用");
    }
    reaction_time += std::max(0.0, observation_age) + costmap_period_;
  }
  const double registration_range = 0.5 * lane.half_width;
  // 简化洞内穿行策略：进洞前（align 期）完成双侧配准并锁定中线；进入洞内（traverse/reverse）且已获得
  // 双侧截面配准后不再反复重扫侧壁，直接沿锁定中线与下位机锁向稳步前推；若此前仅有临时单侧配准，则继续
  // 扫描直到升级为双侧配准。
  const bool need_wall_scan = shouldScanPassageWalls(
    feedback_ready, progress_.phase() == PassagePhase::align, !registration_,
    registration_ && registration_->single_wall, sample_s - sl.x());
  if (independent_layers) {
    prior_lock = std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>(
      *prior_grid->getMutex(), std::try_to_lock);
    if (!prior_lock.owns_lock()) {
      return hold("通道先验地图正在更新");
    }
    observation_lock = std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>(
      *observed_grid->getMutex(), std::try_to_lock);
    if (!observation_lock.owns_lock()) {
      return hold("通道实时地图正在更新");
    }
    // Live obstacle sweeps still run every controller cycle. Once one wall is
    // registered, only the optional upgrade to a two-wall fit is throttled so
    // repeated six-section scans do not compete with the 50 Hz control loop.
    const double wall_scan_period = registration_ && registration_->single_wall ? 0.35 : 0.20;
    const bool wall_scan_due =
      need_wall_scan &&
      (last_wall_scan_stamp_ < 0.0 || now - last_wall_scan_stamp_ >= wall_scan_period);
    if (wall_scan_due) {
      last_wall_scan_stamp_ = now;
      std::optional<WallMatch> match;
      // Six sections cover the full robot length with the current footprint
      // while halving repeated point-cloud and static-grid scans during align.
      for (int section = 0; section < 6; ++section) {
        const double offset = section * half_size_.x();
        const double s = std::clamp(
          sample_s + direction * offset, lane.wall_begin + wall_buffer,
          lane.wall_end - wall_buffer);
        if (std::abs(s - sl.x()) > 3.6) {
          break;
        }
        auto prior = detectSideWalls(
          *prior_grid, lane.point(s), lane.axis, lane.half_width, half_size_.y(),
          grid->getResolution(), nav2_costmap_2d::LETHAL_OBSTACLE, section_offset);
        if (static_half_width_ > 0.0) {
          // 几何标定比先验栅格的内边缘精确，仅替换实际检测到的侧壁。
          for (auto & face : prior.face) {
            if (face) {face = static_half_width_;}
          }
          if (prior.pair) {prior.pair = SideWalls{0.0, 2.0 * static_half_width_, 0.0};}
        }
        const auto live = detectSideWalls(
          *observed_grid, wall_center + (s - sample_s) * axis, axis, lane.half_width,
          half_size_.y(), registration_range, nav2_costmap_2d::LETHAL_OBSTACLE, section_offset,
          [lidar_layer](unsigned int x, unsigned int y) {
            return lidar_layer ? lidar_layer->observedBounds(x, y) : nullptr;
          });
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
        (!registration_ || registration_->single_wall || !match->single_wall)) {
        const double observed_center = normal.dot(wall_center) + match->observed_shift;
        auto & registration = registration_;
        if (!registration || (registration->single_wall && !match->single_wall)) {
          registration = Registration{
            observed_center, match->prior_shift, match->single_wall, match->observed_side, 0.0};
          RCLCPP_INFO(
            node->get_logger(), "通道%s配准，横向偏移 %.3f m",
            match->single_wall ? "单侧连续边界" : "两侧截面",
            match->observed_shift - match->prior_shift);
        } else if (std::abs(observed_center - registration->live_center) <= grid->getResolution()) {
          registration->live_center += 0.15 * (observed_center - registration->live_center);
        } else if (
          registration->single_wall && match->single_wall &&
          std::abs(match->observed_shift - match->prior_shift) <
            std::abs(registration->live_center - normal.dot(wall_center) - registration->prior_center)) {
          registration->live_center = observed_center;
          registration->prior_center = match->prior_shift;
          registration->observed_side = match->observed_side;
        }
        if (!match->single_wall) {
          const double heading_off = std::clamp(match->heading_offset, -0.06, 0.06);
          registration->heading_offset += 0.08 * (heading_off - registration->heading_offset);
        }
      }
    }
  if (registration_) {
    const double registered_shift = registration_->live_center - normal.dot(wall_center);
    const double bias = registered_shift - registration_->prior_center;
    if (std::abs(bias) <= registration_range) {
      map_bias = bias;
    }
    // A single-wall observation is useful for finding the wall and estimating
    // a heading hint, but it cannot establish the tunnel center by itself.
    // Keep the static centerline for control until the live shift is validated
    // against the prior map. Otherwise one wrong-side match can create a large
    // artificial lateral error and make the safe lateral sweep reject every
    // centering command.
    if (map_bias.has_value()) {
      center_shift = registered_shift;
    }
  }
  } else if (need_wall_scan) {
    // A single combined costmap does not provide an independently validated
    // wall registration. Keep the surveyed lane centerline until a prior/live
    // pair produces map_bias. Using an unqualified wall pair here can shift the
    // controller by an entire wall thickness and make the safe centering sweep
    // reject the only feasible command.
    center_shift = 0.0;
  }

  // Track the footprint centre. The heading stays fixed during a reverse exit.
  const Eigen::Vector2d body_left(-body_axis.y(), body_axis.x());
  const Eigen::Vector2d footprint_center = base_position - lateral_offset_ * body_left;
  const double lateral_error = sl.y() - center_shift - lateral_offset_ * normal.dot(body_left);
  const double wall_heading = registration_ ? registration_->heading_offset : 0.0;
  const double aligned_heading = std::remainder(heading_ + wall_heading, 2.0 * kPi);
  const double yaw_error = std::remainder(yaw - aligned_heading, 2.0 * kPi);
  const bool chassis_ready = feedback_ready;
  // Match the Gazebo / chassis-heading readiness contract. The lower layer
  // reports aligned inside 0.05 rad, so requiring 2 deg here can leave a
  // 0.035–0.05 rad residual permanently stopped with no new heading request.
  const bool yaw_ready = chassis_ready && std::abs(yaw_error) <= 0.05;
  // Gazebo 的近场点云在洞口贴墙或传感器尚未覆盖洞内截面时，可能暂时没有
  // 可用的 live/prior wall match。旋转安全验证已经锁存后，静态 passage 几何
  // 本身仍是一个有效的安全基准。允许这个受限兜底继续做横向回中，避免把
  // 0.1--0.2 m 的侧向误差冻结在入口。它不会直接放行进洞，ready 仍要求
  // yaw 和入口横向误差同时满足，所有速度继续经过完整扫掠检查。
  const bool prior_geometry_authorized =
    independent_layers && rotation_authorized_ && yaw_ready;
  const bool registered =
    !independent_layers || map_bias.has_value() || prior_geometry_authorized;
  if (prior_geometry_authorized && !map_bias.has_value()) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1500,
      "过洞使用已授权先验几何兜底，等待横向回中后进入");
  }
  // A 5 cm occupancy grid cannot reliably distinguish a 4.5 cm lateral error
  // from a centred pose. Keep the entry gate just outside one cell of map
  // quantization, while the full swept-footprint check below remains the
  // collision-safety authority for every commanded velocity.
  const double entry_lateral_tolerance = std::max(0.06, grid->getResolution() + 0.01);
  if (!registered && along >= align_entry - 0.25) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1500,
      "入口缺少有效的边界配准，距离侧壁预留边界 %.3f m", align_entry - along);
  }
  const auto speedForRoom = [&](double room) {
    room = std::max(0.0, room);
    return room > 0.0
             ? 2.0 * room /
                 (reaction_time +
                  std::sqrt(reaction_time * reaction_time + 2.0 * room / input.brake_deceleration))
             : 0.0;
  };
  const double side_error =
    // Before the portal, use the measured centerline error for corrective
    // steering throughout the range that can fail entry readiness. The old
    // 0.12 m dead band was wider than entry_lateral_tolerance (0.06 m), so a
    // 6–12 cm unregistered offset was only corrected as a quantized sliver
    // while the static wall endpoint made every forward sweep fail.
    (registered || along < align_entry)
      ? lateral_error
      : std::clamp(lateral_error, -grid->getResolution(), grid->getResolution());
  const double lateral_velocity = normal.dot(input.velocity);
  // Keep cross-track correction bounded even if localization briefly reports
  // a large lane error. Sweeps still validate direction and braking, while a
  // multi-metre error cannot become a multi-m/s lateral command that pulls the
  // chassis farther from the portal before registration recovers.
  const double lateral_cap = std::min(input.max_linear_speed, 0.25);
  const double lateral =
    std::clamp(-3.5 * side_error - 0.22 * lateral_velocity, -lateral_cap, lateral_cap);
  const double predicted_yaw_error = std::min(kPi / 2, std::abs(yaw_rate_) * reaction_time);
  const Eigen::Vector2d half_size =
    half_size_.array() + std::hypot(half_size_.x(), half_size_.y() + std::abs(lateral_offset_)) * std::sin(predicted_yaw_error);
  const double wall_end_pad = 1.5 * grid->getResolution();
  const double observed_inner_band =
    std::max(0.25, lane.half_width - std::sqrt(2.0) * grid->getResolution());
  const ObservedWall observed_wall{
    lidar_layer,
    wall_center + center_shift * normal,
    normal,
    observed_inner_band,
    lane.wall_begin - sample_s - wall_end_pad,
    lane.wall_end - sample_s + wall_end_pad,
    0,
    static_half_width_};
  Eigen::Vector2d obstacle = Eigen::Vector2d::Zero();
  const char * blocking_grid = "合成图";
  bool isolated_live_obstacle = false;
  unsigned int sweep_call_count = 0;
  const auto sweep = [&](
                       const Eigen::Vector2d & velocity, const Eigen::Vector2d & heading_vec,
                       const Eigen::Vector2d & size, bool permit_separation,
                       double decel_override = -1.0) {
    ++sweep_call_count;
    const auto sweep_begin = std::chrono::steady_clock::now();
    const auto evaluate_sweep = [&]() -> bool {
    const double decel = decel_override >= 0.0 ? decel_override : input.brake_deceleration;
    const Eigen::Vector2d perpendicular(-heading_vec.y(), heading_vec.x());
    // Rotate the eccentric footprint about base_link for each sampled heading.
    const Eigen::Vector2d center = base_position - lateral_offset_ * perpendicular;
    const Eigen::Vector2d prior_size =
      size + kAxialSafetyMargin * Eigen::Vector2d(
                                    std::abs(axis.dot(heading_vec)),
                                    std::abs(axis.dot(perpendicular)));
    isolated_live_obstacle = false;
    if (!map_bias) {
      if (!independent_layers) {
        blocking_grid = "合成图";
        return sweepClear(
          *grid, center, heading_vec, prior_size, velocity, reaction_time,
          decel, &obstacle, corner_cut_, true, permit_separation);
      }

      // Registration may take several point-cloud updates after the chassis
      // turns to face the tunnel. Until then the merged master grid makes the
      // surveyed side walls indistinguishable from a new obstacle. Keep the
      // two safety sources separate and mask only the calibrated wall band in
      // each source. This preserves braking on unregistered live obstacles and
      // on every static-map obstacle outside the tunnel walls.
      if (!sweepClear(
            *observed_grid, center, heading_vec, size, velocity, reaction_time,
            decel, &obstacle, corner_cut_, false, permit_separation, &observed_wall)) {
        blocking_grid = "实时图";
        unsigned int x, y;
        const bool held = observed_wall.layer &&
                          observed_grid->worldToMap(obstacle.x(), obstacle.y(), x, y) &&
                          !observed_wall.layer->observedBounds(x, y);
        isolated_live_obstacle = held || isolatedObservation(*observed_grid, obstacle);
        return false;
      }

      // The raw static_layer grid remains on the map lattice while the rolling
      // observation layer and the master costmap use planning_frame (odom in
      // truth simulation). Convert the checked pose and motion back to map
      // before querying the unregistered prior grid. Using `center` here
      // compared odom coordinates against map cells and could report a distant
      // map obstacle as a blocking cell at the robot's current odom position.
      const Eigen::Rotation2Dd to_map = to_planning.inverse();
      const Eigen::Vector2d map_center = to_map * (center - translation);
      const Eigen::Vector2d map_axis = to_map * heading_vec;
      const Eigen::Vector2d map_velocity = to_map * velocity;
      const double prior_end_pad = 0.5 * prior_grid->getResolution();
      const ObservedWall surveyed_wall{
        nullptr,
        lane.point(sample_s),
        lane.normal(),
        static_half_width_ > 0.0
          ? static_half_width_ - std::sqrt(2.0) * prior_grid->getResolution()
          : observed_wall.inner_band,
        lane.wall_begin - sample_s - prior_end_pad,
        lane.wall_end - sample_s + prior_end_pad,
        0,
        static_half_width_};
      const bool prior_clear = sweepClear(
        *prior_grid, map_center, map_axis, prior_size, map_velocity, reaction_time,
        decel, &obstacle, corner_cut_, true, permit_separation, &surveyed_wall);
      if (!prior_clear) {
        blocking_grid = "先验图";
        obstacle = to_planning * obstacle + translation;
      }
      return prior_clear;
    }
    if (!sweepClear(
          *observed_grid, center, heading_vec, size, velocity, reaction_time,
          decel, &obstacle, corner_cut_, false, permit_separation,
          &observed_wall)) {
      blocking_grid = "实时图";
      unsigned int x, y;
      const bool held = observed_wall.layer &&
                        observed_grid->worldToMap(obstacle.x(), obstacle.y(), x, y) &&
                        !observed_wall.layer->observedBounds(x, y);
      isolated_live_obstacle = held || isolatedObservation(*observed_grid, obstacle);
      return false;
    }
    // Once dual-wall registration and the entrance safety checks have admitted
    // traversal, the static map geometry is fixed. Keep checking the fresh lidar
    // layer above for live obstacles, while avoiding a repeated prior-map sweep.
    if (
      !registration_->single_wall &&
      (progress_.phase() == PassagePhase::traverse ||
       progress_.phase() == PassagePhase::reverse)) {
      return true;
    }
    const Eigen::Vector2d map_axis = to_planning.inverse() * heading_vec;
    const Eigen::Vector2d map_center = position - lateral_offset_ * Eigen::Vector2d(-map_axis.y(), map_axis.x());
    const Eigen::Vector2d map_velocity = to_planning.inverse() * velocity;
    const ObservedWall original_wall{
      nullptr,
      lane.point(sample_s),
      lane.normal(),
      observed_wall.inner_band,
      observed_wall.along_min,
      observed_wall.along_max,
      registration_->observed_side};
    if (
      registration_->single_wall && static_half_width_ <= 0.0 &&
      !sweepClear(
        *prior_grid, map_center, map_axis, prior_size, map_velocity, reaction_time,
        decel, &obstacle, corner_cut_, true, permit_separation, &original_wall)) {
      blocking_grid = "单侧配准的原位先验图";
      obstacle = to_planning * obstacle + translation;
      return false;
    }
    const double prior_end_pad = 0.5 * prior_grid->getResolution();
    const ObservedWall prior_wall{
      nullptr,
      lane.point(sample_s),
      lane.normal(),
      static_half_width_ - std::sqrt(2.0) * prior_grid->getResolution(),
      lane.wall_begin - sample_s - prior_end_pad,
      lane.wall_end - sample_s + prior_end_pad,
      0,
      static_half_width_};
    const Eigen::Vector2d shifted = map_center - *map_bias * lane.normal();
    const bool ok = sweepClear(
      *prior_grid, shifted, map_axis, prior_size, map_velocity, reaction_time,
      decel, &obstacle, corner_cut_, true, permit_separation, &prior_wall);
    if (!ok) {
      blocking_grid = "先验图";
      obstacle = to_planning * obstacle + translation + *map_bias * normal;
    }
    return ok;
    };
    const bool clear = evaluate_sweep();
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - sweep_begin).count();
    if (elapsed_ms >= 5.0) {
      RCLCPP_INFO_THROTTLE(
        node->get_logger(), *node->get_clock(), 1000,
        "过洞扫掠耗时 %.2f ms clear=%d phase=%u grid=%s speed=%.2f registered=%d",
        elapsed_ms, clear ? 1 : 0, static_cast<unsigned>(phaseToMsg(progress_.phase())),
        blocking_grid, velocity.norm(), map_bias.has_value() ? 1 : 0);
    }
    return clear;
  };
  const auto safe = [&](const Eigen::Vector2d & velocity, bool permit_separation = false) {
    return sweep(velocity, body_axis, half_size, permit_separation);
  };
  const auto scaleSafe = [&](
                            const Eigen::Vector2d & candidate,
                            bool candidate_known_unsafe = false) -> std::optional<Eigen::Vector2d> {
    if (!candidate_known_unsafe && safe(candidate, true)) {
      return candidate;
    }
    double low = 0.0, high = 1.0;
    // The safety boundary is map-cell quantized. Refining a safe velocity to
    // 1.5 cm/s adds several full costmap sweeps without improving collision
    // classification. A 5 cm/s bracket is below one controller acceleration
    // step at 50 Hz for this platform and materially caps fallback work.
    while ((high - low) * candidate.norm() > 0.05) {
      const double mid = 0.5 * (low + high);
      if (safe(mid * candidate, true)) {
        low = mid;
      } else {
        high = mid;
      }
    }
    if (low > 0.0) {
      return low * candidate;
    }
    return std::nullopt;
  };
  const auto chooseVelocity = [&](
                                double longitudinal, double transverse,
                                bool centering = false) -> std::optional<Eigen::Vector2d> {
    const Eigen::Vector2d axial = direction * longitudinal * axis;
    const Eigen::Vector2d tracking = axial + transverse * normal;
    if (safe(tracking, true)) {
      return tracking;
    }
    if (centering && std::abs(transverse) > 1e-6) {
      // 对齐归中阶段绝不能为了保留微小轴向爬行而直接丢弃横向归中；优先缩比例保留归中分量。
      if (const auto scaled_track = scaleSafe(tracking, true)) {
        return scaled_track;
      }
      if (const auto scaled_lat = scaleSafe(transverse * normal)) {
        return scaled_lat;
      }
      return std::nullopt;
    }
    if (std::abs(transverse) > 1e-6 && std::abs(longitudinal) > 1e-6 && safe(axial, true)) {
      return axial;
    }
    // When the combined vector grazes a wall, retain the independently
    // verified axial staging motion at a safe reduced speed. Dropping directly
    // to lateral-only correction can move the chassis farther off the lane
    // while it is trying to reach the rotation staging pose.
    if (std::abs(longitudinal) > 1e-6) {
      if (const auto scaled_axial = scaleSafe(axial, true)) {
        return scaled_axial;
      }
    }
    return scaleSafe(tracking, true);
  };
  const double dt_control = now - input.previous_control_stamp;
  const bool fresh_input = input.has_previous_velocity && input.previous_control_stamp >= 0.0 &&
                           dt_control > 0.0 && dt_control < kPoseTimeout;
  // Base passage acceleration on the measured chassis velocity projected onto
  // the lane. `previous_velocity` is the previous controller output and can be
  // deliberately reset to zero by a stop/lock transition even while odometry
  // shows the chassis already moving. Reusing that zero caps every subsequent
  // tick to one acceleration increment and leaves tunnel traversal crawling.
  const double axial_reference = direction * axis.dot(input.velocity);
  const double increment =
    input.effective_accel_limit * (fresh_input ? dt_control : input.prediction_dt);
  double traverse_speed = std::clamp(
    std::max(0.0, axial_reference) + increment, 0.0, input.effective_speed_limit);
  // 出洞移交 MINCO 前轻微收紧巡航上限，防止下坡重力将实测速度推高到 MINCO 2% 超速拒收线以上。
  if (exit - along <= std::hypot(half_size_.x(), half_size_.y() + std::abs(lateral_offset_)) + brake_distance) {
    traverse_speed = std::min(traverse_speed, 0.95 * input.effective_speed_limit);
  }
  double forward_probe_speed = traverse_speed;
  if (goal_room) {
    forward_probe_speed = std::min(forward_probe_speed, speedForRoom(*goal_room));
  }
  if (exit < wall_exit) {
    forward_probe_speed =
      std::min(forward_probe_speed, 1.4 * std::max(0.0, exit - along + 0.04));
  }
  const auto forward = chooseVelocity(forward_probe_speed, lateral);
  const bool forward_clear = forward.has_value();
  if (!forward_clear) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "过洞入口候选被拒 grid=%s obstacle=(%.3f,%.3f) along=%.3f lateral=%.3f "
      "probe=%.3f velocity=(%.3f,%.3f) registered=%d sweeps=%u",
      blocking_grid, obstacle.x(), obstacle.y(), along, lateral_error, forward_probe_speed,
      input.velocity.x(), input.velocity.y(), map_bias.has_value() ? 1 : 0, sweep_call_count);
  }
  const bool ready =
    registered && yaw_ready &&
    std::abs(lateral_error) <= entry_lateral_tolerance;
  RCLCPP_INFO_THROTTLE(
    node->get_logger(), *node->get_clock(), 1000,
    "过洞对齐诊断 lane=%d pos=(%.3f,%.3f) sl=(%.3f,%.3f) along=%.3f center=%.3f lateral=%.3f yaw_err=%.3f registered=%d yaw_ready=%d forward_clear=%d ready=%d",
    static_cast<int>(index), position.x(), position.y(), sl.x(), sl.y(), along, center_shift,
    lateral_error, yaw_error, registered, yaw_ready, forward_clear, ready);

  const auto current_phase = progress_.step(
    along, align_entry - 0.35, align_entry, exit, ready, forward_clear, now, isolated_live_obstacle,
    std::abs(lateral_error) +
      half_size.norm() * (std::abs(yaw_error) + reaction_time * std::abs(yaw_rate_)),
    independent_layers && !registered);
  if (
    current_phase == PassagePhase::traverse && input.request_external_plan &&
    exit - along <= std::hypot(half_size_.x(), half_size_.y() + std::abs(lateral_offset_)) + brake_distance) {
    input.request_external_plan();
  }
  if (current_phase == PassagePhase::clear) {
    const bool decision_retreat = progress_.isDecisionReverse();
    const bool parked_inside_wall =
      !decision_retreat && exit < wall_exit && lane.overlaps(position, rotation_clearance);
    if (!parked_inside_wall && !decision_retreat) {
      egress_ = PassageEgress{*preview_, input.path_version, now + 1.0};
    }
    release(stamp);
    if (parked_inside_wall) {
      StepOutput out;
      out.command = input.make_stop_command("出梁后在侧壁范围内停车", now);
      out.owner = "passage_parked";
      out.stop_reason = "出梁后在侧壁范围内停车";
      return out;
    }
    return std::nullopt;
  }
  if (current_phase == PassagePhase::blocked) {
    std_msgs::msg::UInt32 exclusion;
    exclusion.data = static_cast<std::uint32_t>(index);
    exclusion_pub_->publish(exclusion);
    retry_at_[index] = now + 12.0;
    release(stamp);
    publishState(
      stamp, PassageStateMsg::PHASE_BLOCKED, static_cast<int>(index), direction, heading_, 0.0,
      false, under_beam, under_beam && lower_gimbal_enabled_, false,
      static_cast<std::uint32_t>(index));
    if (input.invalidate_trajectory) {
      input.invalidate_trajectory("通道已临时绕开", now);
    }
    StepOutput out;
    out.command = input.make_stop_command("通道堵塞，等待新路径", now);
    out.owner = "passage_blocked";
    out.stop_reason = "通道堵塞，等待新路径";
    return out;
  }

  // The same footprint rotation sweep is queried both for the heading request
  // and, on a blocked align command, for the recenter fallback below.
  // It depends only on this control cycle's pose/map snapshot, so evaluate it
  // at most once per cycle. Repeating dozens of angle samples here can push a
  // 50 Hz controller cycle over its 20 ms deadline exactly when the robot is
  // already waiting at a narrow entrance.
  std::optional<bool> rotation_clear_cache;
  int rotation_blocked_sample = -1;
  int rotation_sample_count = 0;
  const auto rotation_clear = [&]() {
    if (rotation_clear_cache) {
      return *rotation_clear_cache;
    }
    const int samples = std::max(1, static_cast<int>(std::ceil(std::abs(yaw_error) / 0.04)));
    rotation_sample_count = samples;
    const Eigen::Vector2d padded = half_size_.array() + 0.014;
    const auto prior_only_clear = [&](const Eigen::Vector2d &heading_vec) {
      if (!prior_grid) {
        return false;
      }
      const Eigen::Vector2d perpendicular(-heading_vec.y(), heading_vec.x());
      const Eigen::Vector2d center = base_position - lateral_offset_ * perpendicular;
      const Eigen::Vector2d prior_size =
        padded + kAxialSafetyMargin * Eigen::Vector2d(
          std::abs(axis.dot(heading_vec)), std::abs(axis.dot(perpendicular)));
      const Eigen::Rotation2Dd to_map = to_planning.inverse();
      const Eigen::Vector2d map_center = to_map * (center - translation);
      const Eigen::Vector2d map_axis = to_map * heading_vec;
      const double prior_end_pad = 0.5 * prior_grid->getResolution();
      const ObservedWall surveyed_wall{
        nullptr,
        lane.point(sample_s),
        lane.normal(),
        static_half_width_ > 0.0
          ? static_half_width_ - std::sqrt(2.0) * prior_grid->getResolution()
          : observed_wall.inner_band,
        lane.wall_begin - sample_s - prior_end_pad,
        lane.wall_end - sample_s + prior_end_pad,
        0,
        static_half_width_};
      Eigen::Vector2d prior_obstacle = Eigen::Vector2d::Zero();
      return sweepClear(
        *prior_grid, map_center, map_axis, prior_size, Eigen::Vector2d::Zero(),
        reaction_time, input.brake_deceleration, &prior_obstacle, corner_cut_, true, false,
        &surveyed_wall);
    };
    const auto live_hit_is_tunnel_wall = [&]() {
      if (!independent_layers || !std::isfinite(obstacle.x()) || !std::isfinite(obstacle.y())) {
        return false;
      }
      const Eigen::Vector2d map_obstacle = to_planning.inverse() * (obstacle - translation);
      const Eigen::Vector2d obstacle_sl = lane.project(map_obstacle);
      const double wall_half = static_half_width_ > 0.0 ? static_half_width_ : lane.half_width;
      return std::abs(std::abs(obstacle_sl.y()) - wall_half) <= 0.25 &&
             obstacle_sl.x() >= -1.50 && obstacle_sl.x() <= lane.wall_end + 0.50;
    };
    for (int i = 0; i <= samples; ++i) {
      const Eigen::Vector2d heading_vec = Eigen::Rotation2Dd(-yaw_error * i / samples) * body_axis;
      if (!sweep(Eigen::Vector2d::Zero(), heading_vec, padded, false)) {
        // Before boundary registration, lidar sees the tunnel's fixed side wall
        // as a live obstacle. Recheck that sample against the calibrated prior
        // map and only reject it when the live hit is independent or the prior
        // geometry is also occupied. This preserves the safety sweep while
        // allowing the required turn-before-registration sequence.
        const bool realtime_wall_only =
          independent_layers && std::string(blocking_grid) == "实时图" &&
          (!isolated_live_obstacle || live_hit_is_tunnel_wall());
        if (!realtime_wall_only || !prior_only_clear(heading_vec)) {
          rotation_blocked_sample = i;
          rotation_clear_cache = false;
          return *rotation_clear_cache;
        }
      }
    }
    rotation_clear_cache = true;
    return *rotation_clear_cache;
  };
  // Do not start the protocol yaw while translational or residual angular
  // motion is still present. The heading loop and a leftover chassis velocity
  // otherwise couple through the command frame and can throw the vehicle out
  // of the entrance during the turn.
  const bool turn_motion_clear =
    passageTurnMayBegin(input.velocity.norm(), std::abs(yaw_rate_));
  bool rotation_is_clear = yaw_ready || rotation_authorized_;
  if (!rotation_is_clear && turn_motion_clear && rotation_clear()) {
    rotation_authorized_ = true;
    rotation_is_clear = true;
    RCLCPP_INFO(node->get_logger(), "过洞旋转安全验证通过，锁存 yaw 执行授权");
  }
  // A stopped chassis can still collide while rotating. Only the complete
  // swept-footprint check authorizes the protocol yaw request. If the current
  // staging pose is too close to the portal, hold the current yaw and let the
  // normal candidate selector retreat or recenter before trying again.
  if (current_phase == PassagePhase::align && !yaw_ready) {
    publishHeading(
      stamp, rotation_is_clear ? aligned_heading : yaw, rotation_is_clear,
      rotation_is_clear && lower_gimbal_req);
    if (rotation_is_clear) {
      publishState(
        stamp, phaseToMsg(current_phase), static_cast<int>(index), direction, aligned_heading,
        std::max(0.0, align_entry - along), true, under_beam, lower_gimbal_req, chassis_ready);
      StepOutput out;
      out.command = input.make_stop_command("等待安全航向对齐", now);
      out.owner = "passage_align";
      out.stop_reason = "等待安全航向对齐";
      return out;
    }
  }

  const bool can_turn = rotation_is_clear;
  publishHeading(
    stamp, can_turn ? aligned_heading : yaw, can_turn, can_turn && lower_gimbal_req);

  publishState(
    stamp, phaseToMsg(current_phase), static_cast<int>(index), direction, aligned_heading,
    std::max(0.0, align_entry - along), true, under_beam, lower_gimbal_req, chassis_ready);

  double expected_longitudinal;
  if (current_phase == PassagePhase::align && !registered && yaw_ready) {
    // After yaw is aligned, keep the chassis parked while the lidar gets a
    // valid live/prior wall match. Move only to the registration window, then
    // hold before the portal. This keeps the radar close enough to see both
    // boundaries without allowing an unregistered entry.
    const double registration_room = std::max(0.0, align_entry - along - 0.18);
    expected_longitudinal = yaw_ready
      ? std::min(0.25, speedForRoom(registration_room))
      : 0.0;
  } else if (current_phase == PassagePhase::reverse) {
    const double retreat = std::min(
      {input.effective_speed_limit, std::max(0.0, -axial_reference) + increment,
       speedForRoom(along - align_entry + 0.18)});
    expected_longitudinal = yaw_ready ? -retreat : 0.0;
  } else if (current_phase == PassagePhase::traverse || ready) {
    // Once alignment is complete, ask for a useful tunnel cruise speed instead
    // of repeatedly restarting the ramp from low measured velocity. The
    // velocity smoother still enforces the configured acceleration limit, and
    // chooseVelocity() below subjects the complete braking sweep to the map.
    const double cruise_target = std::min(kPassageCruiseFloor, input.effective_speed_limit);
    expected_longitudinal = chassis_ready ? std::max(traverse_speed, cruise_target) : 0.0;
  } else if (!yaw_ready) {
    // Turn only outside the full-rotation envelope. If the lock happened too
    // close to a portal, move along the lane axis to a clear staging pose.
    // The safe move can be forward or backward because the blocked sweep may
    // be caused by an obstacle behind the chassis rather than the portal wall.
    const double wall_start_along =
      direction * (direction > 0 ? lane.wall_begin : lane.wall_end);
    const double safe_stage = wall_start_along - rotation_clearance - kRotationStageExtraMargin;
    const double staging_error = along - safe_stage;
    // Do not leave a 4 cm dead band here. Inside that band speedForRoom() can
    // become zero while the chassis is still physically before the staging
    // pose, so no command is ever large enough to break static friction.
    const int staging_direction =
      srm27_passage::passageStagingDirection(along, safe_stage, 0.05);
    // The staging controller used a zero-width dead band. Tiny pose updates
    // around safe_stage then alternated forward and reverse kicks, keeping the
    // measured chassis speed above the stop-before-yaw threshold forever.
    // Once the robot is in the staging band and close to lane center, command
    // a real stop so the swept-yaw check can authorize the heading request.
    if (staging_direction == 0 && std::abs(lateral_error) <= 0.06) {
      StepOutput out;
      out.command = input.make_stop_command("暂存点已到，等待车体停稳", now);
      out.owner = "passage_align";
      out.stop_reason = "暂存点已到，等待车体停稳";
      return out;
    }
    if (!rotation_is_clear && staging_direction < 0) {
      const double retreat_speed = std::min(
        0.35, std::max(0.22, speedForRoom(std::max(0.0, staging_error))));
      expected_longitudinal = -retreat_speed;
    } else {
      const double advance_room = std::max(0.0, safe_stage - along);
      if (!rotation_is_clear) {
        // A few centimetres before the staging pose, speedForRoom() can fall
        // below the Gazebo/chassis static-friction breakaway threshold. The
        // swept safety check still validates the complete braking envelope, so
        // use a bounded kick speed and let the room clamp stop it at staging.
        const double staging_speed = std::min(
          0.15, std::max(0.12, speedForRoom(advance_room)));
        expected_longitudinal = staging_direction * staging_speed;
      } else {
        expected_longitudinal = 0.0;
      }
    }
  } else {
    const double room = std::max(0.0, align_entry - along - 0.06);
    expected_longitudinal = std::min(traverse_speed, speedForRoom(room));
    if (std::abs(lateral_error) >= 0.045) {
      const double converging_rate =
        std::max(std::abs(lateral), -std::copysign(1.0, lateral_error) * lateral_velocity);
      expected_longitudinal = std::min(
        expected_longitudinal, room * std::max(converging_rate, 0.0) / std::abs(lateral_error));
    }
  }
  if (goal_room && expected_longitudinal > 0.0) {
    expected_longitudinal = std::min(expected_longitudinal, speedForRoom(*goal_room));
  }
  if (exit < wall_exit && expected_longitudinal > 0.0) {
    expected_longitudinal =
      std::min(expected_longitudinal, 1.4 * std::max(0.0, exit - along + 0.04));
  }
  // If the current pose cannot safely complete the rotation, keep the
  // independently swept lateral correction available so the chassis can move
  // into a better-centered staging pose. Forward motion stays stopped until
  // yaw is aligned. Once rotation is clear, hold lateral motion while turning
  // to avoid walking the footprint back into the wall.
  const double alignment_lateral =
    !registered && yaw_ready ? std::clamp(lateral, -0.12, 0.12) : lateral;
  const double rotation_wall_start_along =
    direction * (direction > 0 ? lane.wall_begin : lane.wall_end);
  const double rotation_safe_stage =
    rotation_wall_start_along - rotation_clearance - kRotationStageExtraMargin;
  const bool safe_axial_staging_step = expected_longitudinal > 1e-6 &&
    safe(direction * expected_longitudinal * axis, true);
  double rotation_away = 0.0;
  if (!yaw_ready && !rotation_is_clear && !safe_axial_staging_step &&
      isolated_live_obstacle &&
      along <= rotation_safe_stage + 0.30 &&
      std::abs(lateral_error) < 0.15 && obstacle.squaredNorm() > 1e-8) {
    const double blocked_side = normal.dot(obstacle - footprint_center);
    if (std::abs(blocked_side) > 0.12) {
      rotation_away = -std::copysign(std::min(0.08, input.max_linear_speed), blocked_side);
    }
  }
  const double selected_lateral =
    yaw_ready || !rotation_is_clear ? alignment_lateral + rotation_away : 0.0;
  auto selection =
    expected_longitudinal == forward_probe_speed && current_phase != PassagePhase::align
      ? forward
      : chooseVelocity(
          expected_longitudinal, selected_lateral,
          // Before yaw is authorized, reaching the swept-clear staging pose
          // takes priority over lateral centering. In chooseVelocity()'s
          // centering mode an unsafe combined vector otherwise falls back to
          // pure lateral motion before checking the independently safe axial
          // staging vector. That leaves the robot parked outside the rotation
          // envelope indefinitely. Once yaw is ready, keep the centering-first
          // behavior needed to satisfy the entrance lateral tolerance.
          current_phase == PassagePhase::align && !ready && yaw_ready);
  if (rotation_away != 0.0) {
    // Use a pure lateral escape and wait for the chassis to settle before
    // authorizing the protocol yaw.
    if (const auto lateral_selection = chooseVelocity(0.0, rotation_away, false)) {
      selection = lateral_selection;
    }
  }
  // A lateral-centering candidate can be blocked even when a small pure axial
  // staging step is safe. Test that independent swept motion before declaring
  // the turn posture blocked.
  if (!selection && current_phase == PassagePhase::align && !rotation_is_clear &&
      std::abs(expected_longitudinal) > 1e-6) {
    selection = chooseVelocity(expected_longitudinal, 0.0, false);
  }
  Eigen::Vector2d desired = selection.value_or(Eigen::Vector2d::Zero());
  if (current_phase == PassagePhase::align && !rotation_is_clear) {
    const double wall_start_along =
      direction * (direction > 0 ? lane.wall_begin : lane.wall_end);
    const double safe_stage = wall_start_along - rotation_clearance - kRotationStageExtraMargin;
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "过洞旋转安全门控 along=%.3f safe_stage=%.3f expected=%.3f lateral=%.3f "
      "selected=%d desired=(%.3f,%.3f) velocity=(%.3f,%.3f) yaw_err=%.3f "
      "grid=%s obstacle=(%.3f,%.3f) rotation_block=%d/%d",
      along, safe_stage, expected_longitudinal, selected_lateral, selection ? 1 : 0,
      desired.x(), desired.y(), input.velocity.x(), input.velocity.y(), yaw_error,
      blocking_grid, obstacle.x(), obstacle.y(), rotation_blocked_sample, rotation_sample_count);
    if (now - last_rotation_probe_stamp_ >= 1.0) {
      last_rotation_probe_stamp_ = now;
      const std::array<std::pair<const char *, Eigen::Vector2d>, 5> probes{{
        {"stage", direction * expected_longitudinal * axis},
        {"retreat", -0.15 * direction * axis},
        {"center", -std::copysign(0.15, lateral_error) * normal},
        {"away", std::copysign(0.15, lateral_error) * normal},
        {"stage_center", direction * expected_longitudinal * axis +
          -std::copysign(0.15, lateral_error) * normal}}};
      for (const auto & [label, candidate] : probes) {
        const bool clear = safe(candidate, true);
        RCLCPP_INFO(
          node->get_logger(),
          "过洞暂存候选 %s clear=%d velocity=(%.3f,%.3f) center=(%.3f,%.3f) "
          "blocker=(%.3f,%.3f) grid=%s",
          label, clear ? 1 : 0, candidate.x(), candidate.y(), base_position.x(), base_position.y(),
          obstacle.x(), obstacle.y(), blocking_grid);
      }
    }
  }
  // During the initial yaw-alignment hold, the command is already forced to
  // zero. Avoid re-sweeping the previous high-speed Nav2 velocity against the
  // narrow entrance costmap, which adds no control value and can enter the
  // expensive recovery branch before the chassis has settled.
  const bool velocity_unsafe =
    current_phase != PassagePhase::align || yaw_ready
      ? (input.velocity.norm() >= 0.04 && !safe(input.velocity, true))
      : false;
  // A missing safe candidate already means zero command. Do not enter the
  // recovery sweep branch without a candidate vector, since that branch is
  // only meaningful for braking an existing command.
  if (velocity_unsafe) {
    const double blocked_side = normal.dot(obstacle - footprint_center);
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "通道扫掠诊断 phase=%u along=%.3f lateral=%.3f vel=(%.3f, %.3f) "
      "expected=%.3f selection=%d forward_clear=%d grid=%s obstacle=(%.3f, %.3f) "
      "blocked_side=%.3f isolated_live=%d registered=%d map_bias=%d sweeps=%u",
      static_cast<unsigned>(phaseToMsg(current_phase)), along, lateral_error, input.velocity.x(),
      input.velocity.y(), expected_longitudinal, selection ? 1 : 0, forward_clear ? 1 : 0,
      blocking_grid, obstacle.x(), obstacle.y(), blocked_side, isolated_live_obstacle ? 1 : 0,
      registered ? 1 : 0, map_bias ? 1 : 0, sweep_call_count);
    // The static passage wall is intentionally represented in the lethal grid so
    // that the global planner cannot cut through it.  During traversal the
    // footprint sweep therefore sees the wall edge again while the robot is
    // already centred in the lane.  Treat that edge as a grazing wall and keep
    // the axial command flowing.  A separately observed object remains a hard
    // stop, which preserves dynamic-obstacle braking inside a tunnel.
    const bool side_wall_grazing =
      velocity_unsafe && selection && current_phase == PassagePhase::traverse &&
      !isolated_live_obstacle && std::abs(blocked_side) >= 0.75 * half_size.y() &&
      std::abs(lateral_error) <= 0.08;
    // 入口对齐期平滑重导向：
    // 1) 入口外斜切时，若执行反应窗口内无碰，且新安全速度已验证完整无碰并正在减速/对中，直接平滑转向；
    // 2) 引流口偏心朝中线切入时，实测惯性直线扫掠可能跨过中心线扫到远侧对墙，只要反应窗口内无碰且新安全速度无碰，
    //    同样直接采用安全候选速度拉回中线，避免无意义的洞口急刹停死。
    const bool reaction_window_clear =
      velocity_unsafe && selection &&
      sweep(input.velocity, body_axis, half_size, true, 0.0);
    const bool opposite_wall_overshoot =
      std::abs(lateral_error) > 0.08 &&
      blocked_side * lateral_error < 0.0 &&
      std::abs(blocked_side) >= half_size.y() + 0.15;
    const bool align_smooth_redirect =
      velocity_unsafe && selection && current_phase == PassagePhase::align &&
      along < portal_entry - 0.10 &&
      (std::abs(lateral_error) <= 0.045 || lateral_error * normal.dot(*selection) <= 1e-3) &&
      (safe(0.5 * (input.velocity + *selection), true) ||
       (reaction_window_clear && (along < align_entry - 0.05 || opposite_wall_overshoot)));
    if (side_wall_grazing || align_smooth_redirect) {
      desired = *selection;
    } else {
      std::optional<Eigen::Vector2d> align_centering;
      if (
        velocity_unsafe && current_phase == PassagePhase::align && along < wall_entry - 0.05 &&
        std::abs(lateral_error) > 0.045) {
        const auto pure_center = chooseVelocity(0.0, lateral, true);
        if (pure_center && safe(0.5 * (input.velocity + *pure_center), true)) {
          align_centering = pure_center;
        }
      }
      if (align_centering) {
        desired = *align_centering;
      } else {
        RCLCPP_INFO_THROTTLE(
          node->get_logger(), *node->get_clock(), 1000,
          "通道制动扫掠体触及%s，车体 (%.3f, %.3f)，占用格 (%.3f, %.3f)，横偏 %.3f m",
          blocking_grid, base_position.x(), base_position.y(), obstacle.x(), obstacle.y(),
          lateral_error);
        const double max_recenter = along < wall_entry - 0.15 ? 0.25 : 0.06;
        double recenter_speed = std::clamp(lateral, -max_recenter, max_recenter);
        if (std::abs(blocked_side) >= 0.75 * half_size.y()) {
          const double away = -std::copysign(max_recenter, blocked_side);
          const double max_recenter_offset =
            (!yaw_ready && !rotation_clear()) ? std::max(0.08, lane.half_width - 0.05) : 0.08;
          if (std::abs(lateral_error + away * 0.5) <= max_recenter_offset) {
            recenter_speed = away;
          }
        }
        const Eigen::Vector2d recenter = recenter_speed * normal;
        const bool stationary = input.velocity.norm() < 0.04;
        desired = stationary && safe(recenter, true) ? recenter : Eigen::Vector2d::Zero();
      }
    }
  }
  const double desired_speed = desired.norm();
  if (desired_speed > input.max_linear_speed) {
    desired *= input.max_linear_speed / desired_speed;
  }
  RCLCPP_INFO_THROTTLE(
    node->get_logger(), *node->get_clock(), 1000,
    "过洞速度诊断 phase=%u along=%.3f measured=(%.3f,%.3f) axial_ref=%.3f "
    "dt=%.4f accel_limit=%.2f speed_limit=%.2f traverse=%.3f expected=%.3f "
    "selected=(%.3f,%.3f) sweeps=%u clear=%d grid=%s",
    static_cast<unsigned>(phaseToMsg(current_phase)), along, input.velocity.x(), input.velocity.y(),
    axial_reference, fresh_input ? dt_control : input.prediction_dt,
    input.effective_accel_limit, input.effective_speed_limit, traverse_speed,
    expected_longitudinal, desired.x(), desired.y(), sweep_call_count,
    selection.has_value() ? 1 : 0, blocking_grid);
  const Eigen::Vector2d output = input.to_command_frame(desired, input.state_yaw);
  StepOutput result;
  result.command.header.stamp = stamp;
  result.command.header.frame_id = input.command_frame;
  result.command.twist.linear.x = output.x();
  result.command.twist.linear.y = output.y();
  result.planning_velocity = desired;
  result.has_planning_velocity = true;
  result.owner = current_phase == PassagePhase::align
                   ? "passage_align"
                   : (current_phase == PassagePhase::traverse ? "passage_traverse"
                                                              : "passage_reverse");
  result.stop_reason = desired.squaredNorm() > 1e-8 ? "none" : "通道制动";
  return result;
}

}  // namespace srm27_passage
