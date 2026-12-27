// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include "srm27_passage/passage_executor.hpp"

#include <Eigen/Geometry>
#include <algorithm>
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
  const Eigen::Vector2d normal(-axis.y(), axis.x());
  const Eigen::Vector2d extent = axis.cwiseAbs() * half_size.x() +
    normal.cwiseAbs() * half_size.y() + half_displacement.cwiseAbs() +
    Eigen::Vector2d::Constant(resolution * 0.5);
  int x0, x1, y0, y1;
  grid.worldToMapNoBounds(position.x() - extent.x(), position.y() - extent.y(), x0, y0);
  grid.worldToMapNoBounds(position.x() + extent.x(), position.y() + extent.y(), x1, y1);
  const int nx = grid.getSizeInCellsX(), ny = grid.getSizeInCellsY();
  const auto * costs = grid.getCharMap();
  const double ox = grid.getOriginX(), oy = grid.getOriginY();
  for (int j = y0; j <= y1; ++j) {
    for (int i = x0; i <= x1; ++i) {
      const bool outside = i < 0 || j < 0 || i >= nx || j >= ny;
      if (!outside) {
        const auto cost = costs[j * nx + i];
        if (
          cost < nav2_costmap_2d::LETHAL_OBSTACLE ||
          (!block_unknown && cost == nav2_costmap_2d::NO_INFORMATION)) {
          continue;
        }
      }
      const Eigen::Vector2d cell(
        ox + (i + 0.5) * resolution, oy + (j + 0.5) * resolution);
      if (intersectsCell(
            cell - position, axis, half_size, resolution * 0.5, half_displacement, corner_cut)) {
        if (wall && !outside && costs[j * nx + i] == nav2_costmap_2d::LETHAL_OBSTACLE) {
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
  const auto approach = plugin_name + ".passage.approach_radius";
  nav2_util::declare_parameter_if_not_declared(node, approach, rclcpp::ParameterValue(0.0));
  approach_radius_ = node->get_parameter(approach).as_double();
  if (!std::isfinite(approach_radius_) || approach_radius_ < 0.0) {
    throw std::invalid_argument("通道姿态接管半径必须为有限非负数");
  }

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
  const auto radius = plugin_name + ".passage.turn_radius";
  nav2_util::declare_parameter_if_not_declared(node, radius, rclcpp::ParameterValue(0.0));
  passage_turn_radius_ = node->get_parameter(radius).as_double();
  const double min_radius = std::max(half_size_.x(), half_size_.y() + std::abs(lateral_offset_));
  if (
    !std::isfinite(passage_turn_radius_) || passage_turn_radius_ < 0.0 ||
    (passage_turn_radius_ > 0.0 && passage_turn_radius_ < min_radius)) {
    throw std::invalid_argument("通道网格旋转半径必须覆盖车体轴向和侧向尺寸");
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
  rotation_authorized_ = false;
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
  const rclcpp::Time & stamp, double yaw, bool enabled, bool lower_gimbal, bool align_yaw)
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
  request.align_yaw = enabled && align_yaw;
  heading_pub_->publish(request);
  heading_active_ = enabled;
  rotation_authorized_ = request.align_yaw;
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

void PassageExecutor::release(const rclcpp::Time & stamp, std::optional<double> hold_yaw)
{
  // 梁下保护可以在预览和锁存都已释放后单独接管航向。
  if (!preview_ && !locked_ && !heading_active_ && !occupied_ && !hold_yaw) {
    return;
  }
  const bool protect = hold_yaw.has_value();
  publishHeading(stamp, hold_yaw.value_or(heading_), protect, lower_gimbal_enabled_, false);
  preview_.reset();
  locked_ = false;
  rotation_authorized_ = false;
  registration_.reset();
  occupied_ = protect;
  pose_stamp_ = -1.0;
  yaw_rate_ = 0.0;
  publishCommit(stamp, false);
  publishState(
    stamp, PassageStateMsg::PHASE_IDLE, -1, 0, hold_yaw.value_or(heading_), 0.0,
    false, protect, protect && lower_gimbal_enabled_, false, 0);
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

  const double body_radius = std::hypot(half_size_.x(), half_size_.y() + std::abs(lateral_offset_));
  const double rotation_clearance = body_radius + kAxialSafetyMargin;
  const bool under_any_beam = isUnderAnyBeam(position, rotation_clearance);
  const auto protected_yaw = under_any_beam ? std::optional<double>(yaw) : std::nullopt;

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

    // 远处预告不可发送航向请求或 PHASE_PREVIEW，二者都会中断正常自转。
    // 仅在未锁存且未占用梁区时撤销，防止穿行中途抬头。
    if (candidate && !under_any_beam && !nearPassageEntry(
        lanes_[candidate->lane], candidate->direction, position, approach_radius_)) {
      candidate.reset();
    }

    // 决策在洞外显式取消准备时立刻撤回预告并交还普通导航。
    if (!candidate || (decision_action == PassageCommandMsg::ACTION_ABORT_OUTSIDE && !under_any_beam)) {
      if (preview_ || !under_any_beam) {
        release(stamp, protected_yaw);
      } else {
        // 即使当前没有穿洞路径，只要车身仍在梁/侧壁包络内仍需保持机械安全锁。
        publishHeading(stamp, yaw, true, lower_gimbal_enabled_, false);
      }
      if (now - last_state_pub_stamp_ >= 0.08 || under_any_beam) {
        publishState(
          stamp, PassageStateMsg::PHASE_IDLE, -1, 0, yaw, 0.0, false, under_any_beam,
          under_any_beam && lower_gimbal_enabled_, false);
      }
      return std::nullopt;
    }
    if (now < retry_at_[candidate->lane]) {
      release(stamp, protected_yaw);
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
      rotation_authorized_ = false;
      heading_ = passageHeading(lane_heading, candidate->direction, forward_yaw_);
      registration_.reset();
      last_wall_scan_stamp_ = -1.0;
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
    std::clamp(preview_->entry_along - end_pad, wall_entry, std::max(wall_entry, portal_entry));
  const double latch_entry =
    std::clamp(preview_->entry_along, wall_entry, std::max(wall_entry, portal_entry));
  // 交还控制与解除梁下保护使用同一个车身包络，避免出口先释放、下一周期又压头。
  const double wall_end = direction * (direction > 0 ? lane.wall_end : lane.wall_begin);
  const double wall_exit = wall_end + rotation_clearance;
  const double portal_clear =
    direction * (direction > 0 ? lane.portal_end : lane.portal_begin) + end_pad;
  double exit = wall_exit;
  std::optional<double> goal_room;
  std::optional<double> exit_lateral;
  if (input.raw_path && input.raw_path->header.frame_id == "map" && !input.raw_path->poses.empty()) {
    const Eigen::Vector2d goal = lane.project(pathPoint(input.raw_path->poses.back()));
    const double target_s = direction * goal.x();
    goal_room = (goal - sl).norm();
    if (std::abs(goal.y()) <= lane.half_width && target_s >= portal_clear) {
      // 门洞后但侧壁内的目标允许停稳，驻车期间继续保留底盘航向。
      exit = std::min(wall_exit, std::max(portal_clear, target_s - 0.06));
      if (target_s >= wall_exit && target_s - wall_exit < lane.length) {
        exit_lateral = goal.y();
      }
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
  const auto permission = passageHeadingPermission(
    lower_gimbal_enabled_, lower_gimbal_req, rotation_authorized_, heading_id_,
    feedback.get(), feedback_age);
  const bool yaw_ready = passageHeadingReady(rotation_authorized_, permission.ready, yaw, heading_);

  // 预告期平移仍走 MINCO/MPC。先停旋压头，确认后才发送通道航向。
  const double speed = input.velocity.norm();
  const double brake_distance =
    speed * input.reaction_time + speed * speed / (2.0 * input.brake_deceleration);
  const double turn_radius = passage_turn_radius_ > 0.0 ? passage_turn_radius_ : body_radius;
  const Eigen::Rotation2Dd to_planning(tf2::getYaw(planning.transform.rotation));
  const Eigen::Vector2d braking_offset = to_planning.inverse() * input.velocity *
    (input.reaction_time + speed / (2.0 * input.brake_deceleration));
  const bool brake_before_turn = approach_radius_ > 0.0 && !yaw_ready &&
    brakingIntoPassage(
      latch_entry - along, sl.y(), direction * lane.axis.dot(braking_offset),
      lane.normal().dot(braking_offset), lane.half_width, turn_radius + kAxialSafetyMargin);
  if (
    !locked_ && !brake_before_turn &&
    !shouldLatchPassage(
      along, sl.y(), latch_entry, lane.half_width,
      std::max({1.10, brake_distance + 0.40, approach_radius_}))) {
    publishHeading(
      stamp, permission.may_align ? heading_ : yaw, true, lower_gimbal_req, permission.may_align);
    publishState(
      stamp, PassageStateMsg::PHASE_PREVIEW, static_cast<int>(index), direction, heading_,
      std::max(0.0, align_entry - along), false, under_beam, lower_gimbal_req, yaw_ready);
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
  const std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());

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
    // 位姿和点云并行采集。input.reaction_time 已含状态年龄，只追加更早的观测差值。
    reaction_time += std::max(0.0, observation_age - std::max(0.0, age)) + costmap_period_;
  }
  const double registration_range = 0.5 * lane.half_width;
  // 简化洞内穿行策略：进洞前（align 期）完成双侧配准并锁定中线；进入洞内（traverse/reverse）且已获得
  // 双侧截面配准后不再反复重扫侧壁，直接沿锁定中线与下位机锁向稳步前推；若此前仅有临时单侧配准，则继续
  // 扫描直到升级为双侧配准。
  const bool need_wall_scan =
    (progress_.phase() == PassagePhase::align || !registration_ || registration_->single_wall) &&
    along < wall_end && std::abs(sample_s - sl.x()) <= 2.2;
  if (independent_layers) {
    prior_lock = std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>(*prior_grid->getMutex());
    observation_lock =
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>(*observed_grid->getMutex());
    if (need_wall_scan &&
      (last_wall_scan_stamp_ < 0.0 || now - last_wall_scan_stamp_ >= costmap_period_)) {
      last_wall_scan_stamp_ = now;
      std::optional<WallMatch> match;
      for (int section = 0; section < 12; ++section) {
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
        center_shift = registered_shift;
        map_bias = bias;
      }
    }
  } else if (need_wall_scan) {
    const auto walls = detectSideWalls(
      *grid, wall_center, axis, lane.half_width, half_size_.y(), grid->getResolution(),
      nav2_costmap_2d::LETHAL_OBSTACLE, section_offset);
    center_shift = walls.pair ? walls.pair->shift : 0.0;
  }

  // Track the footprint centre. The heading stays fixed during a reverse exit.
  const Eigen::Vector2d body_left(-body_axis.y(), body_axis.x());
  const Eigen::Vector2d footprint_center = base_position - lateral_offset_ * body_left;
  const double lateral_error = sl.y() - center_shift - lateral_offset_ * normal.dot(body_left);
  const double wall_heading = registration_ ? registration_->heading_offset : 0.0;
  const double yaw_error = std::remainder(yaw - heading_ - wall_heading, 2.0 * kPi);
  // 有实测净宽的通道可在点云鲜活、航向已对齐时按测绘中线靠近入口。
  // 无配准时不做任何栅格修正，仍用包含实时障碍的合成图检查整个制动足迹。
  const bool surveyed_center = !registration_ && yaw_ready && lidar_layer &&
    static_half_width_ >= half_size_.y() + grid->getResolution();
  const bool registered = !independent_layers || map_bias.has_value() || surveyed_center;
  if (!registered && along >= align_entry - 0.25) {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1500,
      "入口缺少有效的边界配准，距离侧壁预留边界 %.3f m", align_entry - along);
  }
  const auto speedForRoom = [&](double room, double lead = 0.0) {
    const double latency = input.reaction_time + lead;
    room = std::max(0.0, room);
    return room > 0.0
             ? 2.0 * room /
                 (latency +
                  std::sqrt(latency * latency + 2.0 * room / input.brake_deceleration))
             : 0.0;
  };
  // 转向与归中同时进行，按转完后的车体偏心量预瞄，扫掠仍覆盖实时姿态。
  const double approach_error = sl.y() - center_shift - direction * lateral_offset_;
  // 单侧配准把中心推向未观测侧时，对准实时与原位先验共同可通行的中线。
  // 只调整引导目标，以下两张图的几何和碰撞检查保持独立。
  const double opposite_bias = approach_radius_ > 0.0 && map_bias && registration_ &&
    registration_->single_wall && *map_bias * registration_->observed_side < 0.0 ? *map_bias : 0.0;
  const double steering_error = (yaw_ready ? lateral_error : approach_error) + 0.5 * opposite_bias;
  const double side_error =
    (registered || (along < align_entry && std::abs(steering_error) > 0.12))
      ? steering_error
      : std::clamp(steering_error, -grid->getResolution(), grid->getResolution());
  const double lateral_velocity = normal.dot(input.velocity);
  // 限制归中横向速度的制动距离不越过中线太多，避免斜入大横偏时全速侧移的制动扫掠体扫到对侧远墙。
  const bool turning = !yaw_ready && std::abs(yaw_error) > 0.06;
  // 小横偏时让转向与归中同时收敛，避免横移先冲到外墙、转向尚未完成。
  const double turn_gain = std::clamp(0.7 + 2.5 * std::abs(side_error), 0.85, 1.60);
  const double lateral_cap = std::min(input.max_linear_speed,
    turning ? std::clamp(turn_gain * std::abs(side_error) - 0.12 * std::abs(lateral_velocity), 0.05, 0.71)
            : std::max(0.25, speedForRoom(std::abs(side_error) + 0.10)));
  const double gain = progress_.phase() == PassagePhase::align ? 7.5 : 3.5;
  double lateral =
    std::clamp(-gain * side_error - 0.22 * lateral_velocity, -lateral_cap, lateral_cap);
  // 车尾离开护墙后，按出口目标收敛，不再把偏心车体的轴线延长到外墙旁。
  // 交还普通导航前仍保持锁向、压头和制动扫掠。
  if (exit_lateral && progress_.phase() == PassagePhase::traverse && yaw_ready &&
    along > wall_end + end_pad) {
    lateral = std::clamp(5.0 * (*exit_lateral - sl.y()) - 0.22 * lateral_velocity, -0.5, 0.5);
  }
  bool ready = registered && yaw_ready && std::abs(lateral_error) < 0.045;
  if (ready && approach_radius_ > 0.0 && static_half_width_ > 0.0 &&
    progress_.phase() == PassagePhase::align)
  {
    const double clearance = static_half_width_ - half_size_.y() -
      half_size_.x() * std::abs(std::sin(yaw - heading_));
    ready = passageEntrySettled(
      lateral_error, lateral_velocity, reaction_time, input.brake_deceleration, clearance,
      opposite_bias);
  }
  // 到位回报与最新 TF 一致后，消去转向期低通角速度的拖尾。仍用当前朝向做足迹扫掠。
  const double sweep_rate = yaw_ready && std::abs(yaw_error) < 0.035
    ? std::min(std::abs(yaw_rate_), std::abs(feedback->yaw_rate_command) + 0.02)
    : std::abs(yaw_rate_);
  const double predicted_yaw_error = std::min(kPi / 2, sweep_rate * reaction_time);
  const Eigen::Vector2d half_size =
    half_size_.array() + body_radius * std::sin(predicted_yaw_error);
  const double wall_end_pad = 1.5 * grid->getResolution();
  const double observed_inner_band =
    std::max(0.25, lane.half_width - std::sqrt(2.0) * grid->getResolution());
  const ObservedWall observed_wall{
    lidar_layer,
    wall_center + center_shift * normal,
    normal,
    observed_inner_band,
    lane.wall_begin - sample_s - wall_end_pad,
    lane.wall_end - sample_s + wall_end_pad};
  Eigen::Vector2d obstacle = Eigen::Vector2d::Zero();
  const char * blocking_grid = "合成图";
  bool isolated_live_obstacle = false;
  const auto sweep = [&](
                       const Eigen::Vector2d & velocity, const Eigen::Vector2d & heading_vec,
                       const Eigen::Vector2d & size, bool permit_separation,
                       double decel_override = -1.0, bool full_turn = false,
                       double latency_override = -1.0) {
    const double latency = latency_override < 0.0 ? reaction_time : latency_override;
    const double decel = decel_override >= 0.0 ? decel_override : input.brake_deceleration;
    const Eigen::Vector2d perpendicular(-heading_vec.y(), heading_vec.x());
    // Rotate the eccentric footprint about base_link for each sampled heading.
    const double offset = full_turn ? 0.0 : lateral_offset_;
    const double cut = full_turn ? (2.0 - std::sqrt(2.0)) * size.x() : corner_cut_;
    const Eigen::Vector2d center = base_position - offset * perpendicular;
    const Eigen::Vector2d prior_size =
      size + kAxialSafetyMargin * Eigen::Vector2d(
                                    std::abs(axis.dot(heading_vec)),
                                    std::abs(axis.dot(perpendicular)));
    isolated_live_obstacle = false;
    if (!map_bias) {
      blocking_grid = "合成图";
      return sweepClear(
        *grid, center, heading_vec, prior_size, velocity, latency,
        decel, &obstacle, cut, true, permit_separation);
    }
    if (!sweepClear(
          *observed_grid, center, heading_vec, size, velocity, latency,
          decel, &obstacle, cut, false, permit_separation,
          &observed_wall)) {
      blocking_grid = "实时图";
      unsigned int x, y;
      const bool held = observed_wall.layer &&
                        observed_grid->worldToMap(obstacle.x(), obstacle.y(), x, y) &&
                        !observed_wall.layer->observedBounds(x, y);
      isolated_live_obstacle = held || isolatedObservation(*observed_grid, obstacle);
      return false;
    }
    // 静态先验不依赖最近一帧点云，保留控制反应时间和完整制动距离。
    // 上面的实时层仍按采样年龄和代价地图更新周期扩展扫掠。
    const Eigen::Vector2d map_axis = to_planning.inverse() * heading_vec;
    const Eigen::Vector2d map_center = position - offset * Eigen::Vector2d(-map_axis.y(), map_axis.x());
    const Eigen::Vector2d map_velocity = to_planning.inverse() * velocity;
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
    // 单侧配准还要检查未平移的对侧先验。两次检查使用同一标定壁面，
    // 避免把原位先验中占用格的内边缘误当作另一道更窄的实体墙。
    ObservedWall original_wall = prior_wall;
    original_wall.checked_side = registration_->observed_side;
    if (
      registration_->single_wall &&
      !sweepClear(
        *prior_grid, map_center, map_axis, prior_size, map_velocity, input.reaction_time,
        decel, &obstacle, cut, true, permit_separation, &original_wall)) {
      blocking_grid = "单侧配准的原位先验图";
      obstacle = to_planning * obstacle + translation;
      return false;
    }
    const Eigen::Vector2d shifted = map_center - *map_bias * lane.normal();
    const bool ok = sweepClear(
      *prior_grid, shifted, map_axis, prior_size, map_velocity, input.reaction_time,
      decel, &obstacle, cut, true, permit_separation, &prior_wall);
    if (!ok) {
      blocking_grid = "先验图";
      obstacle = to_planning * obstacle + translation + *map_bias * normal;
    }
    return ok;
  };
  // 对齐时车体绕 base_link 转动。偏心足迹的外接圆能覆盖全部角度，
  // 用沿通道的外切正八边形扫掠到刹停点，避免大角速下重复放大矩形。
  // 有完整关节行程标定时采用覆盖升降全过程的网格包络。
  // 其他车模仍使用偏心矩形的外接圆，放行穿洞仍需收到同一请求的压头到位反馈。
  const Eigen::Vector2d turn_box = Eigen::Vector2d::Constant(turn_radius);
  // 优先用整圈包络，靠墙时再逐角度检查到目标航向的偏心足迹。
  const auto rotation_clear = [&]() {
    if (sweep(Eigen::Vector2d::Zero(), axis, turn_box.array() + 0.020, false, -1.0, true)) {
      return true;
    }
    const double correction = std::remainder(heading_ - yaw, 2.0 * kPi);
    const int samples = std::max(1, static_cast<int>(std::ceil(std::abs(correction) / 0.04)));
    const Eigen::Vector2d padded = half_size_.array() + 0.014;
    for (int i = 0; i <= samples; ++i) {
      const Eigen::Vector2d heading_vec = Eigen::Rotation2Dd(correction * i / samples) * body_axis;
      if (!sweep(Eigen::Vector2d::Zero(), heading_vec, padded, false)) {
        return false;
      }
    }
    return true;
  };
  const bool can_turn = yaw_ready || rotation_clear();
  if (turning && !can_turn) {
    // 转向包络碰到洞外侧墙，先保姿横移，远离触发门控的墙面。候选仍需通过
    // 下方当前姿态及角速度的制动扫掠，不能为了获取转向空间直接向洞内推进。
    const double side = normal.dot(obstacle - base_position);
    if (std::abs(side) > 0.5 * half_size_.y() && std::abs(sl.y()) < lane.half_width) {
      const double gap = turn_radius + 0.07 - std::abs(side);
      lateral = -std::copysign(
        std::clamp(4.5 * gap - 0.15 * std::abs(lateral_velocity), 0.24, 0.55), side);
    }
  } else if (turning && std::abs(side_error) < 0.20) {
    // 大角度原地掉头的扫掠中心是 base_link，最后再补偿折叠车体的偏心量。
    const double blend = std::clamp(std::abs(yaw_error) / 0.8, 0.0, 1.0);
    const double pivot_error = approach_error + blend * direction * lateral_offset_;
    const double pivot_gain = std::abs(steering_error) < 0.065 ? 0.74 : turn_gain;
    lateral = std::clamp(
      -pivot_gain * pivot_error - 0.10 * lateral_velocity, -lateral_cap, lateral_cap);
  }
  if (can_turn && registered && progress_.phase() == PassagePhase::align &&
    std::abs(steering_error) > 0.065) {
    // 大横偏斜入时，在最后四分之一圈逐渐接入直行归中，避免转完才二次横冲。
    // 按实时图延迟给侧移预留制动行程，合速度仍须通过下方完整的扫掠检查。
    const double blend = std::clamp(1.0 - std::abs(yaw_error) / (kPi / 2), 0.0, 1.0);
    double cap =
      speedForRoom(std::abs(steering_error) + 0.035, reaction_time - input.reaction_time);
    if (!yaw_ready) {
      // 尚未对准时只延续已有的向心运动，不为小横偏的原地掉头额外提速。
      const double closing = -std::copysign(1.0, steering_error) * lateral_velocity;
      cap = std::min(cap, std::max(std::abs(lateral), closing));
    }
    const double centering = std::clamp(-gain * steering_error - 0.22 * lateral_velocity, -cap, cap);
    lateral += blend * (centering - lateral);
  }
  // 保姿时仅沿已验证的当前朝向平移让出转向空间。仍在旋转时保留角速度扫掠。
  // 低通角速度在转向末尾仍较大，这段时间沿用完整旋转包络，
  // 避免切到同时扩张长宽的矩形后，在墙角凭空多出两个尖角。
  const bool rotate_sweep = (can_turn && !yaw_ready && (turning || sweep_rate > 0.16)) ||
    half_size.minCoeff() >= turn_radius;
  const auto safe = [&](const Eigen::Vector2d & velocity, bool permit_separation = false) {
    if (rotate_sweep) {
      return sweep(velocity, axis, turn_box, false, -1.0, true);
    }
    return sweep(velocity, body_axis, half_size, permit_separation);
  };
  const auto scaleSafe = [&](const Eigen::Vector2d & candidate) -> std::optional<Eigen::Vector2d> {
    double low = 0.0, high = 1.0;
    while ((high - low) * candidate.norm() > 0.015) {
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
      // 航向已收敛时尽量保留轴向速度，同时确保剩余侧移能在墙前完成。
      if (yaw_ready && registered && longitudinal > 0.0) {
        const double gap = align_entry - along - 0.06;
        const double needed = std::max(0.0, std::abs(lateral_error) - 0.025);
        if (gap > 0.0 && 0.5 * std::abs(transverse) * gap >= needed * longitudinal) {
          const Eigen::Vector2d gentler = axial + 0.5 * transverse * normal;
          if (safe(gentler, true)) {
            return gentler;
          }
        }
      }
      // 对齐归中阶段绝不能为了保留微小轴向爬行而直接丢弃横向归中；优先缩比例保留归中分量。
      if (const auto scaled_track = scaleSafe(tracking)) {
        return scaled_track;
      }
      if (safe(transverse * normal, true)) {
        return transverse * normal;
      }
      if (const auto scaled_lat = scaleSafe(transverse * normal)) {
        return scaled_lat;
      }
      return std::nullopt;
    }
    if (std::abs(transverse) > 1e-6 && std::abs(longitudinal) > 1e-6 && safe(axial, true)) {
      if (exit_lateral && along > wall_end + end_pad) {
        const Eigen::Vector2d gentler = axial + 0.5 * transverse * normal;
        if (safe(gentler, true)) {
          return gentler;
        }
      }
      return axial;
    }
    return scaleSafe(tracking);
  };
  const double dt_control = now - input.previous_control_stamp;
  const bool fresh_input = input.has_previous_velocity && input.previous_control_stamp >= 0.0 &&
                           dt_control > 0.0 && dt_control < kPoseTimeout;
  const double axial_reference = std::max(
    direction * axis.dot(fresh_input ? input.previous_velocity : input.velocity),
    direction * axis.dot(input.velocity));
  const double increment =
    input.effective_accel_limit * (fresh_input ? dt_control : input.prediction_dt);
  double traverse_speed =
    std::clamp(std::max(0.0, axial_reference) + increment, 0.0, input.effective_speed_limit);
  // 出洞移交 MINCO 前轻微收紧巡航上限，防止下坡重力将实测速度推高到 MINCO 2% 超速拒收线以上。
  if (exit - along <= body_radius + brake_distance) {
    traverse_speed = std::min(traverse_speed, 0.95 * input.effective_speed_limit);
  }
  // 提前一个地图更新周期进入出口减速段，给限加速度的速度平滑器留出响应时间。
  const double goal_speed = goal_room
    ? speedForRoom(*goal_room, costmap_period_ + input.prediction_dt)
    : input.effective_speed_limit;
  double forward_probe_speed = std::min(traverse_speed, goal_speed);
  if (exit < wall_exit) {
    forward_probe_speed =
      std::min(forward_probe_speed, 1.4 * std::max(0.0, exit - along + 0.04));
  }
  const auto forward = chooseVelocity(forward_probe_speed, lateral);
  const bool forward_clear = forward.has_value();

  const auto current_phase = progress_.step(
    along, align_entry - 0.35, align_entry, exit, ready, forward_clear, now, isolated_live_obstacle,
    std::abs(lateral_error) +
      half_size.norm() * (std::abs(yaw_error) + reaction_time * std::abs(yaw_rate_)));
  if (
    current_phase == PassagePhase::traverse && input.request_external_plan &&
    exit - along <= body_radius + brake_distance) {
    input.request_external_plan();
  }
  if (current_phase == PassagePhase::clear) {
    const bool decision_retreat = progress_.isDecisionReverse();
    const bool parked_inside_wall =
      !decision_retreat && exit < wall_exit && lane.overlaps(position, rotation_clearance);
    if (!parked_inside_wall && !decision_retreat) {
      egress_ = PassageEgress{*preview_, input.path_version, now + 1.0};
    }
    release(stamp, protected_yaw);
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
    release(stamp, protected_yaw);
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

  // 低头等待与几何受阻分开。只有扫掠受阻才触发侧移让位或后撤。
  const bool align_yaw = can_turn && permission.may_align;
  publishHeading(stamp, align_yaw ? heading_ : yaw, true, lower_gimbal_req, align_yaw);

  publishState(
    stamp, phaseToMsg(current_phase), static_cast<int>(index), direction, heading_,
    std::max(0.0, align_entry - along), true, under_beam, lower_gimbal_req, yaw_ready);

  double expected_longitudinal;
  if (!can_turn) {
    expected_longitudinal = 0.0;
    // 旋转包络在入口两角间交替受阻时，继续左右横移不能腾出转身空间。
    // 低头完成后即使车头已探入保护区，仍可在入口外沿轴线退开，禁止抬头或原地硬转。
    const bool folded = lower_gimbal_req && permission.may_align && feedback &&
      feedback->gimbal_lowered;
    if (approach_radius_ > 0.0 && current_phase == PassagePhase::align &&
      (folded || !lane.overlapsPortal(position, rotation_clearance)))
    {
      const double backoff = passageTurnBackoff(
        along, wall_entry, half_size_.x(), turn_radius, steering_error, speed, yaw_rate_, folded);
      if (backoff > 0.0) {
        expected_longitudinal = -std::min(
          {0.40, input.effective_speed_limit, std::max(0.0, -axial_reference) + increment,
           speedForRoom(backoff, reaction_time - input.reaction_time)});
        lateral = 0.0;
        RCLCPP_INFO_THROTTLE(
          node->get_logger(), *node->get_clock(), 1000,
          "通道 %zu 入口转向受阻，保姿后撤 %.3f m 后重试", index, backoff);
      }
    }
  } else if (current_phase == PassagePhase::reverse) {
    const double retreat = std::min(
      {input.effective_speed_limit, std::max(0.0, -axial_reference) + increment,
       speedForRoom(along - align_entry + 0.18)});
    expected_longitudinal = yaw_ready ? -retreat : 0.0;
  } else if (current_phase == PassagePhase::traverse || ready) {
    expected_longitudinal = yaw_ready ? traverse_speed : 0.0;
  } else {
    // align_entry 已包含纵向安全余量。转弯时用整圈半径替换车身半长，
    // 保持旋转边界；最后一段按剩余转角分配行程，避免转完前速度衰减到零。
    const bool pivoting = turning && std::abs(steering_error) < 0.065;
    // 近场才从自转切到对齐时，在侧壁前保留归中距离，避免斜入的车身贴住入口角。
    const double staging = approach_radius_ > 0.0 && std::abs(steering_error) > 0.065 ? 0.15 : 0.0;
    const double alignment_room = (yaw_ready ? 0.0 : turn_radius - half_size_.x()) + staging;
    const double buffer = pivoting ? 0.0 : kAxialSafetyMargin;
    const double room = std::max(0.0, align_entry - along - buffer - alignment_room);
    expected_longitudinal = std::min(traverse_speed, speedForRoom(room));
    if (turning) {
      const double turn_time = pivoting ? 0.32 + 0.20 * std::abs(yaw_error) : 0.75;
      expected_longitudinal = std::min(expected_longitudinal, room / turn_time);
    }
    // 转动过程中偏心足迹会自行回正。仅按转完以后仍需消除的横偏限制推进，
    // 旋转包络与侧墙间的剩余距离继续限制轴向速度。
    if (std::abs(steering_error) >= (turning ? 0.20 : 0.045)) {
      const double converging_rate =
        std::max(std::abs(lateral), -std::copysign(1.0, steering_error) * lateral_velocity);
      expected_longitudinal = std::min(
        expected_longitudinal, room * std::max(converging_rate, 0.0) / std::abs(steering_error));
    }
  }
  expected_longitudinal = std::min(expected_longitudinal, goal_speed);
  if (exit < wall_exit && expected_longitudinal > 0.0) {
    expected_longitudinal =
      std::min(expected_longitudinal, 1.4 * std::max(0.0, exit - along + 0.04));
  }
  const auto selection =
    expected_longitudinal == forward_probe_speed && current_phase != PassagePhase::align
      ? forward
      : chooseVelocity(
          expected_longitudinal, lateral, current_phase == PassagePhase::align && !ready);
  Eigen::Vector2d desired = selection.value_or(Eigen::Vector2d::Zero());
  const bool velocity_unsafe = input.velocity.norm() >= 0.04 && !safe(input.velocity, true);
  if (velocity_unsafe || !selection) {
    const double blocked_side = normal.dot(obstacle - footprint_center);
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *node->get_clock(), 1000,
      "通道扫掠诊断 phase=%u along=%.3f lateral=%.3f vel=(%.3f, %.3f) "
      "expected=%.3f selection=%d forward_clear=%d grid=%s obstacle=(%.3f, %.3f) "
      "blocked_side=%.3f isolated_live=%d registered=%d map_bias=%d",
      static_cast<unsigned>(phaseToMsg(current_phase)), along, lateral_error, input.velocity.x(),
      input.velocity.y(), expected_longitudinal, selection ? 1 : 0, forward_clear ? 1 : 0,
      blocking_grid, obstacle.x(), obstacle.y(), blocked_side, isolated_live_obstacle ? 1 : 0,
      registered ? 1 : 0, map_bias ? 1 : 0);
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
      (rotate_sweep ? sweep(input.velocity, axis, turn_box, false, 0.0, true)
                    : sweep(input.velocity, body_axis, half_size, true, 0.0));
    // 一旦决定减速，点云采样年龄不再是执行减速的延迟。对实测惯性段用控制
    // 延迟 + 完整刹车距离复核，候选速度仍独立通过含点云年龄的全程扫掠。
    const bool brake_clear =
      velocity_unsafe && selection &&
      (rotate_sweep
         ? sweep(input.velocity, axis, turn_box, false, -1.0, true, input.reaction_time)
         : sweep(input.velocity, body_axis, half_size, false, -1.0, false, input.reaction_time));
    const bool slowing_safely = brake_clear && selection->norm() < speed;
    const bool opposite_wall_overshoot =
      std::abs(lateral_error) > 0.08 &&
      blocked_side * lateral_error < 0.0 &&
      std::abs(blocked_side) >= half_size.y() + 0.15;
    const bool align_smooth_redirect =
      velocity_unsafe && selection && current_phase == PassagePhase::align &&
      along < portal_entry - 0.10 &&
      (std::abs(lateral_error) <= 0.045 || lateral_error * normal.dot(*selection) <= 1e-3) &&
      (slowing_safely || safe(0.5 * (input.velocity + *selection), true) ||
       (reaction_window_clear && (along < align_entry - 0.05 || opposite_wall_overshoot)));
    const bool exit_braking =
      current_phase == PassagePhase::traverse && along > portal_clear && slowing_safely;
    if (side_wall_grazing || align_smooth_redirect || exit_braking) {
      desired = *selection;
    } else {
      std::optional<Eigen::Vector2d> align_centering;
      if (velocity_unsafe && current_phase == PassagePhase::align && along < wall_entry - 0.05) {
        // 斜入时横向已在减速，叠加轴向提速仍可能使合速度变大。先沿安全
        // 候选方向减速一个控制周期，复核惯性段和新速度各自的完整制动包络。
        if (brake_clear && yaw_ready && selection->norm() >= speed &&
          std::abs(normal.dot(*selection)) < std::abs(lateral_velocity) &&
          lateral_error * normal.dot(*selection) <= 1e-3) {
          const double dt = fresh_input ? dt_control : input.prediction_dt;
          const double reduced = std::max(0.0, speed - input.brake_deceleration * dt);
          const Eigen::Vector2d redirect = selection->normalized() * reduced;
          if (safe(redirect, true)) {
            align_centering = redirect;
          }
        }
        const double gap = align_entry - along - kAxialSafetyMargin;
        if (!align_centering && yaw_ready && registered && gap > 0.0 &&
          lateral_velocity * lateral_error < 0.0 && std::abs(lateral_error) > 0.045) {
          // 斜入时已向中线运动，按剩余距离分配归中量。两轴只减速，
          // 候选及从实测速度过渡的中间速度均须通过完整制动扫掠。
          const double forward_speed = std::min(expected_longitudinal, direction * axis.dot(input.velocity));
          const double slope = (std::abs(lateral_error) - 0.025) / gap;
          for (double fraction : {1.0, 0.5, 0.25}) {
            const double advance = fraction * forward_speed;
            if (advance <= 0.0 || slope * advance >= std::abs(lateral_velocity)) {
              continue;
            }
            const Eigen::Vector2d redirect =
              advance * (direction * axis - std::copysign(slope, lateral_error) * normal);
            if (safe(redirect) && safe(0.5 * (input.velocity + redirect))) {
              align_centering = redirect;
              break;
            }
          }
        }
        if (!align_centering && std::abs(lateral_error) > 0.045) {
          const auto pure_center = chooseVelocity(0.0, lateral, true);
          if (pure_center && safe(0.5 * (input.velocity + *pure_center), true)) {
            align_centering = pure_center;
          }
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
            !can_turn ? std::max(0.08, lane.half_width - 0.05) : 0.08;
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
