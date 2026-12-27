// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <vector>

#include "srm27_minco_interfaces/msg/passage_heading.hpp"
#include "srm27_minco_interfaces/msg/passage_heading_feedback.hpp"
#include "srm27_passage/passage.hpp"

namespace srm27_passage
{

struct PassagePreview
{
  double distance;
  std::size_t lane;
  int direction;
  double entry_along{0.0};
};

// 远处路径预判仍用于出口重规划。只有车体接近本次行驶方向的侧壁入口时才接管姿态。
// 半径为零保留原有长坡预告距离。已进入保护区的车体由执行器单独保持机械锁。
inline bool nearPassageEntry(
  const Passage & lane, int direction, const Eigen::Vector2d & position, double radius)
{
  const double entry = direction > 0 ? lane.wall_begin : lane.wall_end;
  return radius == 0.0 || (lane.point(entry) - position).squaredNorm() <= radius * radius;
}

struct PassageEgress
{
  PassagePreview completed;
  std::uint64_t path_version;
  double replan_deadline;

  // 出洞时全局路径可能仍从侧壁内计算。给规划器一次从出口外重算的机会。
  bool waitForPlan(
    const std::optional<PassagePreview> & next, const Passage & lane,
    const Eigen::Vector2d & goal, std::uint64_t current_path_version, double now) const
  {
    if (now >= replan_deadline) {
      return false;
    }
    const double exit = completed.direction > 0 ? lane.portal_end : lane.portal_begin;
    return next && next->lane == completed.lane &&
           (current_path_version == path_version ||
            (next->direction != completed.direction &&
             completed.direction * (lane.project(goal).x() - exit) >= 0.0));
  }
};

// 判断沿 travel 移动是否相对已重叠的近场占用格严格扩大分离。
inline bool increasingSeparation(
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
  if (widest_gap > 0.0) {
    return false;
  }
  if (separating_travel > 1e-6) {
    return true;
  }
  // 车尾侧边栅格已重叠时，沿远离该栅格的车体正交轴脱离且另一轴不逼近也属于合法分离；
  // 贴近侧壁横向回中时，容许微小偏航角（<= ~8.5°）在纵轴上投影出的微弱负分量，避免死锁。
  const double signed_along = body_axis.dot(obstacle);
  const double travel_along = body_axis.dot(travel);
  const double signed_lat = body_normal.dot(obstacle);
  const double travel_lat = body_normal.dot(travel);
  const double along_sep =
    std::abs(signed_along) > 1e-3 ? -std::copysign(1.0, signed_along) * travel_along : 0.0;
  const double lat_sep =
    std::abs(signed_lat) > 1e-3 ? -std::copysign(1.0, signed_lat) * travel_lat : 0.0;
  const bool side_obstacle = std::abs(signed_lat) >= half_size.y() - half_cell;
  const bool lat_recenter_ok =
    lat_sep > 1e-6 &&
    (along_sep >= -1e-6 || (side_obstacle && along_sep >= -0.15 * lat_sep));
  return (along_sep > 1e-6 && lat_sep >= -1e-6) || lat_recenter_ok;
}

inline Eigen::Vector2d pathPoint(const geometry_msgs::msg::PoseStamped & pose)
{
  return {pose.pose.position.x, pose.pose.position.y};
}

// 判断车体是否已进入过洞锁存区。侧壁之前只保留有限的入口漏斗，避免在仍有较大横向误差时
// 过早接管通道控制。过早锁存会让横向归中和轴向扫掠同时生效，容易在第二个洞前出现制动停顿。
inline bool shouldLatchPassage(
  double along, double lateral_offset, double wall_entry, double lane_half_width,
  double approach_distance)
{
  const double entry_gap = wall_entry - along;
  if (entry_gap > approach_distance) {
    return false;
  }
  double lateral_limit = lane_half_width;
  if (entry_gap >= -0.05) {
    lateral_limit = lane_half_width +
      std::min(0.55, 0.12 + 0.30 * std::max(0.0, entry_gap));
  }
  return std::abs(lateral_offset) <= lateral_limit;
}

// 斜向切入时，等当前位置进入漏斗再刹车可能已经贴住门柱。
// 只在制动行程会切入洞口转身范围时提前接管，平行路过或远离中线不触发。
inline bool brakingIntoPassage(
  double entry_gap, double lateral, double axial_stopping, double lateral_stopping,
  double half_width, double turn_clearance)
{
  return entry_gap > 0.0 && entry_gap - axial_stopping <= turn_clearance &&
         lateral * lateral_stopping < 0.0 &&
         std::abs(lateral) - std::abs(lateral_stopping) <= half_width;
}

// 先完成粗航向对准，再用雷达实时图配准通道边界。已获得双侧配准后，
// traverse 期间不重复扫墙，单侧配准则继续尝试升级为双侧配准。
inline bool shouldScanPassageWalls(
  bool yaw_ready, bool aligning, bool registration_missing, bool single_wall,
  double sample_distance)
{
  return yaw_ready && (aligning || registration_missing || single_wall) &&
         std::abs(sample_distance) <= 2.2;
}

inline double passageHeading(double lane_heading, int direction, double forward_yaw)
{
  constexpr double kPi = 3.14159265358979323846;
  return std::remainder(
    lane_heading + (direction < 0 ? kPi : 0.0) - forward_yaw, 2.0 * kPi);
}

struct PassageHeadingPermission
{
  bool may_align;
  bool ready;
};

// 保姿时先等本次低头确认。实车一旦开始转向，组合反馈会由 3 回落到 1，
// 因此连续转向期间保留授权，失联或转向被撤回后重新等确认。进洞始终要最新的双到位。
inline PassageHeadingPermission passageHeadingPermission(
  bool needs_fold, bool lower_requested, bool was_aligning, std::uint64_t request_id,
  const srm27_minco_interfaces::msg::PassageHeadingFeedback * feedback, double age)
{
  const bool fresh = feedback && feedback->request_id == request_id &&
    age >= -0.05 && age <= 0.18 && std::isfinite(feedback->yaw_rate_command);
  const bool may_align = !needs_fold ||
    (lower_requested && fresh && (was_aligning || feedback->gimbal_lowered));
  const bool ready = may_align && was_aligning && fresh && feedback->aligned &&
    (!needs_fold || (feedback->gimbal_lowered && feedback->ready));
  return {may_align, ready};
}

// 保姿与转向共用一次过洞请求号。即使保姿已到位，仍需核对上次实际下发的
// 目标与本帧定位航向，防止把「保持原地朝向」误认为「对准通道」。
inline bool passageHeadingReady(
  bool target_requested, bool feedback_ready, double yaw, double target_yaw)
{
  constexpr double kPi = 3.14159265358979323846;
  return target_requested && feedback_ready &&
         std::abs(std::remainder(yaw - target_yaw, 2.0 * kPi)) <=
         srm27_minco_interfaces::msg::PassageHeading::YAW_TOLERANCE_RAD;
}

// Do not begin the protocol-driven chassis turn while the vehicle still has
// meaningful translational or yaw momentum. A stop command and a 180-degree
// turn in the same cycle can carry the footprint across a narrow portal before
// the yaw loop reports alignment.
inline bool passageTurnMayBegin(
  double linear_speed, double yaw_rate, double speed_tolerance = 0.12,
  double yaw_rate_tolerance = 0.12)
{
  return std::isfinite(linear_speed) && std::isfinite(yaw_rate) &&
         linear_speed <= speed_tolerance && std::abs(yaw_rate) <= yaw_rate_tolerance;
}

inline bool passageNeedsStagingRetreat(double along, double safe_stage)
{
  return std::isfinite(along) && std::isfinite(safe_stage) && along > safe_stage + 0.04;
}

// wall_entry 已扣除车身半长及轴向安全余量。折叠确认后允许车头已探入、
// 旋转中心仍在墙外的车沿原姿态后撤。旋转中心始终保留轴向安全余量。
// 返回沿通道轴线需后退的距离，实际速度仍由完整制动扫掠决定。
inline double passageTurnBackoff(
  double along, double wall_entry, double half_length, double turn_radius,
  double lateral_error, double speed, double yaw_rate, bool folded = false)
{
  const double stage = wall_entry - std::max(0.0, turn_radius - half_length) - 0.10;
  const double retreat_limit = wall_entry + (folded ? half_length : 0.0);
  if (along < retreat_limit && passageNeedsStagingRetreat(along, stage) &&
    std::abs(lateral_error) < 0.14 && passageTurnMayBegin(speed, yaw_rate, 0.45, 0.30))
  {
    return along - stage;
  }
  return 0.0;
}

// 侧向惯性不能把已归中的车身带过对侧净空。单侧观测时同时检查原位先验的对侧。
inline bool passageEntrySettled(
  double error, double lateral_velocity, double latency, double deceleration,
  double clearance, double opposite_bias)
{
  if (!(deceleration > 0.0) || !(latency >= 0.0)) {
    return false;
  }
  const double limit = std::min(0.030, clearance - 0.006);
  const double stop = error + lateral_velocity *
    (latency + 0.5 * std::abs(lateral_velocity) / deceleration);
  return std::abs(error) < limit && std::abs(stop) < limit &&
         std::abs(error + opposite_bias) < limit && std::abs(stop + opposite_bias) < limit;
}

inline int passageStagingDirection(double along, double safe_stage, double tolerance = 0.04)
{
  if (!std::isfinite(along) || !std::isfinite(safe_stage) ||
      !std::isfinite(tolerance) || tolerance < 0.0) {
    return 0;
  }
  if (along > safe_stage + tolerance) {return -1;}
  if (along < safe_stage - tolerance) {return 1;}
  return 0;
}

// 两档分级预告（一档宽松可撤销）：
// 沿当前路径按通道长度自适应前瞻，容忍常规斜入与靠墙偏差（横向放宽至通道半宽、偏角放宽至 ~56°），
// 只要连续穿过梁区或以走廊内持续直行抵达梁区终点即触发预告；仍严格排除平行路过、垂直横穿与中途折返。
inline std::optional<PassagePreview> previewPassage(
  const nav_msgs::msg::Path & path, const std::vector<Passage> & lanes,
  const Eigen::Vector2d & position)
{
  constexpr double horizon = 4.5;
  constexpr double step = 0.035;
  constexpr double max_path_offset = 1.0;
  constexpr double min_alignment_cos = 0.55;
  std::size_t nearest = 0;
  double fraction = 0.0;
  double closest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < path.poses.size(); ++i) {
    const auto a = pathPoint(path.poses[i - 1]);
    const Eigen::Vector2d delta = pathPoint(path.poses[i]) - a;
    if (delta.squaredNorm() < 1e-12) {
      continue;
    }
    const double t = std::clamp((position - a).dot(delta) / delta.squaredNorm(), 0.0, 1.0);
    const double distance = (a + t * delta - position).squaredNorm();
    if (distance < closest) {
      nearest = i;
      fraction = t;
      closest = distance;
    }
  }
  if (nearest == 0 || closest > max_path_offset * max_path_offset) {
    return std::nullopt;
  }

  std::optional<PassagePreview> best;
  for (std::size_t index = 0; index < lanes.size(); ++index) {
    const auto & lane = lanes[index];
    const double look_ahead = std::max(7.5, lane.length + 4.5);
    const double lane_band = lane.half_width;
    double offset = 0.0;
    double wall_arc = -1.0;
    double corridor_arc = 0.0;
    double corridor_entry = -std::numeric_limits<double>::infinity();
    double deepest_along = -std::numeric_limits<double>::infinity();
    bool crossed = false;
    int direction = 0;

    auto recordCandidate = [&](int dir, double entry_arc, double entry_s) {
      const double wall = dir > 0 ? lane.wall_begin : lane.wall_end;
      const double wall_gap = dir * (wall - lane.project(position).x());
      const double dist_along_path = entry_arc >= 0.0 ? entry_arc : std::max(0.0, wall_gap);
      const double distance = std::max(0.0, dist_along_path);
      if (distance <= horizon && (!best || distance < best->distance)) {
        best = PassagePreview{distance, index, dir, entry_s};
      }
    };

    for (std::size_t i = nearest; i < path.poses.size() && offset <= look_ahead && !crossed; ++i) {
      const auto a = lane.project(pathPoint(path.poses[i - 1]));
      const Eigen::Vector2d delta = lane.project(pathPoint(path.poses[i])) - a;
      const double length = delta.norm();
      if (length < 1e-6) {
        continue;
      }
      const double start = i == nearest ? fraction * length : 0.0;
      const int sign = delta.x() > 0 ? 1 : -1;
      const double wall_entry = sign > 0 ? lane.wall_begin : -lane.wall_end;
      const double entry = sign > 0 ? lane.portal_begin : -lane.portal_end;
      const double exit = sign > 0 ? lane.portal_end : -lane.portal_begin;
      double prev_s = start;
      for (double s = start; s <= length;) {
        const Eigen::Vector2d local = a + (s / length) * delta;
        const double along = sign * local.x();
        const double arc = offset + s - start;
        const double ds = s - prev_s;
        prev_s = s;
        if (std::abs(local.y()) > lane_band || std::abs(delta.x()) < min_alignment_cos * length) {
          direction = 0;
          wall_arc = -1.0;
          corridor_arc = 0.0;
          corridor_entry = -std::numeric_limits<double>::infinity();
          deepest_along = -std::numeric_limits<double>::infinity();
        } else {
          if (direction != sign) {
            if (along <= entry + step && along >= std::min(wall_entry, entry) - 0.65) {
              direction = sign;
              wall_arc = along >= wall_entry ? arc : -1.0;
              corridor_arc = 0.0;
              corridor_entry = along;
              deepest_along = along;
            } else {
              direction = 0;
              wall_arc = -1.0;
              corridor_arc = 0.0;
              corridor_entry = -std::numeric_limits<double>::infinity();
              deepest_along = -std::numeric_limits<double>::infinity();
            }
          } else {
            if (wall_arc < 0.0 && along >= wall_entry) {
              wall_arc = arc;
            }
            if (along >= wall_entry - 0.05) {
              corridor_arc += ds;
              deepest_along = std::max(deepest_along, along);
            }
            if (along >= exit) {
              recordCandidate(direction, wall_arc, corridor_entry);
              crossed = true;
              break;
            }
          }
        }
        if (s == length) {
          break;
        }
        s = std::min(length, s + step);
      }
      offset += length - start;
    }

    // 目标点本身落在梁下/通道内部时（路径在走廊内正常终止而非折返/拐出），同样需要提前对正与压云台。
    if (!crossed && direction != 0) {
      const double entry = direction > 0 ? lane.portal_begin : -lane.portal_end;
      if (corridor_arc >= 0.40 && deepest_along >= entry + 0.10) {
        recordCandidate(direction, wall_arc, corridor_entry);
      }
    }
  }
  return best;
}

}  // namespace srm27_passage
