// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <vector>

#include "srm27_map_core/passage.hpp"

namespace srm27_minco_controller
{

struct PassagePreview
{
  double distance;
  std::size_t lane;
  int direction;
};

struct PassageEgress
{
  PassagePreview completed;
  std::uint64_t path_version;
  double replan_deadline;

  // 出洞时全局路径可能仍从侧壁内计算。给规划器一次从出口外重算的机会。
  bool waitForPlan(
    const std::optional<PassagePreview> & next, const srm27_map_core::Passage & lane,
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

inline Eigen::Vector2d pathPoint(const geometry_msgs::msg::PoseStamped & pose)
{
  return {pose.pose.position.x, pose.pose.position.y};
}

// 从当前路径投影开始，只有按顺序经过门洞两端的路径才申请对齐。
inline std::optional<PassagePreview> previewPassage(
  const nav_msgs::msg::Path & path, const std::vector<srm27_map_core::Passage> & lanes,
  const Eigen::Vector2d & position)
{
  constexpr double horizon = 2.0;
  constexpr double look_ahead = 4.5;
  constexpr double step = 0.035;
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
  if (nearest == 0 || closest > 0.65 * 0.65) {
    return std::nullopt;
  }

  std::optional<PassagePreview> best;
  for (std::size_t index = 0; index < lanes.size(); ++index) {
    const auto & lane = lanes[index];
    double offset = 0.0, arc_start = 0.0;
    bool crossed = false;
    int direction = 0;
    for (std::size_t i = nearest; i < path.poses.size() && offset <= look_ahead && !crossed; ++i) {
      const auto a = lane.project(pathPoint(path.poses[i - 1]));
      const Eigen::Vector2d delta = lane.project(pathPoint(path.poses[i])) - a;
      const double length = delta.norm();
      if (length < 1e-6) {
        continue;
      }
      const double start = i == nearest ? fraction * length : 0.0;
      const int sign = delta.x() > 0 ? 1 : -1;
      const double entry = sign > 0 ? lane.portal_begin : -lane.portal_end;
      const double exit = sign > 0 ? lane.portal_end : -lane.portal_begin;
      const double lane_band = std::min(0.22, lane.half_width);
      for (double s = start; s <= length;) {
        const Eigen::Vector2d local = a + (s / length) * delta;
        const double along = sign * local.x();
        const double arc = offset + s - start;
        if (std::abs(local.y()) > lane_band || std::abs(delta.x()) < 0.75 * length) {
          direction = 0;
        } else if (direction != sign && along <= entry + step && along >= entry - 0.65) {
          direction = sign;
          arc_start = arc;
        } else if (direction == sign && along >= exit) {
          const double wall = sign > 0 ? lane.wall_begin : lane.wall_end;
          const double wall_gap = sign * (wall - lane.project(position).x());
          const double distance = std::max(0.0, std::min(arc_start, wall_gap));
          if (distance <= horizon && (!best || distance < best->distance)) {
            best = PassagePreview{distance, index, direction};
          }
          crossed = true;
          break;
        }
        if (s == length) {
          break;
        }
        s = std::min(length, s + step);
      }
      offset += length - start;
    }
  }
  return best;
}

}  // namespace srm27_minco_controller
