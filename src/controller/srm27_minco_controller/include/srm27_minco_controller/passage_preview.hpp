// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <vector>

namespace srm27_minco_controller
{

using PassageLane = std::array<double, 4>;
constexpr double kPassageHalfLength = 0.34;

struct PassagePreview
{
  double distance;
  std::size_t lane;
  int direction;
};

inline bool overlapsPassage(const PassageLane & lane, double x, double y)
{
  return x >= lane[0] - kPassageHalfLength && x <= lane[1] + kPassageHalfLength &&
         std::abs(y - lane[2]) <= lane[3];
}

// 从车辆在当前路径上的投影沿弧长前瞻，横切洞口和入口处掉头均不算穿洞。
inline std::optional<PassagePreview> previewPassage(
  const nav_msgs::msg::Path & path, const std::vector<PassageLane> & lanes, double x, double y,
  const std::optional<PassagePreview> & previous = std::nullopt)
{
  if (path.poses.size() < 2) {
    return std::nullopt;
  }
  constexpr double horizon = 2.0;
  constexpr double step = 0.04;
  std::size_t nearest = 1;
  double fraction = 0.0;
  double closest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double norm2 = dx * dx + dy * dy;
    if (norm2 < 1e-12) {
      continue;
    }
    const double t = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / norm2, 0.0, 1.0);
    const double distance = std::hypot(a.x + t * dx - x, a.y + t * dy - y);
    if (distance < closest) {
      nearest = i;
      fraction = t;
      closest = distance;
    }
  }
  if (closest > 0.65) {
    return std::nullopt;
  }

  std::optional<PassagePreview> best;
  for (std::size_t index = 0; index < lanes.size(); ++index) {
    const auto & lane = lanes[index];
    const int prior_direction = previous && previous->lane == index ? previous->direction : 0;
    const bool along_exit = std::abs(x - lane[prior_direction > 0 ? 1 : 0]) <= kPassageHalfLength &&
                            prior_direction != 0 && std::abs(y - lane[2]) <= lane[3];
    double offset = 0.0;
    double run_start = 0.0, progress = 0.0;
    int direction = 0;
    for (std::size_t i = nearest; i < path.poses.size() && offset <= horizon; ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double length = std::hypot(dx, dy);
      if (length < 1e-6) {
        continue;
      }
      const double start = i == nearest ? fraction * length : 0.0;
      const int sign = dx > 0 ? 1 : -1;
      const bool leaving = along_exit && sign == prior_direction;
      const double xmin = leaving && sign < 0 ? lane[0] - kPassageHalfLength : lane[0];
      const double xmax = leaving && sign > 0 ? lane[1] + kPassageHalfLength : lane[1];
      for (double s = start; s < length && offset + s - start <= horizon;) {
        const double ds = std::min(step, length - s);
        const double t = (s + 0.5 * ds) / length;
        const double px = a.x + t * dx, py = a.y + t * dy;
        if (
          px >= xmin && px <= xmax && std::abs(py - lane[2]) <= std::min(0.20, lane[3]) &&
          std::abs(dx) >= 0.8 * length && (prior_direction == 0 || sign == prior_direction)) {
          if (direction != sign) {
            direction = sign;
            progress = 0.0;
            run_start = offset + s - start;
          }
          progress += ds * std::abs(dx) / length;
          if (progress >= 0.30 || (leaving && run_start < 0.12 && progress >= 0.02)) {
            if (!best || run_start < best->distance) {
              best = PassagePreview{run_start, index, direction};
            }
            break;
          }
        } else {
          direction = 0;
        }
        s += ds;
      }
      if (best && best->distance <= offset + length - start) {
        break;
      }
      offset += length - start;
    }
  }
  return best;
}

}  // namespace srm27_minco_controller
