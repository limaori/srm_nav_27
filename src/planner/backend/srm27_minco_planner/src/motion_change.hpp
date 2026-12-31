// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>

#include "rclcpp/time.hpp"
#include "srm27_minco_interfaces/msg/velocity_field.hpp"

namespace srm27_minco_planner
{
// Dispatch hint only. No obstacle is inserted, removed or propagated
// into the optimizer here. The worker checks field age and frame again.
inline bool motionChanged(
  const srm27_minco_interfaces::msg::VelocityField & before,
  const srm27_minco_interfaces::msg::VelocityField & now, double x, double y, double horizon)
{
  const double dt = (rclcpp::Time(now.header.stamp) - rclcpp::Time(before.header.stamp)).seconds();
  if (
    before.epoch != now.epoch || before.header.frame_id != now.header.frame_id ||
    !(dt > 0. && dt <= 0.16) || before.obstacles.size() > 16 || now.obstacles.size() > 16) {
    return false;
  }
  // Compare forecasts at the same instant. Ignore ordinary forward motion,
  // prediction-only frames and small variations of a measured track.
  constexpr double preview = 0.4;
  for (const auto & car : now.obstacles) {
    if (
      car.age != 0. || !(car.confidence >= 0.6 && car.confidence <= 1.) ||
      !(std::hypot(car.vx, car.vy) <= 3.51) || !(car.radius > 0. && car.radius <= 1.) ||
      !(std::hypot(car.x - x, car.y - y) < horizon)) {
      continue;
    }
    const auto found = std::find_if(
      before.obstacles.begin(), before.obstacles.end(),
      [&](const auto & previous) { return previous.id == car.id; });
    if (found == before.obstacles.end()) {
      return true;
    }
    const double dx = car.x + preview * car.vx - (found->x + (dt + preview) * found->vx);
    const double dy = car.y + preview * car.vy - (found->y + (dt + preview) * found->vy);
    if (std::hypot(dx, dy) > std::max(car.radius, 0.32)) {
      return true;
    }
  }
  return false;
}
}  // namespace srm27_minco_planner
