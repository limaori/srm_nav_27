// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Core>

namespace srm27_minco_core
{
// One immutable snapshot, transformed to the planning frame at trajectory t=0.
// Occupied cells belong to the current scan only. Each moving footprint adds
// a spatially compact soft cost at the *same* time as the ego sample.
struct VelocityField
{
  struct Footprint
  {
    Eigen::Vector2d center;
    Eigen::Vector2d velocity;
    double radius;
    double confidence;
  };
  std::vector<Footprint> targets;

  struct Sample
  {
    double cost{0.0};
    Eigen::Vector2d gradient{Eigen::Vector2d::Zero()};
    double time_derivative{0.0};
  };

  Sample query(const Eigen::Vector2d & position, double t, double robot_radius) const
  {
    Sample sample;
    if (t < 0.0 || t >= 1.0) {return sample;}
    // Fade smoothly over the final 0.2 s, avoiding a discontinuity in dJ/dT.
    const double u = std::max(0.0, (t - 0.8) * 5.0);
    const double fade = 1.0 - u * u * (3.0 - 2.0 * u);
    const double fade_rate = -30.0 * u * (1.0 - u);
    for (const auto & target : targets) {
      const auto delta = (position - target.center - t * target.velocity).eval();
      const double distance = std::sqrt(delta.squaredNorm() + 1.0e-6);
      const double gap = robot_radius + target.radius + 0.26 +
        0.25 * (1.0 - target.confidence) + 0.21 * t - distance;
      if (gap <= 0.0) {continue;}
      const double weight = target.confidence;
      const double slope = 2.0 * weight * fade * gap;
      sample.cost += weight * fade * gap * gap;
      sample.gradient -= (slope / distance) * delta;
      sample.time_derivative += weight * fade_rate * gap * gap +
        slope * (0.21 + delta.dot(target.velocity) / distance);
    }
    return sample;
  }
};
}  // namespace srm27_minco_core
