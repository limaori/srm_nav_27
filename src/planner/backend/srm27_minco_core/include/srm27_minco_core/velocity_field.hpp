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

#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <vector>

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
    // Negative for the original constant-velocity-only model. For adaptive
    // avoidance, center is already propagated to the ego sample time.
    double observation_age{-1.0};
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
    if (t < 0.0 || t >= 1.0) {
      return sample;
    }
    // Fade smoothly over the final 0.2 s, avoiding a discontinuity in dJ/dT.
    const double u = std::max(0.0, (t - 0.8) * 5.0);
    const double fade = 1.0 - u * u * (3.0 - 2.0 * u);
    const double fade_rate = -30.0 * u * (1.0 - u);
    for (const auto & target : targets) {
      const Eigen::Vector2d dp = position - target.center;
      const double speed_sq = target.velocity.squaredNorm();
      const auto accumulate =
        [&](double shift, double rate, double radius, double growth, double weight) {
          const Eigen::Vector2d delta = dp - shift * target.velocity;
          const double distance = std::sqrt(delta.squaredNorm() + 1.0e-6);
          const double gap = robot_radius + target.radius + radius + growth * t - distance;
          if (gap <= 0.0) {
            return;
          }
          const double slope = 2.0 * weight * fade * gap;
          sample.cost += weight * fade * gap * gap;
          sample.gradient -= (slope / distance) * delta;
          sample.time_derivative += weight * fade_rate * gap * gap +
                                    slope * (growth + rate * delta.dot(target.velocity) / distance);
        };
      accumulate(t, 1.0, 0.26 + 0.25 * (1.0 - target.confidence), 0.21, target.confidence);
      if (target.observation_age >= 0.0 && speed_sq > 0.04) {
        // A vehicle can brake during a blind sweep. Its last observation
        // and its forecast bound a soft capsule, never an occupied wall.
        // In the interior the projection derivative is normal to delta.
        const double projected = dp.dot(target.velocity) / speed_sq;
        const double shift = std::clamp(projected, -target.observation_age, t);
        accumulate(
          shift, projected > t ? 1.0 : 0.0, 0.21, 0.09,
          target.confidence * (0.18 + target.observation_age));
      }
    }
    return sample;
  }
};
}  // namespace srm27_minco_core
