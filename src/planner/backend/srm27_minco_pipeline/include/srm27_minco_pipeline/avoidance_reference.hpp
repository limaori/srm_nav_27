// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <vector>

#include "srm27_minco_pipeline/local_path.hpp"
#include "srm27_minco_pipeline/planning_worker.hpp"

namespace srm27_minco_pipeline
{
// The input polyline and requested goals always belong to the route owner.
// Keep their coordinates separate from the mutable MINCO seed.
struct AvoidanceReference
{
  struct Station
  {
    Eigen::Vector2d reference;
    Eigen::Vector2d seed;
    double release;
  };
  std::vector<Station> stations;
  Eigen::Vector2d terminal_normal{Eigen::Vector2d::Zero()};
  bool conflict{false};
  bool detour{false};
  // Signed metres along the final road normal. Only direct evidence
  // refreshes the short memory, never the decaying preference itself.
  double observed_approach_offset{0.0};
  double approach_offset{0.0};

  std::vector<srm27_minco_core::MincoOptimizer::ReferenceKnot> profile(
    const srm27_minco_core::TrajectoryInitialGuess & guess, double min_ratio) const;
};

// Build an initializer only. Every solution must pass the normal independent
// trajectory validator, including when the original local path was blocked.
AvoidanceReference adaptReference(
  const PlanningRequest & request, const LocalPathConfig & config, LocalPathResult & clipped);
}  // namespace srm27_minco_pipeline
