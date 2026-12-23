// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#ifndef SRM27_NAV_SMOOTHER__REFERENCE_SMOOTHING_HPP_
#define SRM27_NAV_SMOOTHER__REFERENCE_SMOOTHING_HPP_

#include <string>
#include <vector>

#include <Eigen/Core>

#include "srm27_map_core/grid_snapshot.hpp"
#include "srm27_nav_smoother/sfc_visualization.hpp"

namespace srm27_nav_smoother
{

struct ReferenceSmoothingOptions
{
  int order{6};
  int max_dx{3};
  bool strict_collision{true};
  std::string backend{"corridor"};
  int collision_iter{6};
  bool norm_time{true};
  bool unknown_is_obstacle{true};
  float max_corridor_range{2.5f};
  float corridor_shrink{0.0f};
  float max_speed{3.0f};
  float max_acc{1.0f};
  double simplify_tolerance{0.03};
  double max_segment_length{0.5};
  double max_path_deviation{0.08};
  double straight_tolerance{0.02};
  double output_spacing{0.05};
};

struct ReferenceSmoothingResult
{
  bool success{false};
  bool straight{false};
  bool used_reference{false};
  int iterations{0};
  double solve_time{0.0};
  std::string reason;
  std::vector<Eigen::Vector2f> path;
  std::vector<SfcBox> free_space_boxes;
  std::vector<SfcBox> final_boxes;
};

/// Smooth geometric paths while preserving the reference route and validating
/// every output chord against the occupancy snapshot. A failed QP may retain a
/// collision-free reference path. Invalid or obstructed inputs never succeed.
ReferenceSmoothingResult smoothReferencePath(
  const std::vector<Eigen::Vector2f> & input,
  const srm27_map_core::GridSnapshot & map,
  const ReferenceSmoothingOptions & options,
  double max_time);

}  // namespace srm27_nav_smoother

#endif  // SRM27_NAV_SMOOTHER__REFERENCE_SMOOTHING_HPP_
