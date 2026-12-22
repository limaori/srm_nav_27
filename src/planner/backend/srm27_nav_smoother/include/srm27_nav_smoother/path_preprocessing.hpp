// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#ifndef SRM27_NAV_SMOOTHER__PATH_PREPROCESSING_HPP_
#define SRM27_NAV_SMOOTHER__PATH_PREPROCESSING_HPP_

#include <vector>

#include <Eigen/Core>

#include "srm27_map_core/grid_snapshot.hpp"

namespace srm27_nav_smoother
{

// The adapter classifies costs strictly greater than this threshold as occupied.
inline constexpr int kSmoothingRawObstacleThreshold = 253;

bool buildSmoothingClearanceMap(
  const srm27_map_core::GridSnapshot & raw,
  const srm27_map_core::GridSnapshot & occupancy, double clearance,
  bool unknown_is_obstacle, srm27_map_core::GridSnapshot & result);

/// Remove duplicate points and optionally simplify within a metric tolerance.
/// Every replacement chord is checked against the same occupancy snapshot used
/// by the smoother. Subdivision then bounds the longest solver input segment.
std::vector<Eigen::Vector2f> prepareSmoothingPath(
  const std::vector<Eigen::Vector2f> & input,
  const srm27_map_core::GridSnapshot & map, bool unknown_is_obstacle,
  double tolerance, double max_segment_length);

}  // namespace srm27_nav_smoother

#endif  // SRM27_NAV_SMOOTHER__PATH_PREPROCESSING_HPP_
