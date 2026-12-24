// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#ifndef REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_
#define REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_

#include <Eigen/Core>
#include <vector>

namespace srm27_nav_smoother::detail
{

// MinimumSnap requires nonzero segment durations. Compare coordinates exactly
// so nearby distinct points and nonfinite input remain subject to existing checks.
inline std::vector<Eigen::Vector2f> removeAdjacentDuplicatePoints(
  const std::vector<Eigen::Vector2f> & points)
{
  std::vector<Eigen::Vector2f> result;
  result.reserve(points.size());
  for (const auto & point : points) {
    if (result.empty() || !point.allFinite() ||
      (point.array() != result.back().array()).any())
    {
      result.push_back(point);
    }
  }
  return result;
}

}  // namespace srm27_nav_smoother::detail

#endif  // REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_
