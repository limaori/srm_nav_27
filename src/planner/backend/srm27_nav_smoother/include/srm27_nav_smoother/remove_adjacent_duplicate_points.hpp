// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#ifndef SRM27_NAV_SMOOTHER__REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_
#define SRM27_NAV_SMOOTHER__REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_

#include <Eigen/Core>
#include <vector>

namespace srm27_nav_smoother::detail
{

// A zero-length segment receives zero time in MinimumSnap and invalidates the
// whole QP. Remove only exact adjacent duplicates so meaningful close points
// and non-finite values remain visible to the solver's validation.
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

#endif  // SRM27_NAV_SMOOTHER__REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_
