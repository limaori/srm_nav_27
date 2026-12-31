// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#ifndef SRM27_NAV_SMOOTHER__REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_
#define SRM27_NAV_SMOOTHER__REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_

#include <Eigen/Core>
#include <cstddef>
#include <vector>

namespace srm27_nav_smoother::detail
{

// A zero-length segment receives zero time in MinimumSnap and invalidates the
// whole QP. Remove only exact adjacent duplicates so meaningful close points
// and non-finite values remain visible to the solver's validation.
inline std::vector<Eigen::Vector2f> removeAdjacentDuplicatePoints(
  const std::vector<Eigen::Vector2f> & points,
  std::vector<std::size_t> * joins = nullptr)
{
  std::vector<Eigen::Vector2f> result;
  result.reserve(points.size());
  if (joins) {
    joins->clear();
  }
  for (const auto & point : points) {
    if (result.empty() || !point.allFinite() ||
      (point.array() != result.back().array()).any())
    {
      result.push_back(point);
    } else if (joins && result.size() > 1 && (joins->empty() || joins->back() != result.size() - 1)) {
      // ComputePathThroughPoses concatenates the end and start of adjacent
      // legs. Keep one constraint even if a join occurs more than twice.
      joins->push_back(result.size() - 1);
    }
  }
  if (joins && !joins->empty() && joins->back() + 1 == result.size()) {
    joins->pop_back();  // The solver already fixes the final pose.
  }
  return result;
}

}  // namespace srm27_nav_smoother::detail

#endif  // SRM27_NAV_SMOOTHER__REMOVE_ADJACENT_DUPLICATE_POINTS_HPP_
