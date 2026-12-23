// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#include "srm27_nav_smoother/reference_smoothing.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

#include "minimumSnap.hpp"
#include "srm27_map_core/occupancy_geometry.hpp"
#include "srm27_map_core/sfc_grid.hpp"
#include "srm27_nav_smoother/path_preprocessing.hpp"

namespace srm27_nav_smoother
{
namespace
{
using Points = std::vector<Eigen::Vector2f>;

bool followsStraightLine(const Points & points, double tolerance)
{
  const Eigen::Vector2f delta = points.back() - points.front();
  const float squared_length = delta.squaredNorm();
  if (squared_length < 1.0e-8f) {
    return false;
  }
  float previous = 0.0f;
  for (const auto & point : points) {
    const float alpha = (point - points.front()).dot(delta) / squared_length;
    if (alpha < previous - 1.0e-5f || alpha < -1.0e-5f || alpha > 1.00001f ||
      (point - points.front() - alpha * delta).norm() > tolerance)
    {
      return false;
    }
    previous = alpha;
  }
  return true;
}

// Equal arc-length spacing removes the clusters produced by sampling time near
// zero endpoint velocity. Validate the new chords before publishing them.
Points spacedPath(
  const Points & source, const srm27_map_core::GridSnapshot & map,
  const ReferenceSmoothingOptions & options)
{
  Points points;
  for (const auto & point : source) {
    if (points.empty() || (point - points.back()).norm() > 1.0e-5f) {
      points.push_back(point);
    }
  }
  if (points.size() < 2) {
    return {};
  }
  std::vector<double> lengths{0.0};
  for (std::size_t i = 1; i < points.size(); ++i) {
    lengths.push_back(lengths.back() + (points[i] - points[i - 1]).norm());
  }
  const int count = std::max(1, static_cast<int>(std::ceil(lengths.back() / options.output_spacing)));
  Points output{points.front()};
  std::size_t segment = 1;
  for (int i = 1; i < count; ++i) {
    const double distance = lengths.back() * static_cast<double>(i) / count;
    while (segment + 1 < points.size() && lengths[segment] < distance) {
      ++segment;
    }
    const float alpha = static_cast<float>(
      (distance - lengths[segment - 1]) / (lengths[segment] - lengths[segment - 1]));
    output.push_back(points[segment - 1] + alpha * (points[segment] - points[segment - 1]));
  }
  output.push_back(points.back());
  if (srm27_map_core::pathIsFree(map, output, options.unknown_is_obstacle)) {
    return output;
  }
  // Preserve all vertices when uniform spacing would cut an obstacle corner.
  return prepareSmoothingPath(points, map, options.unknown_is_obstacle, 0.0, options.output_spacing);
}

bool withinReference(const Points & path, const Points & reference, double limit)
{
  for (const auto & point : path) {
    float nearest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 1; i < reference.size(); ++i) {
      const Eigen::Vector2f delta = reference[i] - reference[i - 1];
      const float alpha = std::clamp(
        (point - reference[i - 1]).dot(delta) / delta.squaredNorm(), 0.0f, 1.0f);
      nearest = std::min(nearest, (point - reference[i - 1] - alpha * delta).norm());
    }
    if (nearest > limit + 1.0e-5) {
      return false;
    }
  }
  return true;
}
}  // namespace

ReferenceSmoothingResult smoothReferencePath(
  const Points & input, const srm27_map_core::GridSnapshot & map,
  const ReferenceSmoothingOptions & options, double max_time)
{
  ReferenceSmoothingResult output;
  if (!map.valid() || !std::isfinite(max_time) || max_time <= 0.0 ||
    !std::isfinite(options.output_spacing) || options.output_spacing <= 0.0 ||
    !std::isfinite(options.max_path_deviation) || options.max_path_deviation <= 0.0)
  {
    output.reason = "invalid smoothing options or map";
    return output;
  }
  const Points original = prepareSmoothingPath(input, map, options.unknown_is_obstacle, 0.0, 0.0);
  if (original.size() < 2) {
    output.reason = "fewer than two distinct finite input points";
    return output;
  }
  const Points points = prepareSmoothingPath(
    original, map, options.unknown_is_obstacle,
    options.simplify_tolerance, options.max_segment_length);

  if (followsStraightLine(original, options.straight_tolerance) &&
    srm27_map_core::segmentIsFree(map, original.front(), original.back(), options.unknown_is_obstacle))
  {
    output.path = spacedPath({original.front(), original.back()}, map, options);
    output.success = true;
    output.straight = true;
    output.reason = "collision-free straight reference";
    return output;
  }

  const auto grid = srm27_map_core::makeSfcGrid(map, options.unknown_is_obstacle);
  MinimumSnap::Map eigen_map(grid.size_y, grid.size_x);
  std::memcpy(eigen_map.data(), grid.data.data(), grid.data.size());
  MinimumSnap smoother;
  smoother.setMap(eigen_map, grid.resolution, grid.origin_x, grid.origin_y);
  smoother.setOrder(options.order);
  smoother.setMaxDx(options.max_dx);
  smoother.setStrictCollision(options.strict_collision);
  smoother.setTL(max_time);
  const float range = std::clamp(options.max_corridor_range, 0.0f, 1.0e6f);
  if (range > 0.0f) {
    const auto free = smoother.getSfc().getCorridor(points, range, options.corridor_shrink);
    output.free_space_boxes.assign(free.corridor.begin(), free.corridor.end());
  }

  MinimumSnap::SolveInput solve_input;
  solve_input.setPath(points);
  solve_input.setInitVel(Eigen::Vector2f::Zero());
  solve_input.setBackend(options.backend == "path" ? MinimumSnap::Backend::OSQPPath :
    (options.backend == "close" ? MinimumSnap::Backend::Close : MinimumSnap::Backend::OSQPCorridor));
  solve_input.setMaxSpeed(options.max_speed);
  solve_input.setMaxAcc(options.max_acc);
  solve_input.setNormTime(options.norm_time);
  solve_input.setCollisionCheckIter(options.collision_iter);
  solve_input.setMaxCorridorRange(range);
  solve_input.setCorridorShrink(options.corridor_shrink);
  solve_input.setMaxPathDeviation(static_cast<float>(options.max_path_deviation));
  const auto result = smoother.solve(solve_input);
  output.iterations = result.iter;
  output.solve_time = result.time;
  if (result.success && result.path.size() >= 2 &&
    (result.path.front() - original.front()).norm() < 1.0e-4f &&
    (result.path.back() - original.back()).norm() < 1.0e-4f &&
    srm27_map_core::pathIsFree(map, result.path, options.unknown_is_obstacle) &&
    withinReference(result.path, original, options.max_path_deviation))
  {
    output.path = spacedPath(result.path, map, options);
    // Spacing may connect neighboring polynomial samples across a bend.
    if (srm27_map_core::pathIsFree(map, output.path, options.unknown_is_obstacle) &&
      withinReference(output.path, original, options.max_path_deviation))
    {
      output.success = true;
      output.final_boxes.assign(result.corridor.begin(), result.corridor.end());
      output.reason = "validated minimum-snap solution";
      return output;
    }
  }

  // Smoother failure alone must not trigger recovery when a safe route already
  // exists. Never accept an obstructed reference or relax collision clearance.
  if (srm27_map_core::pathIsFree(map, original, options.unknown_is_obstacle)) {
    output.path = spacedPath(original, map, options);
    output.success = srm27_map_core::pathIsFree(map, output.path, options.unknown_is_obstacle);
    output.used_reference = output.success;
    output.reason = "QP rejected, retaining collision-free reference";
  } else {
    output.path.clear();
    output.reason = "no validated smooth solution or collision-free reference";
  }
  return output;
}

}  // namespace srm27_nav_smoother
