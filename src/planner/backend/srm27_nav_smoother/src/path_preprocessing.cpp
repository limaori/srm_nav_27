// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#include "srm27_nav_smoother/path_preprocessing.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

#include "srm27_map_core/occupancy_geometry.hpp"
#include "srm27_map_core/esdf_2d.hpp"

namespace srm27_nav_smoother
{

bool buildSmoothingClearanceMap(
  const srm27_map_core::GridSnapshot & raw,
  const srm27_map_core::GridSnapshot & occupancy, double clearance,
  bool unknown_is_obstacle, srm27_map_core::GridSnapshot & result)
{
  if (!raw.valid() || !occupancy.valid() || !std::isfinite(clearance) || clearance < 0.0 ||
    raw.sizeX() != occupancy.sizeX() || raw.sizeY() != occupancy.sizeY() ||
    raw.resolution() != occupancy.resolution() || raw.originX() != occupancy.originX() ||
    raw.originY() != occupancy.originY())
  {
    return false;
  }
  srm27_map_core::Esdf2D esdf;
  srm27_map_core::Esdf2D::Config config;
  config.unknown_is_seed = unknown_is_obstacle;
  if (!esdf.build(raw, config)) {
    return false;
  }
  std::vector<srm27_map_core::CellState> cells;
  cells.reserve(occupancy.cellCount());
  for (int y = 0; y < occupancy.sizeY(); ++y) {
    for (int x = 0; x < occupancy.sizeX(); ++x) {
      cells.push_back(esdf.cellDistance(x, y) < clearance
        ? srm27_map_core::CellState::kOccupied : occupancy.cell(x, y));
    }
  }
  return result.reset(
    occupancy.originX(), occupancy.originY(), occupancy.resolution(),
    occupancy.sizeX(), occupancy.sizeY(), std::move(cells),
    occupancy.mapVersion(), occupancy.stamp());
}

std::vector<Eigen::Vector2f> prepareSmoothingPath(
  const std::vector<Eigen::Vector2f> & input,
  const srm27_map_core::GridSnapshot & map, bool unknown_is_obstacle,
  double tolerance, double max_segment_length)
{
  std::vector<Eigen::Vector2f> points;
  for (const auto & point : input) {
    if (!point.allFinite()) {
      return {};
    }
    if (points.empty() || (point - points.back()).norm() > 1.0e-4f) {
      points.push_back(point);
    }
  }
  if (points.size() < 2) {
    return points;
  }
  if (tolerance > 0.0 && map.valid()) {
    std::vector<bool> keep(points.size(), false);
    keep.front() = true;
    keep.back() = true;
    std::vector<std::pair<std::size_t, std::size_t>> pending{{0, points.size() - 1}};
    while (!pending.empty()) {
      const auto [first, last] = pending.back();
      pending.pop_back();
      if (last <= first + 1) {
        continue;
      }
      const Eigen::Vector2f chord = points[last] - points[first];
      const float squared_length = chord.squaredNorm();
      float maximum = -1.0f;
      std::size_t split = (first + last) / 2;
      for (std::size_t i = first + 1; i < last; ++i) {
        const float alpha = squared_length > 1.0e-12f
          ? std::clamp((points[i] - points[first]).dot(chord) / squared_length, 0.0f, 1.0f)
          : 0.0f;
        const float distance = (points[i] - points[first] - alpha * chord).norm();
        if (distance > maximum) {
          maximum = distance;
          split = i;
        }
      }
      if (maximum <= tolerance && srm27_map_core::segmentIsFree(
          map, points[first], points[last], unknown_is_obstacle))
      {
        continue;
      }
      keep[split] = true;
      pending.emplace_back(first, split);
      pending.emplace_back(split, last);
    }
    std::vector<Eigen::Vector2f> simplified;
    for (std::size_t i = 0; i < points.size(); ++i) {
      if (keep[i]) {
        simplified.push_back(points[i]);
      }
    }
    points = std::move(simplified);
  }
  if (max_segment_length <= 0.0) {
    return points;
  }
  std::vector<Eigen::Vector2f> output{points.front()};
  for (std::size_t i = 1; i < points.size(); ++i) {
    const Eigen::Vector2f delta = points[i] - points[i - 1];
    const int count = std::max(1, static_cast<int>(std::ceil(delta.norm() / max_segment_length)));
    for (int j = 1; j <= count; ++j) {
      output.push_back(points[i - 1] + delta * (static_cast<float>(j) / count));
    }
  }
  return output;
}

}  // namespace srm27_nav_smoother
