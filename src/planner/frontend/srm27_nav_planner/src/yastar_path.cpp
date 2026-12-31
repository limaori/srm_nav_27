// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#include "srm27_nav_planner/yastar_path.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srm27_map_core/esdf_2d.hpp"
#include "srm27_map_core/occupancy_geometry.hpp"

namespace srm27_nav_planner
{
namespace
{

Eigen::Vector2d gridPoint(
  const srm27_map_core::GridSnapshot & map, const Eigen::Vector2f & point)
{
  return (point.cast<double>() -
         Eigen::Vector2d(map.originX(), map.originY())) / map.resolution();
}

}  // namespace

bool isPassageDetour(
  const srm27_passage::Passage & lane, const std::vector<Eigen::Vector2f> & path)
{
  if (path.size() < 2) {
    return false;
  }
  auto a = lane.project(path.front().cast<double>());
  const auto goal = lane.project(path.back().cast<double>());
  // Preserve intentional crossings and recovery from within the portal.
  if (!(std::max(a.x(), goal.x()) < lane.portal_begin ||
    std::min(a.x(), goal.x()) > lane.portal_end))
  {
    return false;
  }
  const double mid = 0.5 * (lane.portal_begin + lane.portal_end);
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto b = lane.project(path[i].cast<double>());
    if ((a.x() < mid) != (b.x() < mid)) {
      const double u = (mid - a.x()) / (b.x() - a.x());
      if (std::abs(a.y() + u * (b.y() - a.y())) <= lane.half_width) {
        return true;
      }
    }
    a = b;
  }
  return false;
}

float yastarObstaclePenalty(float distance, float influence_radius)
{
  return std::isfinite(distance) && distance >= 0.0f && distance < influence_radius
    ? 0.5f / (0.1f + distance) : 0.0f;
}

bool buildClearanceSearchGrid(
  const srm27_map_core::GridSnapshot & raw,
  const srm27_map_core::GridSnapshot & occupancy, double minimum_clearance,
  bool unknown_is_obstacle, srm27_map_core::GridSnapshot & result)
{
  if (!raw.valid() || !occupancy.valid() || !std::isfinite(minimum_clearance) ||
    minimum_clearance < 0.0 || raw.sizeX() != occupancy.sizeX() ||
    raw.sizeY() != occupancy.sizeY() || raw.resolution() != occupancy.resolution() ||
    raw.originX() != occupancy.originX() || raw.originY() != occupancy.originY())
  {
    return false;
  }
  if (minimum_clearance == 0.0) {
    result = occupancy;
    return true;
  }
  srm27_map_core::Esdf2D esdf;
  srm27_map_core::Esdf2D::Config config;
  config.unknown_is_seed = unknown_is_obstacle;
  if (!esdf.build(raw, config)) {
    return false;
  }
  std::vector<srm27_map_core::CellState> cells;
  cells.reserve(raw.cellCount());
  // Search vertices are cell centers. ESDF distances already account for the
  // obstacle cell extent. MINCO still validates the complete continuous curve.
  const double required = minimum_clearance;
  for (int y = 0; y < raw.sizeY(); ++y) {
    for (int x = 0; x < raw.sizeX(); ++x) {
      auto cell = occupancy.cell(x, y);
      if (esdf.cellDistance(x, y) < required) {
        cell = srm27_map_core::CellState::kOccupied;
      }
      cells.push_back(cell);
    }
  }
  return result.reset(
    raw.originX(), raw.originY(), raw.resolution(), raw.sizeX(), raw.sizeY(),
    std::move(cells), occupancy.mapVersion(), occupancy.stamp());
}

std::vector<Eigen::Vector2f> nav2PathFromYastar(
  const srm27_map_core::GridSnapshot & map, const std::vector<Eigen::Vector2f> & raw,
  const Eigen::Vector2f & start, const Eigen::Vector2f & goal, bool unknown_is_obstacle)
{
  if (
    raw.empty() || !srm27_map_core::pointIsFree(map, start, unknown_is_obstacle) ||
    !srm27_map_core::pointIsFree(map, goal, unknown_is_obstacle))
  {
    return {};
  }
  if (raw.size() == 1) {
    const auto a = gridPoint(map, start).cast<int>().eval();
    const auto b = gridPoint(map, goal).cast<int>().eval();
    return a == b ? std::vector<Eigen::Vector2f>{start, goal} : std::vector<Eigen::Vector2f>{};
  }
  auto result = raw;
  for (auto & point : result) {
    point += Eigen::Vector2f::Constant(
      static_cast<float>(0.5 * map.resolution()));
  }
  result.front() = start;
  result.back() = goal;
  return result;
}

}  // namespace srm27_nav_planner
