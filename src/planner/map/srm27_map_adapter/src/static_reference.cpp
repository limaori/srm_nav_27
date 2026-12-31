// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#include "srm27_map_adapter/static_reference.hpp"

#include <algorithm>
#include <limits>
#include <utility>

#include "srm27_map_core/esdf_2d.hpp"
#include "srm27_map_core/occupancy_geometry.hpp"

namespace srm27_map_adapter
{
StaticReference::Grid StaticReference::build(const Map & map, double clearance)
{
  using srm27_map_core::CellState;
  using srm27_map_core::GridSnapshot;
  const auto & info = map.info;
  const auto & origin = info.origin.position;
  const auto & q = info.origin.orientation;
  if (
    map.header.frame_id != "map" || !std::isfinite(clearance) || clearance <= 0.0 || !info.width ||
    !info.height || info.width > std::numeric_limits<int>::max() / info.height ||
    map.data.size() != static_cast<std::size_t>(info.width) * info.height ||
    !(std::abs(q.x) + std::abs(q.y) + std::abs(q.z) + std::abs(std::abs(q.w) - 1.0) < 1e-6)) {
    return {};
  }
  // Only positively known free space is admissible. Pad the map edge, too.
  std::vector<CellState> cells(map.data.size(), CellState::kOccupied);
  for (std::size_t i = 0; i < cells.size(); ++i) {
    if (map.data[i] == 0) {
      cells[i] = CellState::kFree;
    }
  }
  auto grid = std::make_shared<GridSnapshot>();
  const double stamp = map.header.stamp.sec + 1e-9 * map.header.stamp.nanosec;
  if (!grid->reset(origin.x, origin.y, info.resolution, info.width, info.height, cells, 1, stamp)) {
    return {};
  }
  srm27_map_core::Esdf2D esdf;
  if (!esdf.build(*grid)) {
    return {};
  }
  for (int y = 0; y < grid->sizeY(); ++y) {
    for (int x = 0; x < grid->sizeX(); ++x) {
      const int edge = std::min({x, y, grid->sizeX() - 1 - x, grid->sizeY() - 1 - y});
      if (edge * grid->resolution() < clearance || esdf.cellDistance(x, y) < clearance) {
        cells[y * grid->sizeX() + x] = CellState::kOccupied;
      }
    }
  }
  if (!grid->reset(
        origin.x, origin.y, info.resolution, info.width, info.height, std::move(cells), 1, stamp)) {
    return {};
  }
  return grid;
}

StaticReference::Grid StaticReference::covering(
  const std::string & frame, const std::vector<Eigen::Vector2f> & path) const
{
  if (frame != "map" || !grid_) {
    return {};
  }
  auto grid = std::atomic_load(grid_.get());
  return grid && srm27_map_core::pathIsFree(*grid, path) ? grid : Grid{};
}
}  // namespace srm27_map_adapter
