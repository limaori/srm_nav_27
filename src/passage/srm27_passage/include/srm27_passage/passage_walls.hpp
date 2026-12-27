// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <optional>

#include <Eigen/Core>

namespace srm27_passage
{

struct SideWalls
{
  double shift;
  double width;
  double heading_offset;
};

struct WallSection
{
  std::optional<SideWalls> pair;
  std::array<std::optional<double>, 2> face;
};

template<typename Grid>
WallSection detectSideWalls(
  const Grid & grid, const Eigen::Vector2d & center,
  const Eigen::Vector2d & axis, double half_width, double half_body,
  double registration_range, unsigned char occupied, double section_offset,
  const std::function<const std::array<double, 4> *(unsigned int, unsigned int)> & bounds = {})
{
  const Eigen::Vector2d normal(-axis.y(), axis.x());
  const double step = grid.getResolution() * 0.5;
  std::array<double, 3> shifts{}, widths{}, sections{};
  std::array<std::array<double, 3>, 2> ranges{};
  std::array<std::size_t, 2> returns{};
  std::size_t count = 0;
  for (double along : {-section_offset, 0.0, section_offset}) {
    std::array<double, 2> walls{};
    for (int side : {-1, 1}) {
      for (double distance = step; distance <= half_width + registration_range + 0.10;
           distance += step) {
        const Eigen::Vector2d point = center + along * axis + side * distance * normal;
        unsigned int i, j;
        if (!grid.worldToMap(point.x(), point.y(), i, j)) {
          break;
        }
        if (grid.getCost(i, j) == occupied) {
          double x, y;
          grid.mapToWorld(i, j, x, y);
          const double cell_extent = 0.5 * grid.getResolution() * normal.cwiseAbs().sum();
          const auto k = side > 0 ? 1 : 0;
          walls[k] = side * normal.dot(Eigen::Vector2d(x, y) - center) - cell_extent;
          // 栅格内边缘有最多一格量化偏差。配准使用实际标障点的保守内边界，
          // 避免一侧先验与实时栅格错开后把中线推向另一侧墙。
          const auto * points = bounds ? bounds(i, j) : nullptr;
          if (points) {
            const Eigen::Vector2d outward = side * normal;
            const Eigen::Vector2d nearest(
              (*points)[outward.x() >= 0.0 ? 0 : 2],
              (*points)[outward.y() >= 0.0 ? 1 : 3]);
            walls[k] = outward.dot(nearest - center);
          }
          ranges[k][returns[k]++] = walls[k];
          break;
        }
      }
    }
    if (
      std::min(walls[0], walls[1]) >= half_body - registration_range &&
      walls[0] + walls[1] >= 2.0 * half_body + step &&
      walls[0] + walls[1] <= 2.0 * (half_width + 0.10)) {
      shifts[count] = 0.5 * (walls[1] - walls[0]);
      sections[count] = along;
      widths[count++] = walls[0] + walls[1];
    }
  }
  WallSection section;
  const double cell_tolerance = grid.getResolution() + 1e-6;
  for (std::size_t side = 0; side < ranges.size(); ++side) {
    if (returns[side] < 2) {
      continue;
    }
    const auto & samples = ranges[side];
    const auto bounds = std::minmax_element(samples.begin(), samples.begin() + returns[side]);
    if (
      *bounds.first >= half_body - registration_range &&
      *bounds.second <= half_width + registration_range &&
      *bounds.second - *bounds.first <= cell_tolerance) {
      section.face[side] = 0.5 * (*bounds.first + *bounds.second);
    }
  }
  if (count < 2) {
    return section;
  }
  const auto shifts_bounds = std::minmax_element(shifts.begin(), shifts.begin() + count);
  const auto widths_bounds = std::minmax_element(widths.begin(), widths.begin() + count);
  if (
    *shifts_bounds.second - *shifts_bounds.first > cell_tolerance ||
    *widths_bounds.second - *widths_bounds.first > 2.0 * cell_tolerance) {
    return section;
  }
  section.pair = SideWalls{
    0.5 * (*shifts_bounds.first + *shifts_bounds.second),
    0.5 * (*widths_bounds.first + *widths_bounds.second),
    std::atan2(shifts[count - 1] - shifts[0], sections[count - 1] - sections[0])};
  return section;
}

struct WallMatch
{
  double observed_shift;
  double prior_shift;
  bool single_wall;
  int observed_side;
  double heading_offset;
};

inline std::optional<WallMatch> matchSideWalls(
  const WallSection & prior, const WallSection & live, double width_tolerance,
  double registration_range)
{
  if (
    prior.pair && live.pair && std::abs(live.pair->width - prior.pair->width) <= width_tolerance &&
    std::abs(live.pair->shift - prior.pair->shift) <= registration_range) {
    return WallMatch{
      live.pair->shift, prior.pair->shift, false, 0,
      live.pair->heading_offset - prior.pair->heading_offset};
  }
  const bool left = prior.face[1] && live.face[1];
  const bool right = prior.face[0] && live.face[0];
  if (left == right) {
    return std::nullopt;
  }
  // 只有一侧被共同观测时，没有宽度一致性校验，容易误配到入口坡坎或相邻通道壁面；
  // 限制单侧配准的最大偏移（不超过 0.06 m 且不超过 0.6 * width_tolerance），
  // 大偏移必须等两侧壁面同时进入视野形成宽度自洽的双侧配准后才采信。
  const std::size_t index = left ? 1 : 0;
  const double shift = (left ? 1.0 : -1.0) * (*live.face[index] - *prior.face[index]);
  const double single_limit = std::min({registration_range, 0.6 * width_tolerance, 0.06});
  if (std::abs(shift) > single_limit) {
    return std::nullopt;
  }
  return WallMatch{shift, 0.0, true, left ? 1 : -1, 0.0};
}

}  // namespace srm27_passage
