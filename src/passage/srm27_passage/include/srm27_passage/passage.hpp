// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>

namespace srm27_passage
{

struct Passage
{
  Eigen::Vector2d origin;
  Eigen::Vector2d axis;
  double length;
  double half_width;
  double wall_begin;
  double wall_end;
  double portal_begin;
  double portal_end;

  Eigen::Vector2d normal() const {return {-axis.y(), axis.x()};}

  Eigen::Vector2d project(const Eigen::Vector2d & point) const
  {
    const Eigen::Vector2d offset = point - origin;
    return {axis.dot(offset), normal().dot(offset)};
  }

  Eigen::Vector2d point(double along, double lateral = 0.0) const
  {
    return origin + along * axis + lateral * normal();
  }

  bool contains(const Eigen::Vector2d & position, double end_padding = 0.0) const
  {
    const auto sl = project(position);
    return sl.x() >= -end_padding && sl.x() <= length + end_padding &&
           std::abs(sl.y()) <= half_width;
  }

  bool overlaps(const Eigen::Vector2d & position, double half_length) const
  {
    const auto sl = project(position);
    return sl.x() >= wall_begin - half_length && sl.x() <= wall_end + half_length &&
           std::abs(sl.y()) <= half_width;
  }

  // 严格判断车体包络是否与门洞横梁区间重合（用于机械安全硬锁：禁抬头、禁陀螺）。
  bool overlapsPortal(const Eigen::Vector2d & position, double half_length) const
  {
    const auto sl = project(position);
    return sl.x() >= portal_begin - half_length && sl.x() <= portal_end + half_length &&
           std::abs(sl.y()) <= half_width + 0.08;
  }
};

// 每行给出地图系起点、终点、处理半宽，以及沿轴的侧壁和门洞截面区间。
inline std::vector<Passage> parsePassages(const std::vector<double> & values)
{
  constexpr std::size_t stride = 9;
  if (values.size() % stride != 0 ||
    !std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);}))
  {
    throw std::invalid_argument("通道几何需要由有限实数组成的九列记录");
  }
  std::vector<Passage> passages;
  for (std::size_t i = 0; i < values.size(); i += stride) {
    const Eigen::Vector2d start(values[i], values[i + 1]), end(values[i + 2], values[i + 3]);
    const Eigen::Vector2d delta = end - start;
    const double length = delta.norm();
    const double width = values[i + 4];
    const double wall_begin = values[i + 5], wall_end = values[i + 6];
    const double portal_begin = values[i + 7], portal_end = values[i + 8];
    if (!std::isfinite(length) || length < 0.1 || width <= 0.0 ||
      wall_begin > portal_begin || portal_end > wall_end ||
      portal_begin < 0.0 || portal_end > length || portal_end <= portal_begin)
    {
      throw std::invalid_argument("通道中心线、侧壁范围或门洞截面无效");
    }
    passages.push_back({
      start, delta / length, length, width, wall_begin, wall_end, portal_begin, portal_end});
  }
  return passages;
}

// 栅格与车体轴向扫掠求交。标定切角时再检验两条车体对角分离轴。
inline bool intersectsCell(
  const Eigen::Vector2d & offset, const Eigen::Vector2d & axis,
  const Eigen::Vector2d & half_size, double half_cell,
  const Eigen::Vector2d & half_displacement = Eigen::Vector2d::Zero(), double corner_cut = 0.0)
{
  const Eigen::Vector2d normal(-axis.y(), axis.x());
  const Eigen::Vector2d extent = axis.cwiseAbs() * half_size.x() +
    normal.cwiseAbs() * half_size.y() + half_displacement.cwiseAbs();
  const double cell_extent = half_cell * axis.cwiseAbs().sum();
  const bool rectangle_matches = std::abs(offset.x()) <= extent.x() + half_cell &&
         std::abs(offset.y()) <= extent.y() + half_cell &&
         std::abs(axis.dot(offset)) <= half_size.x() + cell_extent +
         std::abs(axis.dot(half_displacement)) &&
         std::abs(normal.dot(offset)) <= half_size.y() + cell_extent +
         std::abs(normal.dot(half_displacement));
  if (!rectangle_matches) {
    return false;
  }
  // 斜向平移的扫掠多边形还含一对沿行进方向的边。其法向是独立的
  // 分离轴，能区分车尾已离开的墙角和仍会碰到的前方障碍。
  if (half_displacement.squaredNorm() > 1e-16) {
    const Eigen::Vector2d across(-half_displacement.y(), half_displacement.x());
    const double x = std::abs(across.dot(axis)), y = std::abs(across.dot(normal));
    const double support = x * half_size.x() + y * half_size.y() -
      corner_cut * std::min(x, y) + half_cell * across.cwiseAbs().sum();
    if (std::abs(across.dot(offset)) > support + 1e-12) {
      return false;
    }
  }
  if (corner_cut <= 0.0) {
    return true;
  }
  for (int sign : {-1, 1}) {
    const Eigen::Vector2d diagonal = axis + sign * normal;
    const double diag_extent = half_size.sum() - corner_cut +
      half_cell * diagonal.cwiseAbs().sum() + std::abs(diagonal.dot(half_displacement));
    if (std::abs(diagonal.dot(offset)) > diag_extent) {
      return false;
    }
  }
  return true;
}

}  // namespace srm27_passage
