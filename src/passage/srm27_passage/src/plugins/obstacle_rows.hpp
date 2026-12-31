// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "srm27_passage/passage.hpp"

namespace srm27_passage
{

// 仅在本次 updateCosts 持有地图锁时使用。每行首次访问时索引阻塞列，
// 不在滚动窗口、传感器更新或坐标变换之间复用任何占用信息。
class ObstacleRows
{
public:
  ObstacleRows(nav2_costmap_2d::Costmap2D & grid, bool unknown_blocks)
  : grid_(grid), width_(grid.getSizeInCellsX()), height_(grid.getSizeInCellsY()),
    unknown_blocks_(unknown_blocks), rows_(height_) {}

  const nav2_costmap_2d::Costmap2D & grid() const {return grid_;}

  const std::vector<int> & columns(int y)
  {
    auto & row = rows_[y];
    if (!row.ready) {
      const auto * cost = grid_.getCharMap() + static_cast<std::size_t>(y) * width_;
      row.cols.clear();
      for (int x = 0; x < width_; ++x) {
        if (blocked(cost[x])) {
          row.cols.push_back(x);
        }
      }
      row.ready = true;
    }
    return row.cols;
  }

  // 主图原地更新。封路或解除墙体误标时，后面的候选中心必须看到新值。
  void setCost(int x, int y, unsigned char cost)
  {
    if (rows_[y].ready && blocked(grid_.getCost(x, y)) != blocked(cost)) {
      rows_[y].ready = false;
    }
    grid_.setCost(x, y, cost);
  }

  bool clear(int y, int left, int right)
  {
    if (y < 0 || y >= height_ || left < 0 || right >= width_) {
      return false;
    }
    const auto & cols = columns(y);
    auto first = std::lower_bound(cols.begin(), cols.end(), left);
    return first == cols.end() || *first > right;
  }

private:
  bool blocked(unsigned char cost) const
  {
    return cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
           (unknown_blocks_ && cost == nav2_costmap_2d::NO_INFORMATION);
  }

  struct Row
  {
    std::vector<int> cols;
    bool ready{false};
  };
  nav2_costmap_2d::Costmap2D & grid_;
  int width_, height_;
  bool unknown_blocks_;
  std::vector<Row> rows_;
};

// 主图上的候选车心恰在格心。同一条通道的相对足迹固定，逐格求交只需做一次。
// 静态层、观测层可能有亚栅格位移，仍分别在实际坐标上求交。
class FootprintRows
{
public:
  FootprintRows(
    const Eigen::Vector2d & axis, const Eigen::Vector2d & half_size, double resolution,
    double corner_cut)
  {
    const int cells = static_cast<int>(std::ceil(half_size.norm() / resolution + 0.5));
    for (int dy = -cells; dy <= cells; ++dy) {
      for (int dx = -cells; dx <= cells; ++dx) {
        if (!intersectsCell(
            Eigen::Vector2d(dx * resolution, dy * resolution), axis, half_size,
            resolution * 0.5, Eigen::Vector2d::Zero(), corner_cut))
        {
          continue;
        }
        if (spans_.empty() || spans_.back().dy != dy || spans_.back().right + 1 != dx) {
          spans_.push_back({dy, dx, dx});
        } else {
          spans_.back().right = dx;
        }
      }
    }
  }

  bool clear(ObstacleRows & obstacles, int x, int y) const
  {
    for (const auto & span : spans_) {
      if (!obstacles.clear(y + span.dy, x + span.left, x + span.right)) {
        return false;
      }
    }
    return true;
  }

private:
  struct Span {int dy, left, right;};
  std::vector<Span> spans_;
};

}  // namespace srm27_passage
