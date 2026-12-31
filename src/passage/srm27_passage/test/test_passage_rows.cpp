// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "../src/plugins/obstacle_rows.hpp"

namespace
{
using nav2_costmap_2d::Costmap2D;
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;
using srm27_passage::FootprintRows;
using srm27_passage::ObstacleRows;

TEST(PassageRows, PreservesUnknownPolicyAndSeesChangesDuringOneUpdate)
{
  Costmap2D map(73, 21, 0.02, -1.3, 0.2, 0);
  map.setCost(1, 0, NO_INFORMATION);
  map.setCost(34, 0, INSCRIBED_INFLATED_OBSTACLE);
  map.setCost(72, 0, LETHAL_OBSTACLE);
  ObstacleRows observed(map, false);
  EXPECT_EQ(observed.columns(0), std::vector<int>({72}));
  ObstacleRows master(map, true);
  EXPECT_EQ(master.columns(0), std::vector<int>({1, 72}));
  EXPECT_TRUE(master.clear(0, 2, 71));
  EXPECT_FALSE(master.clear(0, 2, 72));
  EXPECT_FALSE(master.clear(0, -1, 0));
  EXPECT_FALSE(master.clear(21, 2, 72));
  master.setCost(34, 0, LETHAL_OBSTACLE);
  EXPECT_FALSE(master.clear(0, 34, 34));
  master.setCost(34, 0, INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_TRUE(master.clear(0, 2, 71));
  master.setCost(1, 0, LETHAL_OBSTACLE);
  EXPECT_FALSE(master.clear(0, 1, 1));
  master.setCost(1, 0, 0);
  EXPECT_TRUE(master.clear(0, 0, 71));
  // 下一帧不得沿用上次的索引。
  map.setCost(55, 0, LETHAL_OBSTACLE);
  EXPECT_FALSE(ObstacleRows(map, true).clear(0, 55, 55));
}

bool cellSweep(
  const Costmap2D & map, int x, int y, const Eigen::Vector2d & axis,
  const Eigen::Vector2d & half_size, double cut)
{
  const double res = map.getResolution();
  const int radius = static_cast<int>(std::ceil(half_size.norm() / res + 0.5));
  for (int dy = -radius; dy <= radius; ++dy) {
    for (int dx = -radius; dx <= radius; ++dx) {
      if (!srm27_passage::intersectsCell(
          {dx * res, dy * res}, axis, half_size, 0.5 * res, Eigen::Vector2d::Zero(), cut))
      {
        continue;
      }
      const int i = x + dx, j = y + dy;
      if (i < 0 || j < 0 || i >= static_cast<int>(map.getSizeInCellsX()) ||
        j >= static_cast<int>(map.getSizeInCellsY()) || map.getCost(i, j) >= LETHAL_OBSTACLE)
      {
        return false;
      }
    }
  }
  return true;
}

TEST(PassageRows, SameAsCellSweepAcrossRotationsCutsEdgesAndRollingOrigins)
{
  const Eigen::Vector2d half_size(0.390359, 0.364493);
  for (double res : {0.02, 0.05}) {
    Costmap2D map(97, 81, res, -1.731, 0.45, 0);
    map.setCost(32, 25, LETHAL_OBSTACLE);
    map.setCost(15, 63, NO_INFORMATION);
    map.setCost(57, 48, INSCRIBED_INFLATED_OBSTACLE);
    for (double angle : {0.0, 0.037, 0.785398, -1.5, 3.141593}) {
      map.updateOrigin(map.getOriginX() + 1.1 * res, map.getOriginY() - 1.1 * res);
      const Eigen::Vector2d axis(std::cos(angle), std::sin(angle));
      for (double cut : {0.0, 0.113}) {
        ObstacleRows obstacles(map, true);
        FootprintRows footprint(axis, half_size, res, cut);
        for (int y = 0; y < 81; y += 2) {
          for (int x = 0; x < 97; x += 2) {
            ASSERT_EQ(
              footprint.clear(obstacles, x, y), cellSweep(map, x, y, axis, half_size, cut))
              << "center " << x << "," << y << " angle " << angle << " cut " << cut;
          }
        }
      }
    }
  }
}
}  // namespace
