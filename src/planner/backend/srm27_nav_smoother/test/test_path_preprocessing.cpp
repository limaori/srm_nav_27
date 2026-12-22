// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "srm27_map_core/occupancy_geometry.hpp"
#include "srm27_map_adapter/costmap_adapter.hpp"
#include "srm27_nav_smoother/path_preprocessing.hpp"

namespace
{
srm27_map_core::GridSnapshot makeMap(bool obstacle = false)
{
  using srm27_map_core::CellState;
  std::vector<CellState> cells(10000, CellState::kFree);
  if (obstacle) {
    cells[50 * 100 + 50] = CellState::kOccupied;
  }
  srm27_map_core::GridSnapshot map;
  EXPECT_TRUE(map.reset(0, 0, 0.01, 100, 100, std::move(cells), 1, 0.0));
  return map;
}
}  // namespace

TEST(SmoothingPathInput, ClearanceMapIncludesLethalCostsWithoutDoubleInflation)
{
  using srm27_map_core::CellState;
  nav2_costmap_2d::Costmap2D costmap(100, 100, .01, 0, 0, 0);
  costmap.setCost(50, 50, 254);
  costmap.setCost(49, 50, 253);
  costmap.setCost(80, 80, 255);
  srm27_map_core::GridSnapshot raw, occupancy, padded;
  srm27_map_adapter::CostmapConfig config;
  config.occupied_cost_threshold = srm27_nav_smoother::kSmoothingRawObstacleThreshold;
  ASSERT_TRUE(srm27_map_adapter::makeGridSnapshot(&costmap, config, 10, raw));
  EXPECT_EQ(raw.cell(50, 50), CellState::kOccupied);
  EXPECT_EQ(raw.cell(49, 50), CellState::kFree);
  EXPECT_EQ(raw.cell(80, 80), CellState::kUnknown);
  config.occupied_cost_threshold = 252;
  ASSERT_TRUE(srm27_map_adapter::makeGridSnapshot(&costmap, config, 10, occupancy));
  ASSERT_TRUE(srm27_nav_smoother::buildSmoothingClearanceMap(
      raw, occupancy, .08, true, padded));
  EXPECT_EQ(padded.cell(43, 50), CellState::kOccupied);
  EXPECT_EQ(padded.cell(41, 50), CellState::kFree);
  EXPECT_EQ(padded.cell(80, 79), CellState::kOccupied);
  EXPECT_EQ(raw.cell(43, 50), CellState::kFree);
  EXPECT_FALSE(srm27_nav_smoother::buildSmoothingClearanceMap(
      raw, occupancy, -.1, true, padded));
}

TEST(SmoothingPathInput, RemovesStaircaseNoiseAndBoundsSegmentLength)
{
  std::vector<Eigen::Vector2f> input;
  for (int i = 10; i < 90; ++i) {
    input.emplace_back(i * 0.01f, 0.4f + (i % 2) * 0.005f);
  }
  const auto result = srm27_nav_smoother::prepareSmoothingPath(input, makeMap(), true, 0.01, 0.2);
  ASSERT_GT(result.size(), 2u);
  EXPECT_LT(result.size(), 8u);
  EXPECT_TRUE(result.front().isApprox(input.front()));
  EXPECT_TRUE(result.back().isApprox(input.back()));
  for (std::size_t i = 1; i < result.size(); ++i) {
    EXPECT_LE((result[i] - result[i - 1]).norm(), 0.200001);
  }
}

TEST(SmoothingPathInput, NeverShortcutsAnOccupiedCell)
{
  const auto map = makeMap(true);
  const std::vector<Eigen::Vector2f> input{{0.3f, 0.5f}, {0.5f, 0.6f}, {0.7f, 0.5f}};
  ASSERT_FALSE(srm27_map_core::segmentIsFree(map, input.front(), input.back()));
  const auto result = srm27_nav_smoother::prepareSmoothingPath(input, map, true, 0.2, 0.0);
  EXPECT_EQ(result.size(), 3u);
  EXPECT_TRUE(srm27_map_core::pathIsFree(map, result));
}

TEST(SmoothingPathInput, DisabledSpacingPreservesDistinctPoints)
{
  const std::vector<Eigen::Vector2f> input{{0.1f, 0.1f}, {0.1f, 0.1f}, {0.2f, 0.1f}};
  const auto result = srm27_nav_smoother::prepareSmoothingPath(input, makeMap(), true, 0.0, 0.0);
  EXPECT_EQ(result.size(), 2u);
}

TEST(SmoothingPathInput, RejectsNonfiniteCoordinates)
{
  const std::vector<Eigen::Vector2f> input{
    {0.1f, 0.1f}, {std::numeric_limits<float>::infinity(), 0.5f}, {0.2f, 0.1f}};
  EXPECT_TRUE(srm27_nav_smoother::prepareSmoothingPath(input, makeMap(), true, 0.01, 0.2).empty());
}
