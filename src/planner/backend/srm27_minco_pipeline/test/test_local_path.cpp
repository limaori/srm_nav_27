// Copyright 2026 SRM
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "srm27_minco_pipeline/local_path.hpp"
#include "srm27_map_core/grid_snapshot.hpp"

namespace pipeline = srm27_minco_pipeline;
namespace map = srm27_map_core;

namespace
{
using Point = Eigen::Vector2d;

map::Esdf2D makeMap(double _half_width = 6.0, double _wall_x = 100.0, bool _unknown = false)
{
  const double resolution = 0.05;
  const int size = static_cast<int>(2.0 * _half_width / resolution);
  std::vector<map::CellState> cells(size * size, map::CellState::kFree);
  for (int y = 0; y < size; ++y) {
    for (int x = 0; x < size; ++x) {
      if (-_half_width + (x + 0.5) * resolution >= _wall_x) {
        cells[y * size + x] = _unknown ? map::CellState::kUnknown : map::CellState::kOccupied;
      }
    }
  }
  map::GridSnapshot grid;
  EXPECT_TRUE(grid.reset(-_half_width, -_half_width, resolution, size, size, cells, 1, 100.0));
  map::Esdf2D esdf;
  EXPECT_TRUE(esdf.build(grid));
  return esdf;
}

pipeline::LocalPathConfig config()
{
  pipeline::LocalPathConfig result;
  result.terminal_speed = 0.8;
  return result;
}
}  // namespace

TEST(LocalPathTest, CroppedMapPreservesCellsAndUpcomingCorner)
{
  std::vector<map::CellState> cells(10000, map::CellState::kFree);
  cells[55 * 100 + 55] = map::CellState::kOccupied;
  cells[56 * 100 + 55] = map::CellState::kUnknown;
  map::GridSnapshot full, cropped;
  ASSERT_TRUE(full.reset(-5, -5, .1, 100, 100, cells, 7, 42.0));
  ASSERT_TRUE(pipeline::cropPlanningSnapshot(
      full, {Point(-4, 0), Point(1, 0), Point(1, 4)}, Point(0, 0), 2.0, .8, cropped));
  EXPECT_LT(cropped.cellCount(), full.cellCount() / 4);
  EXPECT_EQ(cropped.mapVersion(), 7u);
  EXPECT_DOUBLE_EQ(cropped.stamp(), 42.0);
  EXPECT_EQ(cropped.cellAt(.55, .55), map::CellState::kOccupied);
  EXPECT_EQ(cropped.cellAt(.55, .65), map::CellState::kUnknown);
  EXPECT_EQ(cropped.cellAt(1.0, 1.0), map::CellState::kFree);
  EXPECT_EQ(cropped.cellAt(1.0, 3.0), map::CellState::kUnknown);
  for (int y = 0; y < cropped.sizeY(); ++y) {
    for (int x = 0; x < cropped.sizeX(); ++x) {
      double wx, wy;
      cropped.cellToWorld(x, y, wx, wy);
      EXPECT_EQ(cropped.cell(x, y), full.cellAt(wx, wy));
    }
  }
  EXPECT_FALSE(pipeline::cropPlanningSnapshot(
      full, {Point(0, 0), Point(1, 0)}, Point(0, 0), 2.0, -1.0, cropped));
}

TEST(LocalPathTest, ProjectsOntoSegmentWithoutSkippingUpcomingCorner)
{
  auto settings = config();
  settings.horizon = 1.0;
  const auto result = pipeline::extractLocalPath(
    {Point(0, 0), Point(1, 0), Point(1, 2)}, Point(0.8, 0), makeMap(), settings, true);
  ASSERT_EQ(result.points.size(), 3u);
  EXPECT_TRUE(result.points[1].isApprox(Point(1, 0)));
  EXPECT_TRUE(result.points.back().isApprox(Point(1, 0.8)));
  EXPECT_EQ(result.end, pipeline::LocalPathEnd::kHorizon);
}

TEST(LocalPathTest, ClearHorizonRetainsCruiseSpeed)
{
  const auto result = pipeline::extractLocalPath(
    {Point(0, 0), Point(5, 0)}, Point(0, 0), makeMap(), config(), true);
  EXPECT_EQ(result.end, pipeline::LocalPathEnd::kHorizon);
  ASSERT_GE(result.points.size(), 2u);
  EXPECT_NEAR(result.points.back().x(), 3.0, 1.0e-9);
  EXPECT_DOUBLE_EQ(result.terminal_speed, 0.8);
}

TEST(LocalPathTest, RecoveryDirectionKeepsUpcomingCorner)
{
  const std::vector<Point> path{Point(0, 0), Point(1, 0), Point(1, 1)};
  const auto before = pipeline::forwardPathDirection(path, Point(.4, 0));
  EXPECT_NEAR(before.x(), 1, 1e-9);
  EXPECT_NEAR(before.y(), 0, 1e-9);
  const auto corner = pipeline::forwardPathDirection(path, Point(1, 0));
  EXPECT_NEAR(corner.x(), 0, 1e-9);
  EXPECT_NEAR(corner.y(), 1, 1e-9);
  EXPECT_TRUE(pipeline::forwardPathDirection({}, Point(0, 0)).isZero());
  EXPECT_TRUE(pipeline::forwardPathDirection(path, Point(1, 1)).isZero());
}

TEST(LocalPathTest, FinalGoalAndNonGoalPathEndStop)
{
  for (bool is_goal : {false, true}) {
    const auto result = pipeline::extractLocalPath(
      {Point(0, 0), Point(3, 0)}, Point(0, 0), makeMap(), config(), is_goal);
    EXPECT_EQ(
      result.end,
      is_goal ? pipeline::LocalPathEnd::kGlobalGoal : pipeline::LocalPathEnd::kPathEnd);
    EXPECT_DOUBLE_EQ(result.terminal_speed, 0.0);
  }
}

TEST(LocalPathTest, HorizonInterpolationCannotJumpOutsideMap)
{
  const auto result = pipeline::extractLocalPath(
    {Point(0, 0), Point(10, 0)}, Point(0, 0), makeMap(2.5), config(), true);
  EXPECT_EQ(result.end, pipeline::LocalPathEnd::kMapBoundary);
  ASSERT_GE(result.points.size(), 2u);
  EXPECT_GT(result.points.back().x(), 2.0);
  EXPECT_LT(result.points.back().x(), 2.5 - config().required_clearance);
  EXPECT_DOUBLE_EQ(result.terminal_speed, 0.0);
}

TEST(LocalPathTest, SparsePathCannotJumpAcrossObstacleOrUnknownCells)
{
  for (bool unknown : {false, true}) {
    const auto result = pipeline::extractLocalPath(
      {Point(0, 0), Point(5, 0)}, Point(0, 0), makeMap(6.0, 1.5, unknown), config(), true);
    EXPECT_EQ(result.end, pipeline::LocalPathEnd::kBlocked);
    ASSERT_GE(result.points.size(), 2u);
    EXPECT_LT(result.points.back().x(), 1.5 - config().required_clearance);
    EXPECT_DOUBLE_EQ(result.terminal_speed, 0.0);
  }
}

TEST(LocalPathTest, BlockedBrakingContinuationForcesStopAtHorizon)
{
  const auto result = pipeline::extractLocalPath(
    {Point(0, 0), Point(5, 0)}, Point(0, 0), makeMap(6.0, 3.5), config(), true);
  EXPECT_EQ(result.end, pipeline::LocalPathEnd::kHorizon);
  EXPECT_NEAR(result.points.back().x(), 3.0, 1.0e-9);
  EXPECT_DOUBLE_EQ(result.terminal_speed, 0.0);
}

TEST(LocalPathTest, MapEdgeInBrakingContinuationForcesStop)
{
  const auto result = pipeline::extractLocalPath(
    {Point(0, 0), Point(5, 0)}, Point(0, 0), makeMap(3.5), config(), true);
  EXPECT_EQ(result.end, pipeline::LocalPathEnd::kHorizon);
  EXPECT_DOUBLE_EQ(result.terminal_speed, 0.0);
}

TEST(LocalPathTest, GoalJustBeyondHorizonDoesNotGetCruiseBoundary)
{
  const auto result = pipeline::extractLocalPath(
    {Point(0, 0), Point(3.1, 0)}, Point(0, 0), makeMap(), config(), true);
  EXPECT_EQ(result.end, pipeline::LocalPathEnd::kHorizon);
  EXPECT_DOUBLE_EQ(result.terminal_speed, 0.0);
}

TEST(LocalPathTest, ClampsCruiseSpeedAndUsesIdentifiedBraking)
{
  auto settings = config();
  settings.terminal_speed = 10.0;
  auto result = pipeline::extractLocalPath(
    {Point(0, 0), Point(5.5, 0)}, Point(0, 0), makeMap(), settings, true);
  EXPECT_DOUBLE_EQ(result.terminal_speed, settings.max_speed);
  settings.braking_deceleration = 0.1;
  result = pipeline::extractLocalPath(
    {Point(0, 0), Point(5.5, 0)}, Point(0, 0), makeMap(), settings, true);
  EXPECT_DOUBLE_EQ(result.terminal_speed, 0.0);
}

TEST(LocalPathTest, AlreadyAtGoalIsDistinctFromBlockedStart)
{
  auto result = pipeline::extractLocalPath(
    {Point(0, 0), Point(1, 0)}, Point(1, 0), makeMap(), config(), true);
  EXPECT_EQ(result.end, pipeline::LocalPathEnd::kGlobalGoal);
  ASSERT_EQ(result.points.size(), 1u);
  result = pipeline::extractLocalPath(
    {Point(0, 0), Point(1, 0)}, Point(1, 0), makeMap(6.0, 1.0), config(), true);
  EXPECT_EQ(result.end, pipeline::LocalPathEnd::kBlocked);
}

TEST(LocalPathTest, RejectsInvalidPaths)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<std::vector<Point>> paths = {
    {}, {Point(0, 0)}, {Point(0, 0), Point(0, 0)}, {Point(0, 0), Point(nan, 0)}};
  for (const auto & path : paths) {
    const auto result = pipeline::extractLocalPath(path, Point(0, 0), makeMap(), config(), true);
    EXPECT_EQ(result.end, pipeline::LocalPathEnd::kInvalid);
    EXPECT_TRUE(result.points.empty());
  }
}

TEST(LocalPathClearanceTest, ImprovesCloseWallSeedWithoutMovingEndpoints)
{
  const auto map = makeMap(6.0, 1.0);
  const std::vector<Point> path{Point(0, -1), Point(0.65, 0), Point(0, 1)};
  const auto improved = pipeline::improvePathClearance(path, map, 0.53, 0.15);
  ASSERT_EQ(improved.size(), path.size());
  EXPECT_TRUE(improved.front().isApprox(path.front()));
  EXPECT_TRUE(improved.back().isApprox(path.back()));
  EXPECT_GT(map.query(improved[1].x(), improved[1].y()).distance,
    map.query(path[1].x(), path[1].y()).distance + 0.14);
  EXPECT_LE((improved[1] - path[1]).norm(), 0.15 + 1.0e-9);
}

TEST(LocalPathClearanceTest, StopsAtReserveEvenWithNonzeroGradient)
{
  const auto map = makeMap(6.0, 1.0);
  const std::vector<Point> path{Point(0, -1), Point(0.65, 0), Point(0, 1)};
  const double initial = map.query(0.65, 0).distance;
  const auto improved = pipeline::improvePathClearance(path, map, initial + 0.08, 0.30);
  EXPECT_NEAR((improved[1] - path[1]).norm(), 0.08, 0.002);
  const auto clear = pipeline::improvePathClearance(path, map, initial - 0.01, 0.30);
  EXPECT_TRUE(clear[1].isApprox(path[1]));
}

TEST(LocalPathClearanceTest, ClearReferenceIsUnchanged)
{
  const std::vector<Point> path{Point(0, -1), Point(0, 0), Point(0, 1)};
  const auto improved = pipeline::improvePathClearance(path, makeMap(), 0.53, 0.15);
  for (std::size_t i = 0; i < path.size(); ++i) {
    EXPECT_TRUE(improved[i].isApprox(path[i]));
  }
}

TEST(LocalPathClearanceTest, InvalidMapAndInvalidReserveDoNotMoveSeed)
{
  const std::vector<Point> path{Point(0, -1), Point(0.65, 0), Point(0, 1)};
  const auto no_map = pipeline::improvePathClearance(path, map::Esdf2D(), 0.53, 0.15);
  const auto invalid = pipeline::improvePathClearance(path, makeMap(), 0.53, -1.0);
  EXPECT_TRUE(no_map[1].isApprox(path[1]));
  EXPECT_TRUE(invalid[1].isApprox(path[1]));
}

TEST(LocalPathClearanceTest, AdjustedSeedStillCannotCrossSolidWall)
{
  const auto map = makeMap(6.0, 1.0);
  const std::vector<Point> path{Point(0, 0), Point(0.65, 0), Point(2, 0)};
  const auto improved = pipeline::improvePathClearance(path, map, 0.53, 0.15);
  const auto clipped = pipeline::extractLocalPath(improved, path.front(), map, config(), true);
  EXPECT_EQ(clipped.end, pipeline::LocalPathEnd::kBlocked);
  EXPECT_DOUBLE_EQ(clipped.terminal_speed, 0.0);
}

TEST(LocalPathTest, MillimetreBlockedPrefixCannotMasqueradeAsProgress)
{
  const auto wall = makeMap(6.0, 1.0);
  const Point start(0.60, 0);
  auto cfg = config();
  cfg.required_clearance = wall.query(start.x(), start.y()).distance - 0.006;
  const auto stuck = pipeline::extractLocalPath(
    {start, Point(0.604, 0), Point(0.8, 0)}, start, wall, cfg, true);
  EXPECT_EQ(stuck.end, pipeline::LocalPathEnd::kBlocked);
  EXPECT_EQ(stuck.points.size(), 1u);
  const auto clear = pipeline::extractLocalPath(
    {start, Point(0.604, 0), Point(0.63, 0), Point(0.45, 0.2), Point(0.45, 1)},
    start, wall, cfg, true);
  EXPECT_EQ(clear.end, pipeline::LocalPathEnd::kGlobalGoal);
  ASSERT_EQ(clear.points.size(), 3u);
  EXPECT_TRUE(clear.points[1].isApprox(Point(0.45, 0.2)));
  const auto goal = pipeline::extractLocalPath(
    {start, Point(0.604, 0)}, start, wall, cfg, true);
  EXPECT_EQ(goal.end, pipeline::LocalPathEnd::kGlobalGoal);
  EXPECT_EQ(goal.points.size(), 2u);
}

TEST(LocalPathTest, RejoinsBeforeStoppingOnShortBlockedPrefix)
{
  const auto wall = makeMap(6.0, 1.0);
  const Point start(0.4, 0.0);
  auto cfg = config();
  cfg.required_clearance = wall.query(0.6, 0.0).distance;
  const Point blocked(0.63, 0.0);
  const Point clear(0.55, 0.34);
  const auto joined = pipeline::extractLocalPath(
    {start, blocked, clear, Point(0.45, 1.0)}, start, wall, cfg, true);
  ASSERT_EQ(joined.end, pipeline::LocalPathEnd::kGlobalGoal);
  ASSERT_EQ(joined.points.size(), 3u);
  EXPECT_TRUE(joined.points[1].isApprox(clear));
  // A remote branch must not be selected. Keep the usable braking prefix.
  const auto stop = pipeline::extractLocalPath(
    {start, blocked, Point(0.45, 1.0)}, start, wall, cfg, true);
  ASSERT_EQ(stop.end, pipeline::LocalPathEnd::kBlocked);
  ASSERT_EQ(stop.points.size(), 2u);
  EXPECT_GT(stop.points.back().x(), 0.55);
  EXPECT_LE(stop.points.back().x(), 0.60);
  EXPECT_DOUBLE_EQ(stop.terminal_speed, 0.0);
}
