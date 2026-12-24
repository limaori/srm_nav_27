// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "srm27_minco_pipeline/local_path.hpp"

namespace pipeline = srm27_minco_pipeline;
using Point = Eigen::Vector2d;
using Path = std::vector<Point>;

namespace
{
srm27_map_core::Esdf2D freeMap()
{
  srm27_map_core::GridSnapshot grid;
  const int size = 200;
  std::vector<srm27_map_core::CellState> cells(size * size, srm27_map_core::CellState::kFree);
  EXPECT_TRUE(grid.reset(-10, -10, .1, size, size, std::move(cells), 1, 100.0));
  srm27_map_core::Esdf2D esdf;
  EXPECT_TRUE(esdf.build(grid));
  return esdf;
}

// Previous unrestricted projection, kept only to demonstrate the recorded defect.
double unrestrictedProgress(const Path & path, const Point & position)
{
  double arc = 0.0, selected = 0.0, best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Point delta = path[i] - path[i - 1];
    const double length = delta.norm();
    if (length < 1e-6) {continue;}
    const double alpha = std::clamp((position - path[i - 1]).dot(delta) /
        delta.squaredNorm(), 0.0, 1.0);
    const double distance = (path[i - 1] + alpha * delta - position).squaredNorm();
    if (distance < best) {
      best = distance;
      selected = arc + alpha * length;
    }
    arc += length;
  }
  return selected;
}
}  // namespace

TEST(PathProgress, StraightNavigationAdvancesContinuouslyAndRetainsCruise)
{
  const Path path{Point(0, 0), Point(8, 0)};
  pipeline::PathProgressTracker tracker;
  auto config = pipeline::LocalPathConfig{};
  config.path_starts_at_progress = true;
  config.terminal_speed = 0.8;
  const auto esdf = freeMap();
  for (double x = 0; x < 4; x += 0.2) {
    const auto suffix = tracker.update(path, Point(x, 0.02), 1, 1);
    ASSERT_FALSE(suffix.empty());
    EXPECT_NEAR(tracker.progress(), x, 1e-8);
    const auto local = pipeline::extractLocalPath(suffix, Point(x, 0.02), esdf, config, true);
    EXPECT_EQ(local.end, pipeline::LocalPathEnd::kHorizon);
    EXPECT_DOUBLE_EQ(local.terminal_speed, 0.8);
  }
}

TEST(PathProgress, NearbyReturnBranchCannotCaptureNewOrStationaryRequest)
{
  const Path route{Point(0, 0), Point(4, 0), Point(4, 0.2), Point(0, 0.2)};
  pipeline::PathProgressTracker tracker;
  // The robot is geometrically closer to the final return branch.
  for (int i = 0; i < 50; ++i) {
    const auto suffix = tracker.update(route, Point(0.2, 0.15), 1, 1);
    ASSERT_GE(suffix.size(), 4u);
    EXPECT_NEAR(tracker.progress(), 0.2, 1e-8);
    EXPECT_NEAR(suffix.front().y(), 0.0, 1e-8);
  }
  const auto changed_limits = tracker.update(route, Point(0.3, 0.15), 1, 1);
  ASSERT_FALSE(changed_limits.empty());
  EXPECT_NEAR(tracker.progress(), 0.3, 1e-8);
}

TEST(PathProgress, NewRouteAndNewSessionResetWhileCompletedPointsStayBehind)
{
  pipeline::PathProgressTracker tracker;
  const Path route{Point(0, 0), Point(8, 0)};
  tracker.update(route, Point(2, 0), 1, 1);
  tracker.update(route, Point(1.9, 0), 1, 1);
  EXPECT_DOUBLE_EQ(tracker.progress(), 2.0);
  const Path replacement{Point(2, 0), Point(2, 4)};
  const auto suffix = tracker.update(replacement, Point(2, 0.1), 2, 1);
  ASSERT_EQ(suffix.size(), 2u);
  EXPECT_NEAR(tracker.progress(), 0.1, 1e-8);
  tracker.update(replacement, Point(2, 0), 2, 2);
  EXPECT_DOUBLE_EQ(tracker.progress(), 0.0);
}

TEST(PathProgress, RigidFrameUpdatesPreserveProgressAtTheEnd)
{
  pipeline::PathProgressTracker tracker;
  const Path path{Point(0, 0), Point(1.2, 0.4), Point(2.1, 1.3)};
  tracker.update(path, path.back(), 1, 1);
  for (int i = 1; i < 50; ++i) {
    const double angle = i * 0.01;
    const auto transform = [angle](const Point & point) {
        return Point(std::cos(angle) * point.x() - std::sin(angle) * point.y() + 0.1,
          std::sin(angle) * point.x() + std::cos(angle) * point.y() - 0.2);
      };
    Path transformed;
    for (const auto & point : path) {transformed.push_back(transform(point));}
    const auto suffix = tracker.update(transformed, transformed.back(), 1, 1);
    ASSERT_FALSE(suffix.empty());
    EXPECT_LT((suffix.front() - transformed.back()).norm(), 1e-8);
  }
}

TEST(PathProgress, RejectsInvalidInputWithoutChangingExistingProgress)
{
  pipeline::PathProgressTracker tracker;
  const Path path{Point(0, 0), Point(3, 0)};
  tracker.update(path, Point(0.2, 0), 1, 1);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(tracker.update({}, Point(0, 0), 1, 1).empty());
  EXPECT_TRUE(tracker.update(path, Point(nan, 0), 1, 1).empty());
  EXPECT_TRUE(tracker.update({Point(0, 0), Point(nan, 0)}, Point(0, 0), 1, 1).empty());
  EXPECT_DOUBLE_EQ(tracker.progress(), 0.2);
}

TEST(PathProgress, ReachesEndWithoutLosingGlobalGoalSemantics)
{
  const Path route{Point(0, 0), Point(1, 0)};
  pipeline::PathProgressTracker tracker;
  tracker.update(route, Point(0.8, 0), 1, 1);
  const auto suffix = tracker.update(route, Point(1, 0), 1, 1);
  ASSERT_EQ(suffix.size(), 1u);
  auto config = pipeline::LocalPathConfig{};
  config.path_starts_at_progress = true;
  const auto local = pipeline::extractLocalPath(suffix, Point(1, 0), freeMap(), config, true);
  EXPECT_EQ(local.end, pipeline::LocalPathEnd::kGlobalGoal);
  EXPECT_DOUBLE_EQ(local.terminal_speed, 0.0);
}

TEST(PathProgress, Recorded180617CrossingCannotJumpFourteenMetres)
{
  std::ifstream input(SRM27_PROGRESS_FIXTURE);
  ASSERT_TRUE(input.good());
  Path path, positions;
  std::string line;
  while (std::getline(input, line)) {
    if (line.empty() || line.front() == '#') {continue;}
    std::istringstream row(line);
    char type;
    double x, y, time;
    row >> type;
    if (type == 'S') {row >> time;}
    row >> x >> y;
    ASSERT_FALSE(row.fail());
    (type == 'P' ? path : positions).emplace_back(x, y);
  }
  ASSERT_GT(path.size(), 500u);
  ASSERT_GE(positions.size(), 2u);
  EXPECT_LT(unrestrictedProgress(path, positions[0]), 0.3);
  EXPECT_GT(unrestrictedProgress(path, positions[1]), 14.0);
  pipeline::PathProgressTracker tracker;
  const auto id = pipeline::pathGeometryId(path);
  auto config = pipeline::LocalPathConfig{};
  config.path_starts_at_progress = true;
  config.horizon = 2.0;
  config.terminal_speed = 0.8;
  const auto esdf = freeMap();
  for (const auto & position : positions) {
    const auto suffix = tracker.update(path, position, id, 25);
    ASSERT_FALSE(suffix.empty());
    EXPECT_LT(tracker.progress(), 3.0);
    // Both clipping and map cropping must use this selected branch.
    const auto local = pipeline::extractLocalPath(suffix, position, esdf, config, true);
    EXPECT_EQ(local.end, pipeline::LocalPathEnd::kHorizon);
    ASSERT_GE(local.points.size(), 2u);
    EXPECT_LT(local.points.back().y(), position.y());
    EXPECT_DOUBLE_EQ(local.terminal_speed, 0.8);
  }
}

TEST(PathProgress, MapCroppingUsesUpcomingCornerWithoutASecondGlobalProjection)
{
  const Path suffix{Point(0, 0), Point(3, 0), Point(3, 4), Point(0, 0.1), Point(-4, 0.1)};
  srm27_map_core::GridSnapshot map, cropped;
  std::vector<srm27_map_core::CellState> cells(40000, srm27_map_core::CellState::kFree);
  ASSERT_TRUE(map.reset(-10, -10, .1, 200, 200, std::move(cells), 1, 100.0));
  ASSERT_TRUE(pipeline::cropUpcomingPlanningSnapshot(
      map, suffix, Point(0, 0.1), 4.0, 0.5, cropped));
  EXPECT_GE(cropped.originX() + cropped.sizeX() * cropped.resolution(), 3.5 - 1e-6);
  EXPECT_GE(cropped.originY() + cropped.sizeY() * cropped.resolution(), 1.5 - 1e-6);
}

TEST(PathProgress, RecoveryDirectionKeepsTheSelectedBranch)
{
  const Path suffix{Point(0, 0), Point(3, 0), Point(3, 4), Point(0, 0.1), Point(-4, 0.1)};
  const auto direction = pipeline::upcomingPathDirection(suffix, Point(0, 0.1));
  EXPECT_GT(direction.x(), 0.99);
  EXPECT_TRUE(pipeline::upcomingPathDirection({}, Point(0, 0)).isZero());
  EXPECT_TRUE(pipeline::upcomingPathDirection({Point(0, 0)}, Point(0, 0)).isZero());
  const auto corner = pipeline::upcomingPathDirection(
    {Point(0, 0), Point(0, 0), Point(0, 1)}, Point(0, 0));
  EXPECT_DOUBLE_EQ(corner.y(), 1.0);
}
