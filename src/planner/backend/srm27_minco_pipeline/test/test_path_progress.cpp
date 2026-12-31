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

TEST(PathProgress, InsideTurnAfterSidestepTracksTheAdjacentLeg)
{
  const Path route{Point(4.4, 1.85), Point(6.25, 1.85), Point(6.25, 1.85), Point(6.30, 4.30)};
  pipeline::PathProgressTracker tracker;
  // The turn is still 0.6 m ahead of the first orthogonal projection.
  // The chassis has already turned and continues along the outgoing leg.
  tracker.update(route, Point(5.65, 1.85), 1, 1);
  for (int i = 1; i <= 12; ++i) {
    tracker.update(route, Point(5.65, 1.85 + i * 0.1), 1, 1);
  }
  const auto suffix = tracker.update(route, Point(5.65, 3.1), 1, 1);
  ASSERT_EQ(suffix.size(), 2u);
  EXPECT_GT(suffix.front().y(), 3.0);
  EXPECT_NEAR(suffix.front().x(), 6.275, 0.01);
  EXPECT_TRUE(suffix.back().isApprox(route.back()));
}

TEST(PathProgress, InsideSmoothBendRecoversProgressAcrossMultipleSegments)
{
  const Path turn{
    Point(1.27, 4.16), Point(1.28, 3.85), Point(1.30, 3.54), Point(1.33, 3.24),
    Point(1.37, 2.95), Point(1.42, 2.68), Point(1.48, 2.43), Point(1.55, 2.20),
    Point(1.63, 1.99), Point(1.73, 1.80), Point(2.00, 1.46), Point(2.34, 1.26),
    Point(2.73, 1.21), Point(3.17, 1.30), Point(3.64, 1.51), Point(4.0, 1.74)};
  pipeline::PathProgressTracker tracker;
  tracker.update(turn, Point(1.40, 3.10), 1, 1);
  tracker.update(turn, Point(1.45, 2.80), 1, 1);
  // We have moved to the inside lane to pass a crossing vehicle.
  for (int i = 0; i < 14; ++i) {
    tracker.update(turn, Point(1.5 + 0.1 * i, 2.35), 1, 1);
  }
  const auto suffix = tracker.update(turn, Point(2.9, 2.35), 1, 1);
  ASSERT_FALSE(suffix.empty());
  EXPECT_GT(suffix.front().x(), 2.5);
  EXPECT_LT(suffix.front().y(), 1.6);
  EXPECT_TRUE(suffix.back().isApprox(turn.back()));
}

TEST(PathProgress, InsideSmoothBendFollowsOutgoingLegAfterLateralYield)
{
  // Subsampled smooth path and odometry from a pass at the final right-angle bend.
  // The closest outgoing segment is beyond several adjacent samples, even
  // though the vehicle has already moved along that segment.
  const Path turn{
    Point(3.208, 1.795), Point(4.5, 1.75), Point(5.354, 1.609),
    Point(5.963, 1.704), Point(6.283, 2.442), Point(6.332, 3.668), Point(6.3, 4.3)};
  pipeline::PathProgressTracker tracker;
  tracker.update(turn, Point(3.57, 2.64), 1, 1);
  tracker.update(turn, Point(4.24, 2.59), 1, 1);
  tracker.update(turn, Point(4.82, 2.68), 1, 1);
  tracker.update(turn, Point(5.29, 3.05), 1, 1);
  const auto suffix = tracker.update(turn, Point(5.35, 3.16), 1, 1);
  ASSERT_FALSE(suffix.empty());
  EXPECT_GT(suffix.front().x(), 6.25);
  EXPECT_NEAR(suffix.front().y(), 3.16, 0.06);
  EXPECT_TRUE(suffix.back().isApprox(turn.back()));
}

TEST(PathProgress, InsideTurnDoesNotCaptureHairpinOrStationaryBranch)
{
  pipeline::PathProgressTracker tracker;
  const Path turn{Point(0, 0), Point(2, 0), Point(2, 2)};
  for (int i = 0; i < 10; ++i) {
    tracker.update(turn, Point(1.35, 0.9), 1, 1);
    EXPECT_NEAR(tracker.progress(), 1.35, 1.e-8);
  }
  const Path hairpin{Point(0, 0), Point(2, 0), Point(0, 0.6)};
  tracker.update(hairpin, Point(1.35, 0.), 2, 1);
  for (int i = 1; i <= 8; ++i) {
    tracker.update(hairpin, Point(1.35 - 0.05 * i, 0.05 * i), 2, 1);
    EXPECT_NEAR(tracker.progress(), 1.35, 1.e-8);
  }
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

TEST(PathProgress, DeepInsideSmoothTurnRecoversWhenExitIsMoreThanTwoMetresAhead)
{
  const Path turn{
    Point(4.400, 1.850), Point(4.887, 1.728), Point(5.337, 1.610),
    Point(5.726, 1.557), Point(6.034, 1.624), Point(6.250, 1.850),
    Point(6.388, 2.342), Point(6.414, 2.989), Point(6.375, 3.638),
    Point(6.323, 4.121), Point(6.300, 4.300)};
  pipeline::PathProgressTracker tracker;
  // A lateral emergency manoeuvre pushed the robot around the inside
  // of the corner. Returning to the approach would reverse progress.
  tracker.update(turn, Point(4.540, 2.680), 1, 1);
  tracker.update(turn, Point(4.930, 2.360), 1, 1);
  tracker.update(turn, Point(5.020, 2.530), 1, 1);
  tracker.update(turn, Point(5.270, 3.050), 1, 1);
  const auto suffix = tracker.update(turn, Point(5.370, 3.230), 1, 1);
  ASSERT_FALSE(suffix.empty());
  EXPECT_GT(suffix.front().x(), 6.25);
  EXPECT_GT(suffix.front().y(), 3.19);
  EXPECT_TRUE(suffix.back().isApprox(turn.back()));
}
