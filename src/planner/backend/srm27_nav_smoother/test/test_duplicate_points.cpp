// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "minimumSnap.hpp"
#include "remove_adjacent_duplicate_points.hpp"

using srm27_nav_smoother::detail::removeAdjacentDuplicatePoints;

TEST(DuplicatePointsTest, EmptyAndSinglePointStayUnchanged)
{
  EXPECT_TRUE(removeAdjacentDuplicatePoints({}).empty());
  const std::vector<Eigen::Vector2f> points{{1.0f, 2.0f}};
  EXPECT_EQ(removeAdjacentDuplicatePoints(points), points);
}

TEST(DuplicatePointsTest, RemovesDuplicatesAtStartMiddleAndEnd)
{
  const std::vector<Eigen::Vector2f> points{
    {1.0f, 2.0f}, {1.0f, 2.0f}, {2.0f, 3.0f}, {2.0f, 3.0f},
    {2.0f, 3.0f}, {3.0f, 4.0f}, {3.0f, 4.0f}};
  const std::vector<Eigen::Vector2f> expected{
    {1.0f, 2.0f}, {2.0f, 3.0f}, {3.0f, 4.0f}};
  EXPECT_EQ(removeAdjacentDuplicatePoints(points), expected);
  EXPECT_EQ(points.size(), 7u);
}

TEST(DuplicatePointsTest, AllDuplicatesBecomeOnePoint)
{
  const std::vector<Eigen::Vector2f> points(5, Eigen::Vector2f(1.0f, 2.0f));
  const auto result = removeAdjacentDuplicatePoints(points);
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(result.front(), points.front());
}

TEST(DuplicatePointsTest, KeepsNonAdjacentRepeatedPoints)
{
  const std::vector<Eigen::Vector2f> points{
    {1.0f, 2.0f}, {3.0f, 4.0f}, {1.0f, 2.0f}};
  EXPECT_EQ(removeAdjacentDuplicatePoints(points), points);
}

TEST(DuplicatePointsTest, KeepsNearbyDistinctPointsAndEndpoints)
{
  const float next = std::nextafter(1.0f, 2.0f);
  const std::vector<Eigen::Vector2f> points{
    {1.0f, 2.0f}, {next, 2.0f}, {next, std::nextafter(2.0f, 3.0f)}};
  EXPECT_EQ(removeAdjacentDuplicatePoints(points), points);
}

TEST(DuplicatePointsTest, DoesNotDiscardNonfiniteInput)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  const std::vector<Eigen::Vector2f> points{
    {1.0f, 2.0f}, {nan, 2.0f}, {1.0f, 2.0f}, {inf, 2.0f}, {inf, 2.0f}};
  const auto result = removeAdjacentDuplicatePoints(points);
  ASSERT_EQ(result.size(), points.size());
  EXPECT_TRUE(std::isnan(result[1].x()));
  EXPECT_TRUE(std::isinf(result[3].x()));
  EXPECT_TRUE(std::isinf(result[4].x()));
}

TEST(DuplicatePointsTest, CorridorSolverAcceptsDeduplicatedInput)
{
  MinimumSnap smoother;
  MinimumSnap::Map map(60, 60);
  map.setConstant(static_cast<unsigned char>(255));
  smoother.setMap(map, 0.1f, -3.0f, -3.0f);
  smoother.setOrder(6);
  smoother.setMaxDx(3);
  smoother.setTL(2.0);

  const std::vector<Eigen::Vector2f> points{
    {-1.0f, -1.0f}, {-1.0f, -1.0f}, {0.0f, 0.0f},
    {0.0f, 0.0f}, {1.0f, 1.0f}, {1.0f, 1.0f}};
  MinimumSnap::SolveInput input;
  input.setBackend(MinimumSnap::Backend::OSQPCorridor);
  input.setMaxSpeed(2.0f);
  input.setMaxAcc(2.0f);
  input.setMaxCorridorRange(0.5f);
  input.setNormTime(true);
  input.setPath(points);
  EXPECT_FALSE(smoother.solve(input).success);

  const auto filtered = removeAdjacentDuplicatePoints(points);
  const auto times = MinimumSnap::trapezoidalTimeAllocation(filtered, 2.0f, 2.0f);
  ASSERT_EQ(times.size(), filtered.size() - 1);
  for (const auto time : times) {
    EXPECT_GT(time, 0.0);
    EXPECT_TRUE(std::isfinite(time));
  }
  input.setPath(filtered);
  const auto result = smoother.solve(input);
  ASSERT_TRUE(result.success);
  ASSERT_GT(result.path.size(), filtered.size());
  EXPECT_LT((result.path.front() - points.front()).norm(), 1e-3f);
  EXPECT_LT((result.path.back() - points.back()).norm(), 1e-3f);
}
