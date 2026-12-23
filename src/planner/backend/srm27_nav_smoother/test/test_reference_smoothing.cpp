// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "srm27_map_core/occupancy_geometry.hpp"
#include "srm27_nav_smoother/reference_smoothing.hpp"

namespace
{
using Points = std::vector<Eigen::Vector2f>;
using srm27_map_core::CellState;
using srm27_map_core::GridSnapshot;
using srm27_nav_smoother::ReferenceSmoothingOptions;
using srm27_nav_smoother::smoothReferencePath;

GridSnapshot makeMap(const Points & poles = {})
{
  constexpr int size = 400;
  std::vector<CellState> cells(size * size, CellState::kFree);
  for (int y = 0; y < size; ++y) {
    for (int x = 0; x < size; ++x) {
      const Eigen::Vector2f center(-10.0f + (x + 0.5f) * .05f, -10.0f + (y + 0.5f) * .05f);
      for (const auto & pole : poles) {
        if ((center - pole).norm() < .38f) {
          cells[y * size + x] = CellState::kOccupied;
        }
      }
    }
  }
  GridSnapshot map;
  EXPECT_TRUE(map.reset(-10, -10, .05, size, size, std::move(cells), 1, 0.0));
  return map;
}

float maxDeviation(const Points & output, const Points & input)
{
  float maximum = 0.0f;
  for (const auto & point : output) {
    float nearest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 1; i < input.size(); ++i) {
      const Eigen::Vector2f delta = input[i] - input[i - 1];
      const float t = std::clamp((point - input[i - 1]).dot(delta) / delta.squaredNorm(), 0.f, 1.f);
      nearest = std::min(nearest, (point - input[i - 1] - t * delta).norm());
    }
    maximum = std::max(maximum, nearest);
  }
  return maximum;
}

float pathLength(const Points & points)
{
  float length = 0.0f;
  for (std::size_t i = 1; i < points.size(); ++i) {
    length += (points[i] - points[i - 1]).norm();
  }
  return length;
}
}  // namespace

TEST(ReferenceSmoothing, StraightDiagonalIsExactAndUniformlySpaced)
{
  const Points path{{-3, -2}, {-1, 1}, {1, 4}, {3, 7}};
  const auto output = smoothReferencePath(path, makeMap(), {}, 1.0);
  ASSERT_TRUE(output.success) << output.reason;
  EXPECT_TRUE(output.straight);
  EXPECT_LT(maxDeviation(output.path, path), 2.e-6f);
  for (std::size_t i = 1; i < output.path.size(); ++i) {
    EXPECT_LE((output.path[i] - output.path[i - 1]).norm(), .05001f);
    EXPECT_GT((output.path[i] - output.path[i - 1]).norm(), .024f);
    EXPECT_GT((output.path[i] - output.path[i - 1]).dot(path.back() - path.front()), 0.0f);
  }
}

TEST(ReferenceSmoothing, SmallGridKinkDoesNotBendAnOpenStraight)
{
  const Points path{{0, 0}, {2, 2.01f}, {4, 4}};
  const auto output = smoothReferencePath(path, makeMap(), {}, 1.0);
  ASSERT_TRUE(output.success);
  EXPECT_TRUE(output.straight);
  for (const auto & point : output.path) {
    EXPECT_NEAR(point.x(), point.y(), 1.e-6f);
  }
}

TEST(ReferenceSmoothing, RecordedFinalSlalomDoesNotMakeAMetreWideDetour)
{
  // /plan at 33.426 s in the 2026-12-23 18:36:19 recording. The old output
  // deviated by 1.014 m and grew from 6.392 m to 7.234 m.
  const Points path{
    {-3.892963f, 2.597155f}, {-3.736556f, 2.767987f}, {-3.636556f, 2.867988f},
    {-3.586556f, 2.867988f}, {-3.536556f, 2.917987f}, {-1.786556f, 4.817987f},
    {-.736556f, 7.617988f}, {-.961688f, 7.852186f}};
  const auto output = smoothReferencePath(path, makeMap(), {}, 1.0);
  ASSERT_TRUE(output.success) << output.reason;
  EXPECT_FALSE(output.used_reference) << "the QP should solve this open-map regression";
  EXPECT_LE(maxDeviation(output.path, path), .08002f);
  EXPECT_LT(pathLength(output.path), pathLength(path) * 1.05f);
  EXPECT_TRUE(output.path.front().isApprox(path.front(), 1.e-5f));
  EXPECT_TRUE(output.path.back().isApprox(path.back(), 1.e-5f));
}

TEST(ReferenceSmoothing, OtherRecordedLongLegsStayNearTheirPlans)
{
  const std::vector<Points> paths{
    {{-2.184648f, 1.240140f}, {-2.136556f, 2.217987f}, {1.193128f, 6.262779f}},
    {{.248864f, 7.358445f}, {-2.586556f, 1.817987f}, {-2.954532f, 1.830239f}}
  };
  for (const auto & path : paths) {
    const auto output = smoothReferencePath(path, makeMap(), {}, 1.0);
    ASSERT_TRUE(output.success) << output.reason;
    EXPECT_LE(maxDeviation(output.path, path), .08002f);
    EXPECT_TRUE(srm27_map_core::pathIsFree(makeMap(), output.path));
    for (std::size_t i = 1; i < output.path.size(); ++i) {
      EXPECT_LE((output.path[i] - output.path[i - 1]).norm(), .05001f);
    }
  }
}

TEST(ReferenceSmoothing, StraightRunBeforeCornerStaysCloseToItsLine)
{
  const Points path{{0, 0}, {5, 0}, {5, 2}};
  const auto output = smoothReferencePath(path, makeMap(), {}, 1.0);
  ASSERT_TRUE(output.success) << output.reason;
  for (const auto & point : output.path) {
    if (point.x() < 4.0f) {
      EXPECT_LT(std::abs(point.y()), .02f);
    }
  }
}

TEST(ReferenceSmoothing, SlalomAroundInflatedPolesRemainsCollisionFree)
{
  const auto map = makeMap({{1, 0}, {2, 0}, {3, 0}});
  // Use separate lateral waypoints so the reference passes around each pole.
  const Points reference{
    {0, 0}, {.5f, .9f}, {1.0f, 1.1f}, {1.5f, .9f}, {1.5f, -.9f},
    {2, -1.1f}, {2.5f, -.9f}, {2.5f, .9f}, {3, 1.1f}, {3.5f, .9f}, {4, 0}};
  ASSERT_TRUE(srm27_map_core::pathIsFree(map, reference));
  const auto output = smoothReferencePath(reference, map, {}, 1.0);
  ASSERT_TRUE(output.success) << output.reason;
  EXPECT_FALSE(output.straight);
  EXPECT_TRUE(srm27_map_core::pathIsFree(map, output.path));
  EXPECT_LE(maxDeviation(output.path, reference), .08002f);
}

TEST(ReferenceSmoothing, FailedQpKeepsOnlyACollisionCheckedReference)
{
  ReferenceSmoothingOptions options;
  options.collision_iter = 0;
  const Points path{{0, 0}, {1, 1}, {2, 0}};
  const auto output = smoothReferencePath(path, makeMap(), options, 1.0);
  ASSERT_TRUE(output.success);
  EXPECT_TRUE(output.used_reference);
  EXPECT_FALSE(output.straight);
  EXPECT_LE(maxDeviation(output.path, path), .025f);

  const auto blocked = smoothReferencePath(path, makeMap({{1, 1}}), options, 1.0);
  EXPECT_FALSE(blocked.success);
  EXPECT_TRUE(blocked.path.empty());
}

TEST(ReferenceSmoothing, RejectsInvalidInputsAndOptions)
{
  const auto map = makeMap();
  EXPECT_FALSE(smoothReferencePath({}, map, {}, 1.0).success);
  EXPECT_FALSE(smoothReferencePath({{0, 0}}, map, {}, 1.0).success);
  EXPECT_FALSE(smoothReferencePath({{0, 0}, {1, 1}}, map, {}, 0.0).success);
  EXPECT_FALSE(smoothReferencePath(
      {{0, 0}, {1, std::numeric_limits<float>::quiet_NaN()}}, map, {}, 1.0).success);
  ReferenceSmoothingOptions options;
  options.output_spacing = 0.0;
  EXPECT_FALSE(smoothReferencePath({{0, 0}, {1, 1}}, map, options, 1.0).success);
}
