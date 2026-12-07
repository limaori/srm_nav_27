// Copyright 2026 SRM
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the SRM nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "gtest/gtest.h"
#include "terrain_analysis/ground_layers.hpp"
#include "terrain_analysis/passage_returns.hpp"

namespace
{

using terrain_analysis::GroundLayers;
constexpr float kVehicleHeight = 0.39f;

void surface(
  GroundLayers & ground, int x0, int x1, int y0, int y1, float z, float slope = 0, double time = 0)
{
  for (int ix = x0; ix <= x1; ++ix) {
    for (int iy = y0; iy <= y1; ++iy) {
      const float x = 0.075f * ix, y = 0.075f * iy;
      ground.add(x, y, z + x * slope, time);
    }
  }
}

TEST(GroundLayers, KeepsDeckAndLowerGroundSeparate)
{
  GroundLayers ground(0.15f, 12.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, -10, 35, -8, 8, 0.2f);
  surface(ground, 4, 35, -12, 12, 0.0f);
  ground.connect(0.0f, 0.0f, 0.47f, 0.2f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.8f, 0.0f, 0.2f, height));
  EXPECT_DOUBLE_EQ(height, 0.0f);
  ASSERT_TRUE(ground.height(1.8f, 0.0f, 0.0f, height));
  EXPECT_NEAR(height, -0.2f, 0.01f);
}

TEST(GroundLayers, DetectsOverheadFromLowerLane)
{
  GroundLayers ground(0.15f, 12.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, -10, 35, -12, 12, 0.0f);
  surface(ground, 20, 25, -5, 5, 0.25f);
  ground.connect(0.0f, 0.0f, 0.28f, 0.0f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.7f, 0.0f, 0.25f, height));
  EXPECT_NEAR(height, 0.25f, 0.01f);
}

TEST(GroundLayers, LowRoofStillUsesTheConnectedFloorAsItsHeightReference)
{
  constexpr float vehicle_height = 0.246f;
  constexpr float roof_clearance = 0.241f;
  constexpr float slope = 0.018f;
  constexpr float x = 1.4f;
  GroundLayers ground(0.15f, 8.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, -10, 36, -8, 8, 0.0f, slope);
  surface(ground, 8, 31, -7, 7, roof_clearance, slope);
  ground.connect(0.0f, 0.0f, 0.239f, 0.0f, vehicle_height);

  float height;
  ASSERT_TRUE(ground.height(x, 0.0f, x * slope, height));
  EXPECT_FLOAT_EQ(height, 0.0f);
  ASSERT_TRUE(ground.height(x, 0.0f, roof_clearance + x * slope, height));
  EXPECT_NEAR(height, roof_clearance, 0.002f);
  EXPECT_LT(height, vehicle_height);
}

TEST(GroundLayers, CosClearanceHandlesMillimetreJitterAtOverhead)
{
  constexpr float vehicle_height = 0.246f;
  for (const float jitter : {-0.003f, 0.0f, 0.003f}) {
    for (const float overhead : {0.238f, 0.2495f}) {
      GroundLayers ground(0.15f, 8.0f, 25.0);
      ground.reset(0.0f, 0.0f);
      surface(ground, -10, 24, -8, 8, 0.0f);
      surface(ground, 14, 21, -5, 5, overhead + jitter);
      ground.connect(0.0f, 0.0f, 0.239f, 0.0f, vehicle_height);
      float height;
      ASSERT_TRUE(ground.height(1.20f, 0.0f, overhead + jitter, height));
      EXPECT_EQ(height < vehicle_height, overhead < vehicle_height);
    }
  }
}

TEST(GroundLayers, UsesTheGroundPlaneAtTheOverhangWhenTheFloorIsOccluded)
{
  constexpr float vehicle_height = 0.246f;
  constexpr float slope = -0.032f;
  constexpr float x = 1.29f;
  for (const float gap : {0.235f, 0.2495f}) {
    GroundLayers ground(0.15f, 8.0f, 25.0);
    ground.reset(0.0f, 0.0f);
    surface(ground, -10, 14, -8, 8, 0.0f, slope);
    surface(ground, 17, 21, -5, 5, gap, slope);
    ground.connect(0.0f, 0.0f, 0.239f, 0.0f, vehicle_height);
    float height;
    ASSERT_TRUE(ground.height(x, 0.0f, gap + x * slope, height));
    EXPECT_NEAR(height, gap, 0.002f);
    EXPECT_EQ(height < vehicle_height, gap < vehicle_height);
  }
}

TEST(GroundLayers, ClearancePrefersSupportFromTheSameObservationTime)
{
  constexpr float vehicle_height = 0.246f;
  GroundLayers ground(0.15f, 8.0f, 25.0);
  ground.reset(0.0f, 0.0f, 2.0);
  for (int ix = -10; ix <= 24; ++ix) {
    for (int iy = -9; iy <= 9; ++iy) {
      const bool stale_patch = ix >= 13 && ix <= 16 && std::abs(iy) <= 1;
      ground.add(
        ix * 0.075f, iy * 0.075f, stale_patch ? 0.011f : 0.0f,
        stale_patch ? 1.0 : 2.0);
    }
  }
  surface(ground, 13, 18, -6, 6, 0.2495f, 0.0f, 2.0);
  ground.connect(0.0f, 0.0f, 0.239f, 0.0f, vehicle_height);
  float height;
  ASSERT_TRUE(ground.height(1.05f, 0.0f, 0.2495f, height, 2.0));
  EXPECT_NEAR(height, 0.2495f, 0.002f);
  EXPECT_GT(height, vehicle_height);
}

TEST(GroundLayers, BeamEdgeAndLowObstacleUseTheirOwnScansGroundPlane)
{
  constexpr float vehicle_height = 0.246f;
  for (const float clearance : {0.228f, 0.240f, 0.2495f}) {
    GroundLayers ground(0.15f, 8.0f, 25.0);
    ground.reset(0.0f, 0.0f, 2.0);
    // 历史路面与这一帧存在共同的高度及俯仰偏差；梁前缘只有少量本帧回波。
    surface(ground, -10, 22, -10, 10, 0.010f, 0.016f, 1.0);
    surface(ground, -10, 17, -10, 10, 0.0f, 0.010f, 2.0);
    constexpr float x = 1.32f;
    const float observed_z = clearance + 0.010f * x;
    ground.add(x, 0.055f, observed_z, 2.0);
    ground.connect(0.0f, 0.0f, 0.239f, 0.0f, vehicle_height);
    float height;
    ASSERT_TRUE(ground.height(x, 0.055f, observed_z, height, 2.0));
    EXPECT_NEAR(height, clearance, 0.001);
    EXPECT_EQ(height >= vehicle_height, clearance >= vehicle_height);
  }
}

TEST(GroundLayers, BeamEdgeSharingAWallCellDoesNotInheritTheWallsHeightReference)
{
  GroundLayers ground(0.15f, 8.0f, 25.0);
  ground.reset(0, 0, 2.0);
  surface(ground, -10, 26, -8, 8, 0.009f, 0.0f, 1.0);
  surface(ground, -10, 26, -8, 8, 0.0f, 0.0f, 2.0);
  for (int i = 7; i < 25; ++i) {
    for (int z = 1; z < 13; ++z) {
      ground.add(i * 0.075f, 0.135f, z * 0.029f, 2.0);
    }
  }
  constexpr float beam_x = 1.05f, beam_y = 0.05f, beam_z = 0.2495f;
  ground.add(beam_x, beam_y, beam_z, 2.0);
  ground.connect(0, 0, 0.239f, 0, 0.246f);
  float height;
  ASSERT_TRUE(ground.height(beam_x, beam_y, beam_z, height, 2.0));
  EXPECT_GT(height, 0.246f);
  ASSERT_TRUE(ground.height(beam_x, 0.135f, 0.175f, height, 2.0));
  EXPECT_LT(height, 0.246f);
  EXPECT_GT(height, 0.10f);
}

TEST(GroundLayers, NewFloorSamplesDoNotChangeAnOlderBeamObservationsDatum)
{
  GroundLayers ground(0.15f, 8.0f, 25.0);
  ground.reset(0, 0, 1.0);
  surface(ground, -10, 25, -8, 8, 0.0f, 0.0f, 1.0);
  ground.connect(0, 0, 0.239f, 0, 0.246f);
  struct Point {float x, y, z;};
  std::vector<Point> floor;
  for (int ix = -10; ix < 25; ++ix) {
    for (int iy = -8; iy < 8; ++iy) {
      floor.push_back({ix * 0.075f, iy * 0.075f, 0.0f});
    }
  }
  ground.rememberSupport(floor, {0.0f, 0.0f, 0.0f});

  ground.reset(0.2f, 0.0f, 1.1);
  surface(ground, -10, 25, -8, 8, 0.012f, 0.0f, 1.1);
  ground.add(1.20f, 0.0f, 0.2495f, 1.0);
  ground.connect(0.2f, 0, 0.239f, 0, 0.246f);
  float height;
  ASSERT_TRUE(ground.height(1.20f, 0.0f, 0.2495f, height, 1.0));
  EXPECT_NEAR(height, 0.2495, 0.001);
}

TEST(GroundLayers, ContactPlaneCancelsCoherentPoseErrorWhenTheNearFloorIsOccluded)
{
  constexpr float vehicle_height = 0.246f;
  constexpr float x = 1.25f;
  constexpr float y = 0.16f;
  const terrain_analysis::GroundContact contact{0.0f, 0.0f, -0.0105f, -0.002, -0.005};
  struct Point {float x, y, z;};
  for (const float clearance : {0.228f, 0.243f, 0.2495f}) {
    GroundLayers ground(0.15f, 8.0f, 25.0);
    ground.reset(0, 0, 2.0);
    surface(ground, -10, 24, -10, 10, 0.0f, 0.0f, 1.0);
    const float observed = contact.height(x, y) + clearance;
    ground.add(x, y, observed, 2.0);
    ground.connect(0, 0, 0.239f, contact.z, vehicle_height);
    ground.rememberSupport(std::vector<Point>{}, contact);
    float height;
    ASSERT_TRUE(ground.height(x, y, observed, height, 2.0));
    EXPECT_NEAR(height, clearance, 0.001);
    EXPECT_EQ(height < vehicle_height, clearance < vehicle_height);
  }
}

TEST(GroundLayers, DirectlyObservedFloorTakesPrecedenceOverTheContactPlane)
{
  GroundLayers ground(0.15f, 8.0f, 25.0);
  ground.reset(0, 0, 2.0);
  surface(ground, -10, 24, -10, 10, 0.0f, 0.0f, 2.0);
  ground.add(1.2f, 0.0f, 0.241f, 2.0);
  ground.connect(0, 0, 0.239f, -0.010f, 0.246f);
  struct Point {float x, y, z;};
  std::vector<Point> floor;
  for (int ix = 10; ix < 24; ++ix) {
    for (int iy = -10; iy < 10; ++iy) {
      floor.push_back({ix * 0.075f, iy * 0.075f, 0.0f});
    }
  }
  ground.rememberSupport(floor, {0.0f, 0.0f, -0.010f});
  float height;
  ASSERT_TRUE(ground.height(1.2f, 0.0f, 0.241f, height, 2.0));
  EXPECT_NEAR(height, 0.241f, 0.001);
  EXPECT_LT(height, 0.246f);
}

TEST(GroundLayers, VerticalFaceUsesTheSameClearanceDatumAsAnOverhang)
{
  constexpr float x = 1.20f;
  constexpr float y = 0.04f;
  constexpr float vehicle_height = 0.246f;
  const terrain_analysis::GroundContact contact{0.0f, 0.0f, -0.011f};
  GroundLayers ground(0.15f, 8.0f, 25.0);
  ground.reset(0, 0, 2.0);
  surface(ground, -10, 14, -10, 10, 0.0f, 0.0f, 1.0);
  surface(ground, 19, 28, -10, 10, 0.0f, 0.0f, 1.0);
  for (const float height : {0.10f, 0.14f, 0.18f, 0.21f, 0.2385f, 0.270f}) {
    ground.add(x, y, height, 2.0);
  }
  ground.connect(0, 0, 0.239f, contact.z, vehicle_height);
  struct Point {float x, y, z;};
  ground.rememberSupport(std::vector<Point>{}, contact);
  float height;
  ASSERT_TRUE(ground.height(x, y, 0.2385f, height, 2.0));
  EXPECT_NEAR(height, 0.2495f, 0.001);
  ASSERT_TRUE(ground.height(x, y, 0.18f, height, 2.0));
  EXPECT_GT(height, 0.10f);
  EXPECT_LT(height, vehicle_height);
}

TEST(GroundLayers, CoplanarPillarDoesNotProjectAcrossTheBeam)
{
  constexpr float x = 1.23f;
  constexpr float vehicle_height = 0.246f;
  for (const float beam_bottom : {0.232f, 0.257f}) {
    GroundLayers ground(0.15f, 8.0f, 25.0);
    ground.reset(0.0f, 0.0f);
    surface(ground, -10, 35, -10, 10, 0.0f);
    for (const float y : {0.016f, 0.026f, 0.036f}) {
      for (int level = 1; level <= 6; ++level) {
        ground.add(x, y, level * 0.04f);
      }
    }
    for (const float y : {0.08f, 0.10f, 0.12f, 0.14f}) {
      for (int level = 0; level <= 3; ++level) {
        ground.add(x, y, beam_bottom + level * 0.03f);
      }
    }
    ground.connect(0.0f, 0.0f, 0.25f, 0.0f, vehicle_height);
    float height;
    ASSERT_TRUE(ground.height(x, 0.12f, beam_bottom, height));
    EXPECT_EQ(height >= vehicle_height, beam_bottom >= vehicle_height);
    ASSERT_TRUE(ground.height(x, 0.026f, 0.12f, height));
    EXPECT_GT(height, 0.10f);
    EXPECT_LT(height, vehicle_height);
  }
}

TEST(GroundLayers, LowerVerticalFaceDoesNotBecomeAnUpperDeckObstacle)
{
  GroundLayers ground(0.15f, 12.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, -10, 35, -8, 8, 0.28f);
  surface(ground, 4, 35, -12, 12, 0.0f);
  for (int y = -7; y <= 7; ++y) {
    for (int z = 1; z <= 5; ++z) {
      ground.add(1.51f, y * 0.075f, z * 0.025f);
    }
  }
  ground.connect(0.0f, 0.0f, 0.55f, 0.28f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.51f, 0.0f, 0.10f, height));
  EXPECT_LT(height, 0.0f);
  ASSERT_TRUE(ground.height(1.51f, 0.0f, 0.28f, height));
  EXPECT_FLOAT_EQ(height, 0.0f);
}

TEST(GroundLayers, SparseDeckUsesItsOwnSurfaceInsteadOfTheNearbyLowerLane)
{
  GroundLayers ground(0.15f, 12.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, -10, 0, -8, 8, 0.20f);
  surface(ground, 1, 6, -8, 8, 0.20f, -0.4f);
  surface(ground, 7, 30, -8, 8, 0.0f);
  surface(ground, 16, 30, -6, 6, 0.20f);
  ground.connect(0.0f, 0.0f, 0.48f, 0.20f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.21f, 0.0f, 0.20f, height));
  EXPECT_FLOAT_EQ(height, 0.0f);
}

TEST(GroundLayers, RetainsStepAndLowObstacleWithVerticalFaces)
{
  for (const bool platform : {false, true}) {
    GroundLayers ground(0.15f, 12.0f, 25.0);
    ground.reset(0.0f, 0.0f);
    surface(ground, -12, 15, -10, 10, 0.0f);
    if (!platform) {
      surface(ground, 16, 35, -10, 10, 0.0f);
    }
    surface(ground, 16, platform ? 35 : 20, -5, 5, 0.2f);
    for (int y = -5; y <= 5; ++y) {
      for (int z = 1; z < 10; ++z) {
        ground.add(1.16f, y * 0.075f, z * 0.02f);
      }
    }
    ground.connect(0.0f, 0.0f, 0.29f, 0.0f, kVehicleHeight);
    float height;
    ASSERT_TRUE(ground.height(1.21f, 0.0f, 0.2f, height));
    EXPECT_GT(height, 0.12f);
  }
}

TEST(GroundLayers, ConnectsContinuousSlopesWithSparseReturns)
{
  for (const double angle : {20.0, 23.0, 25.0}) {
    GroundLayers ground(0.15f, 12.0f, 25.0);
    ground.reset(0.0f, 0.0f);
    const float slope = std::tan(angle * std::acos(-1.0) / 180.0);
    surface(ground, -10, 10, -8, 8, 0.0f, slope);
    surface(ground, 12, 34, -8, 8, 0.0f, slope);
    ground.connect(0.0f, 0.0f, 0.29f, 0.0f, kVehicleHeight);
    float height;
    ASSERT_TRUE(ground.height(2.0f, 0.15f, 2.0f * slope, height));
    EXPECT_NEAR(height, 0.0f, 0.05f);
  }
}

TEST(GroundLayers, CoincidentOverhangAndGroundedWallHaveDifferentHeightBands)
{
  constexpr float vehicle_height = 0.246f;
  for (bool grounded : {false, true}) {
    GroundLayers ground(0.15f, 12.0f, 25.0);
    ground.reset(0.0f, 0.0f, 1.0);
    surface(ground, -12, 30, -12, 12, 0.0f, 0.0f, 1.0);
    for (int y = -10; y <= 10; ++y) {
      for (int i = grounded ? 1 : 9; i <= 15; ++i) {
        ground.add(1.37f, y * 0.075f, i * 0.03f, 1.0);
      }
    }
    ground.connect(0.0f, 0.0f, 0.239f, 0.0f, vehicle_height);
    float height;
    ASSERT_TRUE(ground.height(1.37f, 0.0f, 0.30f, height, 1.0));
    EXPECT_EQ(height < vehicle_height, grounded);
  }
}

TEST(GroundLayers, RetainsTallWallCollisionHeight)
{
  GroundLayers ground(0.15f, 12.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, -12, 18, -10, 10, 0.0f);
  for (int y = -10; y <= 10; ++y) {
    for (int z = 1; z <= 55; ++z) {
      ground.add(1.39f, y * 0.075f, z * 0.02f);
    }
  }
  ground.connect(0.0f, 0.0f, 0.28f, 0.0f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.39f, 0.0f, 0.2f, height));
  EXPECT_GT(height, 0.12f);
}

TEST(GroundLayers, ProjectsLowReturnsAtTheFrontOfAVerticalObstacle)
{
  GroundLayers ground(0.15f, 12.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, -12, 18, -10, 10, 0.0f);
  for (int y = -10; y <= 10; ++y) {
    for (int z = 1; z <= 6; ++z) {
      ground.add(1.33f, y * 0.075f, z * 0.03f);
    }
  }
  ground.connect(0.0f, 0.0f, 0.28f, 0.0f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.33f, 0.0f, 0.06f, height));
  EXPECT_GT(height, 0.1f);
}

TEST(GroundLayers, ProjectsSparseWallBeforeTheFloorOcclusionEnds)
{
  GroundLayers ground(0.15f, 12.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, -12, 10, -10, 10, 0.0f);
  for (int y = -10; y <= 10; ++y) {
    for (int z = 1; z <= 6; ++z) {
      ground.add(1.36f, y * 0.075f, z * 0.10f);
    }
  }
  ground.connect(0.0f, 0.0f, 0.28f, 0.0f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.36f, 0.0f, 0.20f, height));
  EXPECT_GT(height, 0.1f);
}

TEST(GroundLayers, SparseWallSamplesStraddlingGridBoundaryAreNotGround)
{
  GroundLayers ground(0.15f, 12.0f, 25.0f);
  ground.reset(0.0f, 0.0f);
  surface(ground, -12, 14, -10, 10, 0.0f);
  for (int y = -10; y <= 10; ++y) {
    const float x = 1.20f + (y % 2 == 0 ? 0.002f : -0.002f);
    for (const float z : {0.065f, 0.13f, 0.205f}) {
      ground.add(x, y * 0.075f, z);
    }
  }
  ground.connect(0.0f, 0.0f, 0.28f, 0.0f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.202f, 0.0f, 0.13f, height));
  EXPECT_GT(height, 0.10f);
}

TEST(GroundLayers, OcclusionKeepsMeasuredSupportUntilItExpires)
{
  GroundLayers ground(0.15f, 12.0f, 25.0, 3.0);
  ground.reset(0.0f, 0.0f, 0.0);
  surface(ground, -10, 30, -10, 10, 0.0f);
  ground.connect(0.0f, 0.0f, 0.3f, 0.0f, kVehicleHeight);

  ground.reset(0.0f, 0.0f, 1.5);
  ground.add(1.2f, 0.0f, 0.2f, 1.5);
  ground.connect(0.0f, 0.0f, 0.3f, 0.0f, kVehicleHeight);
  float height;
  ASSERT_TRUE(ground.height(1.2f, 0.0f, 0.2f, height));
  EXPECT_NEAR(height, 0.2f, 0.01f);

  ground.reset(0.0f, 0.0f, 3.1);
  ground.add(1.2f, 0.0f, 0.2f, 3.1);
  ground.connect(0.0f, 0.0f, 0.3f, 0.0f, kVehicleHeight);
  EXPECT_FALSE(ground.height(1.2f, 0.0f, 0.2f, height));
}

TEST(GroundLayers, EmptyOrDisconnectedObservationsAreUnknown)
{
  GroundLayers ground(0.15f, 12.0f, 25.0);
  ground.reset(0.0f, 0.0f);
  surface(ground, 30, 35, -10, 10, 0.0f);
  ground.connect(0.0f, 0.0f, 0.28f, 0.0f, kVehicleHeight);
  float height;
  EXPECT_FALSE(ground.height(2.4f, 0.0f, 0.2f, height));
}

TEST(PassageReturns, SeparatesOverheadFromLowObstaclesInObliquePassage)
{
  using terrain_analysis::PassageReturn;
  const auto profiles = terrain_analysis::parsePassageProfiles(
    {10, 20, 10, 24, 0.35, 0.1, 3.9, 1.5, 2.0}, {0.10, 0.25, 0}, 0.246);
  Eigen::Isometry2d map_from_odom = Eigen::Isometry2d::Identity();
  map_from_odom.rotate(Eigen::Rotation2Dd(std::acos(-1.0) / 2.0));
  map_from_odom.pretranslate(Eigen::Vector2d(10.0, 20.0));
  std::vector<std::optional<terrain_analysis::PassageFloorAnchor>> origins;
  terrain_analysis::PassageReturns returns(profiles, map_from_odom, {1.2, 0.0, -0.12}, origins);
  float height = 0;
  EXPECT_EQ(returns.classify(1.6f, 0.10f, 0.14f, height), PassageReturn::overhead);
  EXPECT_EQ(returns.classify(1.6f, 0.10f, 0.119f, height), PassageReturn::obstacle);
  EXPECT_EQ(returns.classify(1.6f, 0.10f, -0.079f, height), PassageReturn::obstacle);
  EXPECT_EQ(returns.classify(1.6f, 0.10f, -0.11f, height), PassageReturn::floor);
  EXPECT_EQ(returns.classify(1.6f, 0.36f, 0.04f, height), PassageReturn::general);
  EXPECT_EQ(returns.classify(1.6f, 0.36f, 0.166f, height), PassageReturn::overhead);
  EXPECT_EQ(returns.classify(1.6f, 0.46f, 0.166f, height), PassageReturn::general);
  EXPECT_EQ(returns.classify(2.2f, 0.10f, 0.14f, height), PassageReturn::general);
  EXPECT_THROW(
    terrain_analysis::parsePassageProfiles(
      {10, 20, 10, 24, 0.35, 0.1, 3.9, 1.5, 2.0}, {0.10, 0.228, 0}, 0.246),
    std::invalid_argument);
}

TEST(PassageReturns, UsesTheLowerFloorWhenTheRobotIsOnTheApproachRamp)
{
  using terrain_analysis::PassageReturn;
  const auto profiles = terrain_analysis::parsePassageProfiles(
    {0, 0, 4, 0, 0.35, 0.1, 3.9, 2.5, 2.85},
    {0.0, 0.25, 2, 0.6, 0.20, 1.6, 0.0}, 0.246);
  std::vector<std::optional<terrain_analysis::PassageFloorAnchor>> origins;
  terrain_analysis::PassageReturns high(
    profiles, Eigen::Isometry2d::Identity(), {0.4, 0, 0.80}, origins);
  float height = 0;
  EXPECT_EQ(high.classify(2.6f, 0.0f, 0.85f, height), PassageReturn::overhead);
  EXPECT_EQ(high.classify(2.6f, 0.0f, 0.78f, height), PassageReturn::obstacle);
  EXPECT_EQ(high.classify(2.6f, 0.0f, 0.62f, height), PassageReturn::floor);
  // 坡脚时车底基准抬高，前面锁定的垂直原点仍可识别相同梁底。
  terrain_analysis::PassageReturns ramp(
    profiles, Eigen::Isometry2d::Identity(), {1.1, 0, 0.73}, origins);
  EXPECT_EQ(ramp.classify(2.6f, 0.0f, 0.85f, height), PassageReturn::overhead);
}

TEST(PassageReturns, ApproachRequiresMeasuredFloorAndRetainsLowObstacles)
{
  using terrain_analysis::PassageReturn;
  const auto profiles = terrain_analysis::parsePassageProfiles(
    {0, 0, 4, 0, 0.35, 0.1, 3.9, 1.8, 2.15}, {0.0, 0.26, 0}, 0.246);
  std::vector<std::optional<terrain_analysis::PassageFloorAnchor>> origins;
  terrain_analysis::PassageReturns returns(
    profiles, Eigen::Isometry2d::Identity(), {0.5, 0.48, 0.035}, origins);
  float height = 0.0f;
  EXPECT_EQ(returns.classify(2.0f, 0.0f, 0.26f, height), PassageReturn::general);
  struct Point {double x, y, z;};
  std::vector<Point> points;
  for (double x : {0.7, 1.0, 1.3, 1.6}) {
    for (double y : {-0.15, 0.0, 0.15}) {
      points.push_back({x, y, 0.0});
    }
  }
  returns.registerFloor(points);
  EXPECT_EQ(returns.classify(2.0f, 0.0f, 0.26f, height), PassageReturn::overhead);
  EXPECT_EQ(returns.classify(2.0f, 0.0f, 0.12f, height), PassageReturn::obstacle);
}

TEST(PassageReturns, CarriesTheEntryFloorOrientationThroughTheBeam)
{
  using terrain_analysis::PassageReturn;
  const auto profiles = terrain_analysis::parsePassageProfiles(
    {0, 0, 4, 0, 0.35, 1.6, 2.3, 1.8, 2.1}, {0, 0.26, 2, -1, 0, 5, 0}, 0.246);
  std::vector<std::optional<terrain_analysis::PassageFloorAnchor>> origins;
  const auto map = Eigen::Isometry2d::Identity();
  terrain_analysis::PassageReturns entry(profiles, map, {0, 0, 0}, origins, Eigen::Vector2d(
      -0.02,
      0));
  float height;
  EXPECT_EQ(entry.classify(2, 0, 0.22, height), PassageReturn::overhead);
  terrain_analysis::PassageReturns inside(profiles, map, {2, 0, -0.04}, origins);
  EXPECT_EQ(inside.classify(2, 0, 0.14, height), PassageReturn::obstacle);
}

TEST(PassageReturns, ObliqueAndElevatedApproachVerifiesFloorAndFiltersBeam)
{
  using terrain_analysis::PassageReturn;
  // 复现 RMUC 2027 通道 P4 剖面：车体在横向 2.15 m、高出洞口基准 0.20 m 的斜坡下坡接近。
  const auto profiles = terrain_analysis::parsePassageProfiles(
    {9.314, 3.85, 9.314, 1.70, 0.35, 0.906, 1.268, 0.915, 1.265},
    {0.0, 0.260, 4, -0.65, 0.030, 0.51, 0.0, 1.265, 0.180, 2.80, 0.140}, 0.246);
  std::vector<std::optional<terrain_analysis::PassageFloorAnchor>> origins;
  const Eigen::Isometry2d map = Eigen::Isometry2d::Identity();
  terrain_analysis::PassageReturns returns(profiles, map, {7.17, 3.67, 0.20}, origins);
  float height = 0.0f;
  // 未测量洞口地面前不盲滤梁底，且标记为未验证门洞供远场跳过。
  EXPECT_EQ(returns.classify(9.314f, 2.76f, 0.38f, height), PassageReturn::general);
  EXPECT_TRUE(returns.inUnverifiedPortal(9.314f, 2.76f));
  EXPECT_FALSE(returns.inUnverifiedPortal(9.314f, 3.60f));

  // 喂入洞口北侧入口地面回波（含部分上方杂波），外圈应仅按底面簇完成支撑面共识。
  struct Point {double x, y, z;};
  std::vector<Point> points;
  for (double along : {-0.20, 0.10, 0.40, 0.70}) {
    const double y = 3.85 - along;
    const double z = profiles[0].floorAt(along);
    for (double dx : {-0.15, 0.0, 0.15}) {
      points.push_back({9.314 + dx, y, z});
    }
    // 混入高处杂波，验证底面簇不被拉高。
    points.push_back({9.314, y, z + 0.22});
  }
  returns.registerFloor(points);
  EXPECT_FALSE(returns.inUnverifiedPortal(9.314f, 2.76f));
  // 门洞中心 along=1.09 -> y=2.76, floor≈0.138, 梁底≈0.398。
  const double portal_floor = profiles[0].floorAt(1.09);
  EXPECT_EQ(
    returns.classify(9.314f, 2.76f, static_cast<float>(portal_floor + 0.260), height),
    PassageReturn::overhead);
  EXPECT_EQ(
    returns.classify(9.314f, 2.76f, static_cast<float>(portal_floor + 0.120), height),
    PassageReturn::obstacle);
  EXPECT_EQ(
    returns.classify(9.314f, 2.76f, static_cast<float>(portal_floor + 0.005), height),
    PassageReturn::floor);
}

TEST(PassageReturns, RejectsFloorFromAnotherStoryOutsideVerticalWindow)
{
  using terrain_analysis::PassageReturn;
  const auto profiles = terrain_analysis::parsePassageProfiles(
    {0, 0, 4, 0, 0.35, 0.1, 3.9, 1.8, 2.15}, {0.0, 0.26, 0}, 0.246);
  std::vector<std::optional<terrain_analysis::PassageFloorAnchor>> origins;
  terrain_analysis::PassageReturns returns(
    profiles, Eigen::Isometry2d::Identity(), {1.0, 2.0, 1.20}, origins);
  struct Point {double x, y, z;};
  std::vector<Point> points;
  for (double x : {0.7, 1.0, 1.3, 1.6}) {
    for (double y : {-0.15, 0.0, 0.15}) {
      points.push_back({x, y, 0.0});
    }
  }
  returns.registerFloor(points);
  float height = 0.0f;
  EXPECT_EQ(returns.classify(2.0f, 0.0f, 0.26f, height), PassageReturn::general);
  EXPECT_TRUE(returns.inUnverifiedPortal(2.0f, 0.0f));
}

TEST(PassageReturns, ConnectedGroundSupportVerifiesFloorInBlindZoneApron)
{
  using terrain_analysis::PassageReturn;
  const auto profiles = terrain_analysis::parsePassageProfiles(
    {9.314, 3.85, 9.314, 1.70, 0.35, 0.906, 1.268, 0.915, 1.265},
    {0.0, 0.260, 4, -0.65, 0.030, 0.51, 0.0, 1.265, 0.180, 2.80, 0.140}, 0.246);
  GroundLayers ground(0.15f, 8.0f, 25.0);
  ground.reset(9.72f, 1.39f, 1.0);
  for (double y = 1.1; y <= 2.45; y += 0.15) {
    const double along = 3.85 - y;
    const float z = static_cast<float>(profiles[0].floorAt(along));
    for (double x = 8.9; x <= 10.1; x += 0.15) {
      ground.add(static_cast<float>(x), static_cast<float>(y), z, 1.0);
    }
  }
  const float robot_z = static_cast<float>(profiles[0].floorAt(3.85 - 1.39));
  ground.connect(9.72f, 1.39f, robot_z + 0.21f, robot_z, 0.246f);

  std::vector<std::optional<terrain_analysis::PassageFloorAnchor>> origins;
  terrain_analysis::PassageReturns returns(
    profiles, Eigen::Isometry2d::Identity(), {9.72, 1.39, robot_z}, origins);
  float height = 0.0f;
  EXPECT_TRUE(returns.inUnverifiedPortal(9.314f, 2.60f));
  returns.registerFloorFromSupport(ground);
  EXPECT_FALSE(returns.inUnverifiedPortal(9.314f, 2.60f));
  const double portal_floor = profiles[0].floorAt(3.85 - 2.60);
  EXPECT_EQ(
    returns.classify(9.20f, 2.60f, static_cast<float>(portal_floor + 0.260), height),
    PassageReturn::overhead);
  EXPECT_EQ(
    returns.classify(9.20f, 2.60f, static_cast<float>(portal_floor + 0.120), height),
    PassageReturn::obstacle);
}

}  // namespace
