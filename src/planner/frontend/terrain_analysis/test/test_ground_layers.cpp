#include <cmath>
#include <limits>

#include "gtest/gtest.h"
#include "terrain_analysis/ground_layers.hpp"

namespace
{

using terrain_analysis::GroundLayers;
constexpr float kVehicleHeight = 0.39f;

void surface(GroundLayers & ground, int x0, int x1, int y0, int y1, float z, float slope = 0)
{
  for (int ix = x0; ix <= x1; ++ix) {
    for (int iy = y0; iy <= y1; ++iy) {
      const float x = 0.075f * ix, y = 0.075f * iy;
      ground.add(x, y, z + x * slope);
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

}  // namespace
