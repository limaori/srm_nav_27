#include "gtest/gtest.h"
#include "terrain_analysis/slope_support.hpp"

TEST(SlopeSupport, UsesNearbyRampReturnsWithoutHidingStep)
{
  for (const double voxel_size : {0.2, 0.4}) {
    terrain_analysis::SlopeSupport support(25.0, voxel_size, 51);
    support.reset(0.0f, 0.0f);
    const float gradient = static_cast<float>(std::tan(23.0 * std::acos(-1.0) / 180.0));
    for (int i = -5; i <= 2; ++i) {
      const float x = i * 0.1f;
      support.add(x, 0.0f, gradient * x);
    }
    EXPECT_LT(support.obstacle_height(0.2f, 0.0f, gradient * 0.2f, 0.16f), 0.02f);
    EXPECT_GT(support.obstacle_height(0.2f, 0.0f, gradient * 0.2f + 0.2f, 0.25f), 0.1f);
    EXPECT_FLOAT_EQ(support.obstacle_height(0.2f, 0.0f, -0.2f, -0.2f), -0.2f);
    support.reset(0.0f, 0.0f);
    EXPECT_FLOAT_EQ(support.obstacle_height(0.2f, 0.0f, 0.2f, 0.2f), 0.2f);
  }
}

TEST(SlopeSupport, KeepsStepWhenTheFootIsOccluded)
{
  terrain_analysis::SlopeSupport support(25.0, 0.4, 101);
  support.reset(0.0f, 0.0f);
  support.add(-0.36f, 0.0f, 0.0f);
  support.add(-0.27f, 0.12f, 0.0f);
  support.add(0.0f, 0.0f, 0.2f);
  EXPECT_FLOAT_EQ(support.obstacle_height(0.0f, 0.0f, 0.2f, 0.2f), 0.2f);
}
