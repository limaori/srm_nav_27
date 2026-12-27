// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include "GimbalWorldRate.hh"
#include "PassageAlignment.hh"

#include <gtest/gtest.h>

using srm27::gazebo::systems::GimbalWorldRate;

TEST(PassageAlignment, TenDegreesStillRequiresSlowingAndChecksPredictedError)
{
  using srm27::gazebo::systems::passageHeadingAligned;
  constexpr double deg = M_PI / 180.0;
  for (const double sign : {-1.0, 1.0}) {
    EXPECT_TRUE(passageHeadingAligned(sign * 10.0 * deg, 0.0, false));
    EXPECT_FALSE(passageHeadingAligned(sign * 10.01 * deg, 0.0, true));
    EXPECT_FALSE(passageHeadingAligned(sign * 9.0 * deg, sign * 0.16, false));
    EXPECT_TRUE(passageHeadingAligned(sign * 9.0 * deg, sign * 0.2, true));
    EXPECT_FALSE(passageHeadingAligned(sign * 9.0 * deg, -sign * 0.2, true));
  }
}

TEST(GimbalWorldRate, SmoothHandoffToPassageAndBack)
{
  constexpr double dt = 1.0 / 300.0;
  constexpr double spin = -150.0 * M_PI / 180.0;
  for (const double initial : {-3.13, -1.2, 0.0, 1.6, 3.13}) {
    GimbalWorldRate servo;
    for (int i = 0; i < 100; ++i) {
      servo.spin(spin, 8.0, dt);
    }
    double previous = servo.spin(spin, 8.0, dt) + 8.0;
    ASSERT_NEAR(previous, spin, 1.e-9);
    double error = initial;
    for (int i = 0; i < 600; ++i) {
      const double chassis = std::max(0.0, 8.0 - 24.0 * i * dt);
      const double joint = servo.align(error, false, chassis, dt);
      const double rate = chassis + joint;
      ASSERT_LE(std::abs(joint), 12.0);
      ASSERT_LE(std::abs(rate), std::abs(spin) + 1.e-9);
      ASSERT_LE(std::abs(rate - previous), 32.0 * dt + 1.e-9);
      error = std::remainder(error - dt * joint, 2.0 * M_PI);
      previous = rate;
    }
    EXPECT_NEAR(error, 0.0, 0.002);
    EXPECT_NEAR(previous, 0.0, 0.08);
    // 开始底盘转向后，已折叠关节不再追踪对地航向。
    for (const double chassis : {0.0, 3.0, 8.0, -8.0, -3.0, 0.0}) {
      const double joint = servo.align(error, true, chassis, dt);
      ASSERT_NEAR(joint, 0.0, 0.08);
      error -= dt * joint;
      previous = chassis + joint;
    }
    for (int i = 0; i < 100; ++i) {
      const double chassis = 8.0 * i / 99.0;
      const double rate = servo.spin(spin, chassis, dt) + chassis;
      ASSERT_LE(std::abs(rate - previous), 32.0 * dt + 1.e-9);
      previous = rate;
    }
    EXPECT_NEAR(previous, spin, 1.e-9);
  }
}

TEST(GimbalWorldRate, FoldedJointStaysInToleranceWhileChassisBrakesAndResumes)
{
  GimbalWorldRate servo;
  constexpr double dt = 0.002;
  double error = 0.0019;
  for (const double start : {-3.4, 3.4}) {
    for (int i = 0; i < 100; ++i) {
      const double rate = std::copysign(std::max(0.0, std::abs(start) - 24.0 * i * dt), start);
      const double joint = servo.align(error, true, rate, dt);
      error -= dt * joint;
      ASSERT_LT(std::abs(error), 0.002);
      ASSERT_LT(std::abs(joint), 0.08);
    }
  }
}
