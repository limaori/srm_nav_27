// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include "ObstacleMotion.hh"

#include <gtest/gtest.h>

using srm27::gazebo::systems::ObstacleMotion;
using Vec = ignition::math::Vector2d;

TEST(ObstacleMotion, ReproducibleWithIndependentSeeds)
{
  EXPECT_FALSE(ObstacleMotion::supported("invalid"));
  for (const auto mode : {"classic", "patrol", "wander", "stop_go"}) {
    SCOPED_TRACE(mode);
    ASSERT_TRUE(ObstacleMotion::supported(mode));
    ObstacleMotion a(mode, 2700, {0, 0}, {4, 2}, 3.);
    ObstacleMotion b(mode, 2700, {0, 0}, {4, 2}, 3.);
    ObstacleMotion c(mode, 2701, {0, 0}, {4, 2}, 3.);
    Vec pos(1., .5), other = pos;
    double deviation = 0.;
    for (int i = 0; i < 6000; ++i) {
      const Vec velocity = a.step(pos, .003);
      EXPECT_EQ(velocity, b.step(pos, .003));
      EXPECT_EQ(velocity, a.step(pos, 0.));  // Pausing Gazebo consumes no RNG or dwell time.
      pos += velocity * .003;
      other += c.step(other, .003) * .003;
      deviation = std::max(deviation, pos.Distance(other));
    }
    EXPECT_GT(deviation, .2);
  }
}

TEST(ObstacleMotion, CruisesAndTurnsOnNarrowAndOpenGround)
{
  constexpr double dt = 1. / 300.;
  for (const std::string mode : {"patrol", "wander", "stop_go"}) {
    for (const Vec & hi : {Vec(.73, 3.78), Vec(4.32, 3.8)}) {
      for (const double speed : {1., 3.}) {
        SCOPED_TRACE(mode + " speed=" + std::to_string(speed) + " width=" + std::to_string(hi.X()));
        ObstacleMotion car(mode, 2702, {0, 0}, hi, speed);
        Vec pos = hi * .15, last(0, 0), low = pos, high = pos, heading(0, 0);
        int at_cruise = 0, stops = 0, still = 0;
        int legs = 0, reversals = 0;
        double swept = 0.;
        for (int i = 0; i < 36000; ++i) {
          const Vec v = car.step(pos, dt);
          ASSERT_LE(v.Length(), speed + 1.e-8);
          ASSERT_LE(v.Distance(last), 12. * dt + 1.e-8);
          if (v.Length() > speed * .99) {++at_cruise;}
          // A short side of a narrow loop may never reach 3 m/s. Sample
          // each new leg at 0.85 m/s so those two turns remain distinct.
          if (last.Length() < .85 && v.Length() >= .85) {
            const auto next = v.Normalized();
            if (heading.Dot(next) < -std::sqrt(.75)) {++reversals;}  // > 150 degrees
            ++legs;
            heading = next;
          }
          if (v.Length() < .001) {
            ++still;
            ASSERT_LE(still * dt, 1.81);
          } else {
            if (still * dt > .4) {++stops;}
            still = 0;
          }
          const Vec rel = pos - hi * .5;
          swept += (rel.X() * v.Y() - rel.Y() * v.X()) * dt;
          pos += v * dt;
          low.Min(pos);
          high.Max(pos);
          last = v;
        }
        EXPECT_GT(at_cruise, 900);
        EXPECT_GT(legs, 12);
        EXPECT_LT(reversals * 4, legs - 1);
        EXPECT_GE(low.X(), 0.);
        EXPECT_GE(low.Y(), 0.);
        EXPECT_LE(high.X(), hi.X());
        EXPECT_LE(high.Y(), hi.Y());
        EXPECT_GT(high.X() - low.X(), hi.X() * .6);
        EXPECT_GT(high.Y() - low.Y(), hi.Y() * .6);
        if (mode == "patrol") {
          // A back-and-forth line sweeps zero net area. A patrol makes many laps.
          EXPECT_GT(std::abs(swept), 4. * hi.X() * hi.Y());
        }
        if (mode == "stop_go") {
          EXPECT_GE(stops, 3);
        } else {
          EXPECT_EQ(stops, 0);
        }
      }
    }
  }
}

TEST(ObstacleMotion, NarrowPatrolStaysWithinTheRmulCentreLane)
{
  // Same start, speed and integration step as the third RMUL patrol car.
  const Vec lo(6.43, 1.19), hi(7.16, 4.97);
  constexpr double dt = .003333334;
  for (const unsigned seed : {2u, 2702u, 3073u, 4294967293u}) {
    SCOPED_TRACE(seed);
    ObstacleMotion car("patrol", seed, lo, hi, 3.);
    Vec pos(7.04, 1.50);
    for (int i = 0; i < 36000; ++i) {
      pos += car.step(pos, dt) * dt;
      ASSERT_GE(pos.X(), lo.X());
      ASSERT_LE(pos.X(), hi.X());
      ASSERT_GE(pos.Y(), lo.Y());
      ASSERT_LE(pos.Y(), hi.Y());
    }
  }
}

TEST(ObstacleMotion, AlignsWithCarpetAfterRollWithoutDrivingYaw)
{
  using ignition::math::Quaterniond;
  using ignition::math::Vector3d;
  for (const auto mode : {"patrol", "wander", "stop_go"}) {
    ObstacleMotion car(mode, 2702, {0, 0}, {1, 3}, 3.);
    for (double slope : {0., -.02619, .02619}) {
      const auto level = Quaterniond(std::atan(slope), 0., 0.) * Quaterniond(0., 0., 1.7);
      EXPECT_LT(car.levelingRate(level, slope).Length(), 1.e-9);
      auto pose = level * Quaterniond(-.35, .17, 0.);
      for (int i = 0; i < 500; ++i) {
        const auto rate = car.levelingRate(pose, slope);
        ASSERT_LE(rate.Length(), 1.5 + 1.e-9);
        ASSERT_DOUBLE_EQ(rate.Z(), 0.);
        pose *= Quaterniond(rate.Normalized(), .002 * rate.Length());
      }
      const auto up = pose.RotateVector(Vector3d::UnitZ);
      EXPECT_LT(up.Distance(level.RotateVector(Vector3d::UnitZ)), 1.e-4);
    }
  }
  ObstacleMotion classic("classic", 2702, {0, 0}, {1, 3}, 3.);
  EXPECT_EQ(classic.levelingRate(Quaterniond(.2, 0., 0.), .02619), Vector3d::Zero);
}

TEST(ObstacleMotion, RespectsImpactAndContinuedFallOnBothSlopes)
{
  using ignition::math::Vector3d;
  for (const auto mode : {"patrol", "wander", "stop_go"}) {
    ObstacleMotion car(mode, 2701, {0, 0}, {4, 4}, 3.);
    for (double slope : {0., -.02619, .02619}) {
      const Vec target(1.8, 2.4);
      const Vector3d cruise(1.8, 2.4, slope * 2.4);
      EXPECT_EQ(car.driveVelocity(target, cruise, slope, .002), cruise);
      const auto stalled = car.driveVelocity(target, Vector3d::Zero, slope, .002);
      EXPECT_NEAR(std::hypot(stalled.X(), stalled.Y()), .03, 1.e-9);
      EXPECT_NEAR(stalled.Z(), stalled.Y() * slope, 1.e-9);
      auto measured = cruise;
      double height = .56;
      for (int i = 0; i < 175; ++i) {
        const auto command = car.driveVelocity(target, measured, slope, .002);
        measured = command - Vector3d(0., 0., 9.81 * .002);
        height += (measured.Z() - measured.Y() * slope) * .002;
      }
      EXPECT_LT(height, 0.);  // 0.56 m free fall takes less than 0.35 s.
    }
  }
  ObstacleMotion classic("classic", 2701, {0, 0}, {4, 4}, 3.);
  EXPECT_EQ(classic.driveVelocity({0., 3.}, {0., 0., -1.}, .02, .002), Vector3d(0., 3., .06));
}

TEST(ObstacleMotion, BlockedCarRetargetsWithoutReadingContactOrAdvancingOnPause)
{
  for (const std::string mode : {"patrol", "wander", "stop_go", "classic"}) {
    SCOPED_TRACE(mode);
    ObstacleMotion car(mode, 2701, {0, 0}, {4, 4}, 3.);
    const Vec pos(.5, .5);
    Vec previous = car.step(pos, .002);
    const auto initial = previous.Normalized();
    bool changed = false;
    for (int i = 1; i <= 1600; ++i) {
      const auto jitter = Vec(0., i % 2 ? .003 : -.003);
      const Vec v = car.step(pos + jitter, .002);
      ASSERT_LE(v.Distance(previous), .024 + 1.e-8);
      ASSERT_EQ(v, car.step(pos + jitter, 0.));
      previous = v;
      if (v.Length() > .5 && v.Normalized().Dot(initial) < .99) {changed = true;}
      if (i < 500) {ASSERT_FALSE(changed);}
    }
    EXPECT_EQ(changed, mode != "classic");
  }
}
