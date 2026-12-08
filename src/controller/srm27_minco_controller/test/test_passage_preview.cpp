// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <initializer_list>
#include <utility>

#include "srm27_minco_controller/passage_preview.hpp"
#include "srm27_minco_controller/passage_progress.hpp"

namespace
{

using srm27_map_core::parsePassages;
using srm27_minco_controller::PassageEgress;
using srm27_minco_controller::PassagePhase;
using srm27_minco_controller::PassagePreview;
using srm27_minco_controller::PassageProgress;
using srm27_minco_controller::previewPassage;

nav_msgs::msg::Path path(std::initializer_list<Eigen::Vector2d> coordinates)
{
  nav_msgs::msg::Path out;
  for (const auto & point : coordinates) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = point.x();
    pose.pose.position.y = point.y();
    out.poses.push_back(pose);
  }
  return out;
}

TEST(PassagePreview, InclinedAndReverse)
{
  const auto lanes = parsePassages({2, 1, 4, 3, 0.35, 0.1, 2.7, 1.3, 1.6});
  const auto & lane = lanes.front();
  const auto a = lane.point(-0.8);
  const auto b = lane.point(3.6);
  const auto east = previewPassage(path({a, b}), lanes, a);
  ASSERT_TRUE(east);
  EXPECT_EQ(east->direction, 1);
  EXPECT_NEAR(east->distance, 0.9, 0.03);
  const auto west = previewPassage(path({b, a}), lanes, b);
  ASSERT_TRUE(west);
  EXPECT_EQ(west->direction, -1);
  EXPECT_NEAR(west->distance, 0.9, 0.03);
}

TEST(PassagePreview, SkipsPassingByAndTurningBeforeTheFarPortal)
{
  const auto lanes = parsePassages({1, 1, 3, 1, 0.35, 0, 2, 0.7, 1.2});
  EXPECT_FALSE(previewPassage(path({{0, 0.55}, {4, 0.55}}), lanes, {0, 0.55}));
  EXPECT_FALSE(previewPassage(path({{2, 0}, {2, 2}}), lanes, {2, 0.5}));
  EXPECT_FALSE(previewPassage(path({{0, 1}, {1.95, 1}, {1.95, 0}, {4, 0}}), lanes, {0, 1}));
  EXPECT_FALSE(previewPassage(path({{0, 1}, {1.95, 1}, {0, 1}}), lanes, {0, 1}));
  EXPECT_FALSE(previewPassage(path({{0, 1}, {4, 1}}), lanes, {3.4, 1}));
}

TEST(PassageFootprint, AxialBrakingDoesNotConsumeSideClearance)
{
  const Eigen::Vector2d axle(1.0, 0.0);
  const Eigen::Vector2d body(0.30, 0.30);
  const Eigen::Vector2d braking(0.10, 0.0);
  EXPECT_FALSE(srm27_map_core::intersectsCell({0.2, 0.329}, axle, body, 0.025, braking));
  EXPECT_TRUE(srm27_map_core::intersectsCell({0.2, 0.324}, axle, body, 0.025, braking));
  EXPECT_TRUE(srm27_map_core::intersectsCell({0.42, 0.0}, axle, body, 0.025, braking));
  EXPECT_FALSE(srm27_map_core::intersectsCell({0.43, 0.0}, axle, body, 0.025, braking));
}

TEST(PassageFootprint, TransitionExtendsOnlyAlongTheOrientedAxis)
{
  const auto lanes = parsePassages({2, 1, 4, 3, 0.35, 0.1, 2.7, 1.3, 1.6});
  const auto & lane = lanes.front();
  EXPECT_FALSE(lane.contains(lane.point(lane.length + 0.15)));
  EXPECT_TRUE(lane.contains(lane.point(lane.length + 0.15), 0.20));
  EXPECT_TRUE(lane.contains(lane.point(-0.15), 0.20));
  EXPECT_FALSE(lane.contains(lane.point(-0.15, 0.36), 0.20));
}

TEST(PassageFootprint, CalibratedChamferClearsTheLipUntilTheBodySweepsIntoIt)
{
  const Eigen::Vector2d axle(1.0, 0.0);
  const Eigen::Vector2d body(0.30, 0.30);
  const Eigen::Vector2d lip(0.32, 0.31);
  const auto intersects = srm27_map_core::intersectsCell;
  EXPECT_TRUE(intersects(lip, axle, body, 0.025, Eigen::Vector2d::Zero(), 0.0));
  EXPECT_FALSE(intersects(lip, axle, body, 0.025, Eigen::Vector2d::Zero(), 0.05));
  EXPECT_TRUE(intersects(lip, axle, body, 0.025, {0.04, 0.0}, 0.05));
}

TEST(PassageFootprint, RearSideOverlapAllowsForwardSeparationButBlocksFrontOrLateralApproach)
{
  const Eigen::Vector2d axle(1.0, 0.0);
  const Eigen::Vector2d body(0.30, 0.30);
  constexpr double half_cell = 0.025;
  constexpr double corner_cut = 0.05;
  // 复现 P2 卡死现场：障碍格在车尾南侧 (+0.14, -0.302)，沿 -x 前进严格脱离该格。
  EXPECT_TRUE(srm27_minco_controller::increasingSeparation(
    {0.14, -0.302}, axle, body, {-0.25, 0.0}, half_cell, corner_cut));
  // 向障碍格同侧横向逼近时禁止通过。
  EXPECT_FALSE(srm27_minco_controller::increasingSeparation(
    {0.14, -0.302}, axle, body, {-0.25, -0.05}, half_cell, corner_cut));
  // 车前侧边障碍 (-0.14, -0.302) 沿 -x 前进会加剧侵入，必须拦截。
  EXPECT_FALSE(srm27_minco_controller::increasingSeparation(
    {-0.14, -0.302}, axle, body, {-0.25, 0.0}, half_cell, corner_cut));
  // 尚未重叠的新障碍格（在车前外部）始终拦截。
  EXPECT_FALSE(srm27_minco_controller::increasingSeparation(
    {-0.40, 0.0}, axle, body, {-0.25, 0.0}, half_cell, corner_cut));
}

TEST(PassageLatch, EntryFunnelAvoidsHandoffDeadZoneWithoutLatchingBehindSideWalls)
{
  constexpr double wall_entry = 0.0;
  constexpr double half_width = 0.35;
  constexpr double approach = 1.10;
  // 洞口前过渡漏斗内（0.35 < |y| <= 0.55）应立即接管，避免 MINCO 净空截断死锁。
  EXPECT_TRUE(
    srm27_minco_controller::shouldLatchPassage(-0.30, -0.45, wall_entry, half_width, approach));
  EXPECT_TRUE(
    srm27_minco_controller::shouldLatchPassage(0.0, 0.52, wall_entry, half_width, approach));
  // 超过入口漏斗横向边界或仍在远处时保持常规规划。
  EXPECT_FALSE(
    srm27_minco_controller::shouldLatchPassage(-0.30, -0.60, wall_entry, half_width, approach));
  EXPECT_FALSE(
    srm27_minco_controller::shouldLatchPassage(-1.00, -0.45, wall_entry, half_width, approach));
  EXPECT_FALSE(
    srm27_minco_controller::shouldLatchPassage(-1.20, 0.0, wall_entry, half_width, approach));
  // 已深入侧壁范围后，不允许隔着侧墙锁存。
  EXPECT_FALSE(
    srm27_minco_controller::shouldLatchPassage(0.20, -0.45, wall_entry, half_width, approach));
  EXPECT_TRUE(
    srm27_minco_controller::shouldLatchPassage(0.20, -0.30, wall_entry, half_width, approach));
}

TEST(PassageEgress, HandsBackOutgoingRouteAndRejectsStaleReentry)
{
  const auto lanes = parsePassages({1, 1, 3, 1, 0.35, 0, 2, 0.7, 1.2});
  const auto & lane = lanes.front();
  const PassageEgress egress{{0.0, 0, 1}, 6, 4.0};
  const PassagePreview reverse{0.15, 0, -1};
  EXPECT_FALSE(egress.waitForPlan(std::nullopt, lane, {4, 1}, 6, 3.2));
  EXPECT_TRUE(egress.waitForPlan(reverse, lane, {4, 1}, 6, 3.2));
  EXPECT_TRUE(egress.waitForPlan(reverse, lane, {4, 1}, 7, 3.2));
  EXPECT_FALSE(egress.waitForPlan(std::nullopt, lane, {4, 1}, 7, 3.2));
  EXPECT_FALSE(egress.waitForPlan(reverse, lane, {0, 1}, 7, 3.2));
  EXPECT_FALSE(egress.waitForPlan(reverse, lane, {4, 1}, 7, 4.0));
}

TEST(PassageMotionCheck, RejectsReverseLidarJumpUntilFreshWheelConsistentFrames)
{
  srm27_minco_controller::PassageMotionCheck check;
  EXPECT_TRUE(check.observe(0.0, 1.0, 0.4, 7.0));
  EXPECT_TRUE(check.observe(0.02, 1.05, 0.4, 7.0));
  EXPECT_FALSE(check.observe(-0.17, 1.10, 0.4, 7.0));
  EXPECT_FALSE(check.observe(-0.17, 1.10, 0.4, 7.0));
  EXPECT_FALSE(check.observe(0.06, 1.15, 0.4, 7.0));
  EXPECT_FALSE(check.observe(0.08, 1.20, 0.4, 7.0));
  EXPECT_TRUE(check.observe(0.105, 1.26, 0.4, 7.0));
}

TEST(PassageProgress, CommitAndHoldToClearanceOfRear)
{
  PassageProgress progress;
  progress.begin(-0.6, 0.0);
  EXPECT_EQ(progress.step(0.0, -0.35, 0.0, 2.0, false, true, 0.1), PassagePhase::align);
  EXPECT_EQ(progress.step(0.0, -0.35, 0.0, 2.0, true, false, 0.2), PassagePhase::align);
  EXPECT_EQ(progress.step(0.0, -0.35, 0.0, 2.0, true, true, 0.3), PassagePhase::traverse);
  EXPECT_EQ(progress.step(1.8, -0.35, 0.0, 2.0, false, true, 0.4), PassagePhase::traverse);
  EXPECT_EQ(progress.step(2.0, -0.35, 0.0, 2.0, true, true, 0.5), PassagePhase::clear);
}

TEST(PassageProgress, BlockedAfterCommitRequiresReverseBeyondEntry)
{
  PassageProgress progress;
  progress.begin(0.0, 0.0);
  EXPECT_EQ(progress.step(0.0, -0.35, 0.0, 2.0, true, true, 0.1), PassagePhase::traverse);
  EXPECT_EQ(progress.step(0.2, -0.35, 0.0, 2.0, true, false, 0.5), PassagePhase::traverse);
  EXPECT_EQ(progress.step(0.2, -0.35, 0.0, 2.0, true, false, 1.8), PassagePhase::reverse);
  EXPECT_EQ(progress.step(-0.05, -0.35, 0.0, 2.0, true, true, 2.5), PassagePhase::reverse);
  EXPECT_EQ(progress.step(-0.13, -0.35, 0.0, 2.0, true, true, 2.8), PassagePhase::blocked);
}

TEST(PassageProgress, IsolatedLiveObstacleGetsABoundedStoppedObservationWindow)
{
  PassageProgress progress;
  progress.begin(0.0, 0.0);
  ASSERT_EQ(progress.step(0.0, -0.35, 0.0, 2.0, true, true, 0.1), PassagePhase::traverse);
  ASSERT_EQ(progress.step(0.3, -0.35, 0.0, 2.0, true, false, 0.5, true), PassagePhase::traverse);
  EXPECT_EQ(progress.step(0.3, -0.35, 0.0, 2.0, true, false, 3.5, true), PassagePhase::traverse);
  EXPECT_EQ(progress.step(0.4, -0.35, 0.0, 2.0, true, true, 4.1), PassagePhase::traverse);
  // 中间已恢复通畅，新占用必须重新取得连续观测时间。
  EXPECT_EQ(progress.step(0.4, -0.35, 0.0, 2.0, true, false, 8.4, true), PassagePhase::traverse);
  EXPECT_EQ(progress.step(0.4, -0.35, 0.0, 2.0, true, false, 12.7, true), PassagePhase::reverse);
}

TEST(PassageProgress, StalledEntryReleasesAndAllowsNewSession)
{
  PassageProgress progress;
  progress.begin(-0.6, 0.0);
  EXPECT_EQ(progress.step(-0.6, -0.35, 0.0, 2.0, true, false, 4.2), PassagePhase::blocked);
  progress.begin(-0.5, 5.0);
  EXPECT_EQ(progress.step(0.01, -0.35, 0.0, 2.0, true, true, 5.5), PassagePhase::traverse);
}

TEST(PassageProgress, StalledReverseTimesOutToBlockedInsteadOfDeadlocking)
{
  PassageProgress progress;
  progress.begin(0.5, 0.0);
  // 入口对齐超时后因已过 entry 进入 reverse；若持续无法后退，5 s 后必须转为 blocked 释放锁存。
  EXPECT_EQ(progress.step(0.5, -0.35, 0.0, 2.0, false, false, 4.1), PassagePhase::reverse);
  EXPECT_EQ(progress.step(0.5, -0.35, 0.0, 2.0, false, false, 8.9), PassagePhase::reverse);
  EXPECT_EQ(progress.step(0.5, -0.35, 0.0, 2.0, false, false, 9.2), PassagePhase::blocked);
}

}  // namespace
