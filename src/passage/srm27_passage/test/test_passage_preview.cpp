// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include "nav2_costmap_2d/costmap_2d.hpp"

#include <initializer_list>
#include <utility>

#include "srm27_passage/passage_executor.hpp"
#include "srm27_passage/passage_preview.hpp"
#include "srm27_passage/passage_progress.hpp"
#include "srm27_passage/passage_walls.hpp"

namespace
{

using srm27_passage::PassageEgress;
using srm27_passage::PassagePhase;
using srm27_passage::PassagePreview;
using srm27_passage::PassageProgress;
using srm27_passage::increasingSeparation;
using srm27_passage::intersectsCell;
using srm27_passage::nearPassageEntry;
using srm27_passage::parsePassages;
using srm27_passage::passageHeading;
using srm27_passage::passageEntrySettled;
using srm27_passage::passageTurnBackoff;
using srm27_passage::passageNeedsStagingRetreat;
using srm27_passage::passageStagingDirection;
using srm27_passage::passageTurnMayBegin;
using srm27_passage::previewPassage;
using srm27_passage::shouldLatchPassage;
using srm27_passage::shouldScanPassageWalls;

TEST(PassageApproach, ClearTurnRadiusWithoutBackingThroughThePortal)
{
  const auto retreat = [](double s, double error, double speed, double yaw_rate) {
      return passageTurnBackoff(s, -2.54, 0.369, 0.495, error, speed, yaw_rate);
    };
  EXPECT_NEAR(retreat(-2.658, 0.04, 0.15, 0.05), 0.108, 1.e-6);
  EXPECT_EQ(retreat(-2.74, 0.04, 0.15, 0.05), 0.0);
  EXPECT_EQ(retreat(-2.52, 0.04, 0.15, 0.05), 0.0);
  EXPECT_EQ(retreat(-2.658, 0.32, 0.15, 0.05), 0.0);
  EXPECT_EQ(retreat(-2.658, 0.04, 1.0, 0.05), 0.0);
  EXPECT_EQ(retreat(-2.658, 0.04, 0.15, 2.4), 0.0);
  EXPECT_GT(passageTurnBackoff(0.08, 0.19, 0.369, 0.495, -0.02, 0.12, -0.1), 0.0);
  // RMUC 4 号洞反向，中心离门柱 0.275 m。已压头可以沿原姿态退出，未压头不能放宽。
  EXPECT_EQ(passageTurnBackoff(-1.543, -1.697, 0.369, 0.495, 0.04, 0.01, 0.0), 0.0);
  EXPECT_NEAR(passageTurnBackoff(-1.543, -1.697, 0.369, 0.495, 0.04, 0.01, 0.0, true),
    0.380, 1e-6);
  EXPECT_EQ(passageTurnBackoff(-1.30, -1.697, 0.369, 0.495, 0.04, 0.01, 0.0, true), 0.0);
}

TEST(PassageApproach, BrakeBeforeObliqueApproachConsumesTurningRoom)
{
  using srm27_passage::brakingIntoPassage;
  for (const double side : {-1.0, 1.0}) {
    EXPECT_TRUE(brakingIntoPassage(0.50, side * 0.71, 0.08, -side * 0.43, 0.35, 0.555));
    EXPECT_FALSE(brakingIntoPassage(0.50, side * 0.71, 0.08, side * 0.43, 0.35, 0.555));
    EXPECT_FALSE(brakingIntoPassage(0.50, side * 0.71, 0.08, -side * 0.10, 0.35, 0.555));
    EXPECT_FALSE(brakingIntoPassage(0.90, side * 0.71, 0.08, -side * 0.43, 0.35, 0.555));
  }
}

TEST(PassageApproach, AccountForLateralStoppingAndBothWallEstimates)
{
  EXPECT_TRUE(passageEntrySettled(-0.010, 0.02, 0.15, 4.0, 0.043, 0.020));
  EXPECT_FALSE(passageEntrySettled(0.020, 0.12, 0.15, 4.0, 0.043, 0.0));
  EXPECT_FALSE(passageEntrySettled(-0.020, -0.12, 0.15, 4.0, 0.043, 0.0));
  EXPECT_FALSE(passageEntrySettled(0.018, 0.0, 0.15, 4.0, 0.043, 0.018));
  EXPECT_FALSE(passageEntrySettled(0.025, 0.0, 0.15, 4.0, 0.029, 0.0));
  EXPECT_FALSE(passageEntrySettled(0.0, 0.0, 0.15, 0.0, 0.043, 0.0));
}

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

TEST(PassagePreview, BothEntrancesRequireLocalApproachBeforeTakingOverSpin)
{
  const auto lanes = parsePassages({2.55, 7.76, 5.05, 7.76, 0.35, 0.38856, 2.11144, 1.075, 1.425});
  const auto & lane = lanes.front();
  for (const int dir : {-1, 1}) {
    const double entry = dir > 0 ? lane.wall_begin : lane.wall_end;
    const auto far = lane.point(entry - dir * 2.0);
    const auto near = lane.point(entry - dir * 1.30, 0.10);
    const auto preview = previewPassage(path({far, lane.point(entry + dir * 3.0)}), lanes, far);
    ASSERT_TRUE(preview);
    EXPECT_EQ(preview->direction, dir);
    EXPECT_TRUE(nearPassageEntry(lane, dir, far, 0.0));
    EXPECT_FALSE(nearPassageEntry(lane, dir, far, 1.35));
    EXPECT_FALSE(nearPassageEntry(lane, dir, lane.point(entry - dir * 1.30, 0.5), 1.35));
    EXPECT_TRUE(nearPassageEntry(lane, dir, near, 1.35));
    EXPECT_FALSE(nearPassageEntry(lane, -dir, near, 1.35));
  }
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

TEST(PassagePreview, LongRampTunnelAndSlantedEntryPreviewEarly)
{
  // 复现 RMUC 5.8 m 长坡洞（P2），在洞口外 3.8 m 处即可提前触发一档预告，给足下位机停旋与压云台时间。
  const auto lanes = parsePassages({10.05, 13.959, 15.85, 13.959, 0.35, -0.068, 5.349, 2.849, 3.199});
  const auto & lane = lanes.front();
  const auto start = lane.point(-3.8, 0.30);
  const auto mid = lane.point(0.2, 0.25);
  const auto end = lane.point(6.5, 0.0);
  const auto preview = previewPassage(path({start, mid, end}), lanes, start);
  ASSERT_TRUE(preview);
  EXPECT_EQ(preview->direction, 1);
  EXPECT_LE(preview->distance, 3.9);
}

TEST(PassagePreview, GoalTerminatingInsidePortalTriggersPreview)
{
  const auto lanes = parsePassages({1, 1, 3, 1, 0.35, 0, 2, 0.7, 1.2});
  // 目标落在梁下内部（x=1.95 -> along=0.95 >= portal_begin + 0.10），路径在通道内终止而非拐出。
  const auto preview = previewPassage(path({{0, 1}, {1.95, 1}}), lanes, {0, 1});
  ASSERT_TRUE(preview);
  EXPECT_EQ(preview->direction, 1);
  EXPECT_NEAR(preview->distance, 1.0, 0.05);
}

TEST(PassageFootprint, AxialBrakingDoesNotConsumeSideClearance)
{
  const Eigen::Vector2d axle(1.0, 0.0);
  const Eigen::Vector2d body(0.30, 0.30);
  const Eigen::Vector2d braking(0.10, 0.0);
  EXPECT_FALSE(intersectsCell({0.2, 0.329}, axle, body, 0.025, braking));
  EXPECT_TRUE(intersectsCell({0.2, 0.324}, axle, body, 0.025, braking));
  EXPECT_TRUE(intersectsCell({0.42, 0.0}, axle, body, 0.025, braking));
  EXPECT_FALSE(intersectsCell({0.43, 0.0}, axle, body, 0.025, braking));
}

TEST(PassageFootprint, DiagonalSweepChecksMotionNormalAndBothEndpoints)
{
  const Eigen::Vector2d axis(1.0, 0.0);
  const Eigen::Vector2d body(0.30, 0.30);
  for (double sign : {-1.0, 1.0}) {
    const Eigen::Vector2d travel(sign * 0.20, -0.20);
    EXPECT_FALSE(intersectsCell({sign * 0.44, 0.44}, axis, body, 0.025, travel));
    EXPECT_TRUE(intersectsCell({sign * 0.32, 0.32}, axis, body, 0.025, travel));
    EXPECT_FALSE(intersectsCell({sign * 0.32, 0.32}, axis, body, 0.025, travel, 0.05));
    EXPECT_TRUE(intersectsCell({sign * 0.50, -0.20}, axis, body, 0.025, travel));
    EXPECT_TRUE(intersectsCell({-sign * 0.50, 0.20}, axis, body, 0.025, travel));
  }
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
  EXPECT_TRUE(intersectsCell(lip, axle, body, 0.025, Eigen::Vector2d::Zero(), 0.0));
  EXPECT_FALSE(intersectsCell(lip, axle, body, 0.025, Eigen::Vector2d::Zero(), 0.05));
  EXPECT_TRUE(intersectsCell(lip, axle, body, 0.025, {0.04, 0.0}, 0.05));
}

TEST(PassagePreview, DiagonalGridStepAtPortalEdgeDoesNotDropPreview)
{
  const auto lanes = parsePassages({9.314, 3.85, 9.314, 1.70, 0.35, 0.906, 1.268, 0.915, 1.265});
  // YAstar 在通道门洞边缘可能走出单个 5 cm 的 45° 对角步，预告不能因此闪断清零。
  const auto preview = previewPassage(
    path({{9.314, 4.30}, {9.314, 2.95}, {9.364, 2.90}, {9.314, 2.55}, {9.314, 1.15}}), lanes,
    {9.314, 4.30});
  ASSERT_TRUE(preview);
  EXPECT_EQ(preview->lane, 0u);
  EXPECT_EQ(preview->direction, 1);
}

TEST(PassageFootprint, RearSideOverlapAllowsForwardSeparationButBlocksFrontOrLateralApproach)
{
  const Eigen::Vector2d axle(1.0, 0.0);
  const Eigen::Vector2d body(0.30, 0.30);
  constexpr double half_cell = 0.025;
  constexpr double corner_cut = 0.05;
  EXPECT_TRUE(increasingSeparation({0.14, -0.302}, axle, body, {-0.25, 0.0}, half_cell, corner_cut));
  EXPECT_FALSE(increasingSeparation({0.14, -0.302}, axle, body, {-0.25, -0.05}, half_cell, corner_cut));
  EXPECT_FALSE(increasingSeparation({-0.14, -0.302}, axle, body, {-0.25, 0.0}, half_cell, corner_cut));
  EXPECT_FALSE(increasingSeparation({-0.40, 0.0}, axle, body, {-0.25, 0.0}, half_cell, corner_cut));
  // 贴近侧壁带 +4° 微小偏航时，纯沿通道法线向中线侧移回中必须被允许，避免洞口死锁。
  const double yaw = 4.0 * 3.14159265358979323846 / 180.0;
  const Eigen::Vector2d tilted_axis(std::cos(yaw), std::sin(yaw));
  EXPECT_TRUE(
    increasingSeparation({0.05, 0.305}, tilted_axis, body, {0.0, -0.06}, half_cell, corner_cut));
}

TEST(PassageLatch, EntryFunnelRejectsPrematureWideOffsetAndTracksLaneEntry)
{
  constexpr double wall_entry = 0.0;
  constexpr double half_width = 0.35;
  constexpr double approach = 1.10;
  EXPECT_TRUE(shouldLatchPassage(-0.30, -0.45, wall_entry, half_width, approach));
  EXPECT_FALSE(shouldLatchPassage(0.0, 0.52, wall_entry, half_width, approach));
  EXPECT_TRUE(shouldLatchPassage(-0.86, 0.57, wall_entry, half_width, approach));
  EXPECT_TRUE(shouldLatchPassage(-1.00, -0.45, wall_entry, half_width, approach));
  EXPECT_FALSE(shouldLatchPassage(-0.30, -0.80, wall_entry, half_width, approach));
  EXPECT_FALSE(shouldLatchPassage(-0.82, -1.18, wall_entry, half_width, approach));
  EXPECT_FALSE(shouldLatchPassage(-0.30, -1.30, wall_entry, half_width, approach));
  EXPECT_FALSE(shouldLatchPassage(-1.20, 0.0, wall_entry, half_width, approach));
  EXPECT_FALSE(shouldLatchPassage(0.20, -0.45, wall_entry, half_width, approach));
  EXPECT_TRUE(shouldLatchPassage(0.20, -0.30, wall_entry, half_width, approach));

  // 非对称护墙通道（RMUC Lane 2）：路径从西南开阔区在 s≈1.56 m 切入通道中线时，入口锁存须跟踪路径切入点。
  const auto lanes = parsePassages(
    {10.05, 13.959, 15.85, 13.959, 0.35, -0.06812, 5.34873, 2.848722, 3.198722});
  const auto preview = previewPassage(
    path({{3.827, 8.093}, {12.125, 13.975}, {15.125, 13.975}, {18.325, 14.225}}), lanes,
    {10.69, 12.95});
  ASSERT_TRUE(preview);
  EXPECT_GT(preview->entry_along, 1.40);
  EXPECT_FALSE(shouldLatchPassage(0.64, -1.01, preview->entry_along, 0.35, 1.50));
}

TEST(PassagePreview, HeadingFollowsPassageDirection)
{
  constexpr double kPi = 3.14159265358979323846;
  const double lane_heading = 0.37;
  const double forward_yaw = -0.12;
  const double forward = passageHeading(lane_heading, 1, forward_yaw);
  const double reverse = passageHeading(lane_heading, -1, forward_yaw);
  EXPECT_NEAR(std::abs(std::remainder(reverse - forward, 2.0 * kPi)), kPi, 1e-9);
  EXPECT_NEAR(forward, lane_heading - forward_yaw, 1e-9);
}

TEST(PassagePreview, LowerBeforeTurningAndRequireFreshDualConfirmationForEntry)
{
  using srm27_passage::passageHeadingPermission;
  srm27_minco_interfaces::msg::PassageHeadingFeedback fb;
  fb.request_id = 42;
  const auto check = [&](bool aligning, double age = 0.02) {
    return passageHeadingPermission(true, true, aligning, 42, &fb, age);
  };
  EXPECT_FALSE(passageHeadingPermission(true, true, false, 42, nullptr, 0).may_align);
  fb.aligned = true;  // 仅保持当前朝向，压头未完成。
  EXPECT_FALSE(check(false).may_align);
  fb.gimbal_lowered = true;
  fb.ready = true;
  EXPECT_FALSE(passageHeadingPermission(true, false, false, 42, &fb, 0.02).may_align);
  EXPECT_FALSE(passageHeadingPermission(true, true, false, 43, &fb, 0.02).may_align);
  EXPECT_FALSE(check(false, 0.19).may_align);
  EXPECT_FALSE(check(false, -0.06).may_align);
  EXPECT_TRUE(check(false).may_align);
  EXPECT_FALSE(check(false).ready);
  fb.aligned = fb.ready = fb.gimbal_lowered = false;  // 对准洞口途中，实车回报 BUSY。
  EXPECT_TRUE(check(true).may_align);
  EXPECT_FALSE(check(true).ready);
  EXPECT_FALSE(check(true, 0.19).may_align);
  EXPECT_FALSE(check(false).may_align);
  fb.aligned = true;
  EXPECT_FALSE(check(true).ready);
  fb.gimbal_lowered = fb.ready = true;
  EXPECT_TRUE(check(true).ready);
  fb.yaw_rate_command = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(check(true).may_align);
  // 已固定在折叠姿态的车模无需重新低头，仍需收到航向到位。
  EXPECT_TRUE(passageHeadingPermission(false, false, false, 42, nullptr, 0).may_align);
  EXPECT_FALSE(passageHeadingPermission(false, false, false, 42, nullptr, 0).ready);
}

TEST(PassagePreview, HoldFeedbackCannotAuthorizeOppositeDirection)
{
  using srm27_passage::passageHeadingReady;
  constexpr double pi = 3.14159265358979323846;
  EXPECT_FALSE(passageHeadingReady(false, true, -pi, 0.0));
  EXPECT_FALSE(passageHeadingReady(false, true, 0.01, 0.0));
  EXPECT_FALSE(passageHeadingReady(true, true, -pi, 0.0));
  EXPECT_FALSE(passageHeadingReady(true, false, 0.0, 0.0));
  EXPECT_TRUE(passageHeadingReady(true, true, pi - 0.02, -pi));
  EXPECT_TRUE(passageHeadingReady(true, true, -0.049, 0.0));
}

TEST(PassagePreview, HeadingToleranceIncludesTenDegreesInEitherDirection)
{
  using srm27_passage::passageHeadingReady;
  constexpr double deg = 3.14159265358979323846 / 180.0;
  for (const double sign : {-1.0, 1.0}) {
    EXPECT_TRUE(passageHeadingReady(true, true, sign * 10.0 * deg, 0.0));
    EXPECT_FALSE(passageHeadingReady(true, true, sign * 10.01 * deg, 0.0));
    EXPECT_TRUE(passageHeadingReady(true, true, sign * 175.0 * deg, -sign * 176.0 * deg));
    EXPECT_FALSE(passageHeadingReady(true, true, sign * 174.0 * deg, -sign * 175.0 * deg));
    EXPECT_FALSE(passageHeadingReady(true, false, sign * 9.0 * deg, 0.0));
    EXPECT_FALSE(passageHeadingReady(false, true, sign * 9.0 * deg, 0.0));
  }
}

TEST(PassagePreview, WaitsForChassisToStopBeforeStartingProtocolTurn)
{
  EXPECT_FALSE(passageTurnMayBegin(0.13, 0.0));
  EXPECT_FALSE(passageTurnMayBegin(0.0, 0.13));
  EXPECT_TRUE(passageTurnMayBegin(0.0, 0.0));
  EXPECT_TRUE(passageTurnMayBegin(0.08, 0.08));
}

TEST(PassagePreview, RetreatsToSafeStagingPoseBeforeTurn)
{
  EXPECT_TRUE(passageNeedsStagingRetreat(0.20, 0.10));
  EXPECT_FALSE(passageNeedsStagingRetreat(0.10, 0.10));
  EXPECT_EQ(passageStagingDirection(0.20, 0.10), -1);
  EXPECT_EQ(passageStagingDirection(-0.20, -0.10), 1);
  EXPECT_EQ(passageStagingDirection(0.10, 0.10), 0);
  EXPECT_EQ(passageStagingDirection(0.14, 0.10, 0.05), 0);
  EXPECT_EQ(passageStagingDirection(0.16, 0.10, 0.05), -1);
  EXPECT_EQ(passageStagingDirection(0.06, 0.10, 0.05), 0);
  EXPECT_EQ(passageStagingDirection(0.04, 0.10, 0.05), 1);
}

TEST(PassagePreview, ScansWallsAfterYawSettlesAndNearThePassage)
{
  EXPECT_FALSE(shouldScanPassageWalls(false, true, true, false, 0.2));
  EXPECT_FALSE(shouldScanPassageWalls(true, false, false, false, 0.2));
  EXPECT_FALSE(shouldScanPassageWalls(true, true, true, false, 2.21));
  EXPECT_TRUE(shouldScanPassageWalls(true, true, true, false, 0.2));
  EXPECT_TRUE(shouldScanPassageWalls(true, false, false, true, -0.4));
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

TEST(PassageProgress, PathReleaseKeepsProtectionUntilTheChassisIsClear)
{
  srm27_passage::PassageExecutor executor;
  const rclcpp::Time stamp(1, 0, RCL_ROS_TIME);
  executor.release(stamp, 0.0);
  EXPECT_FALSE(executor.locked());
  EXPECT_TRUE(executor.occupied());
  executor.release(stamp);
  EXPECT_FALSE(executor.occupied());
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

TEST(PassageProgress, LocalizationStopDoesNotConsumeStallTimeout)
{
  PassageProgress progress;
  progress.begin(1.0, 0.0);
  EXPECT_EQ(progress.step(1.0, 0.9, 0.8, 4.0, true, true, 0.1), PassagePhase::traverse);
  EXPECT_EQ(progress.step(1.0, 0.9, 0.8, 4.0, true, false, 0.2), PassagePhase::traverse);
  progress.holdForLocalization(8.0);
  EXPECT_EQ(progress.step(1.0, 0.9, 0.8, 4.0, true, false, 8.1), PassagePhase::traverse);
  EXPECT_EQ(progress.step(1.0, 0.9, 0.8, 4.0, true, false, 9.4), PassagePhase::reverse);
  progress.holdForLocalization(16.0);
  EXPECT_EQ(progress.step(1.0, 0.9, 0.8, 4.0, true, true, 16.1), PassagePhase::reverse);
  EXPECT_EQ(progress.step(1.0, 0.9, 0.8, 4.0, true, true, 21.1), PassagePhase::blocked);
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

TEST(PassageProgress, DecisionReverseClearsWithoutBlockingLane)
{
  PassageProgress progress;
  progress.begin(0.0, 0.0);
  ASSERT_EQ(progress.step(0.0, -0.35, 0.0, 2.0, true, true, 0.1), PassagePhase::traverse);
  progress.requestReverse(0.4, 0.5);
  EXPECT_TRUE(progress.isDecisionReverse());
  EXPECT_EQ(progress.step(0.1, -0.35, 0.0, 2.0, true, true, 0.8), PassagePhase::reverse);
  EXPECT_EQ(progress.step(-0.15, -0.35, 0.0, 2.0, true, true, 1.2), PassagePhase::clear);
}

TEST(PassageProgress, IsolatedLiveObstacleGetsABoundedStoppedObservationWindow)
{
  PassageProgress progress;
  progress.begin(0.0, 0.0);
  ASSERT_EQ(progress.step(0.0, -0.35, 0.0, 2.0, true, true, 0.1), PassagePhase::traverse);
  ASSERT_EQ(progress.step(0.3, -0.35, 0.0, 2.0, true, false, 0.5, true), PassagePhase::traverse);
  EXPECT_EQ(progress.step(0.3, -0.35, 0.0, 2.0, true, false, 3.5, true), PassagePhase::traverse);
  EXPECT_EQ(progress.step(0.4, -0.35, 0.0, 2.0, true, true, 4.1), PassagePhase::traverse);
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

TEST(PassageProgress, PendingBoundaryRegistrationKeepsEntryLockedForScanWindow)
{
  PassageProgress progress;
  progress.begin(-0.6, 0.0);
  EXPECT_EQ(
    progress.step(-0.6, -0.35, 0.0, 2.0, false, false, 0.1, false, 0.03, true),
    PassagePhase::align);
  EXPECT_EQ(
    progress.step(-0.6, -0.35, 0.0, 2.0, false, false, 4.2, false, 0.03, true),
    PassagePhase::align);
  EXPECT_EQ(
    progress.step(-0.6, -0.35, 0.0, 2.0, false, false, 9.9, false, 0.03, true),
    PassagePhase::align);
  EXPECT_EQ(
    progress.step(-0.6, -0.35, 0.0, 2.0, false, false, 10.2, false, 0.03, true),
    PassagePhase::blocked);
}

TEST(PassageProgress, StalledReverseTimesOutToBlockedInsteadOfDeadlocking)
{
  PassageProgress progress;
  progress.begin(0.5, 0.0);
  EXPECT_EQ(progress.step(0.5, -0.35, 0.0, 2.0, false, false, 4.1), PassagePhase::reverse);
  EXPECT_EQ(progress.step(0.5, -0.35, 0.0, 2.0, false, false, 8.9), PassagePhase::reverse);
  EXPECT_EQ(progress.step(0.5, -0.35, 0.0, 2.0, false, false, 9.2), PassagePhase::blocked);
}

TEST(PassageWalls, SingleWallRejectsLargeUnverifiedShiftWhilePairAllowsIt)
{
  srm27_passage::WallSection prior;
  prior.face[0] = 0.369;

  // 复现 RMUC Lane 3 入口单侧坡坎误配（-0.125 m > 洞内单侧净余量）：必须拒收，避免把车引向门柱。
  srm27_passage::WallSection live_outlier;
  live_outlier.face[0] = 0.494;
  EXPECT_FALSE(srm27_passage::matchSideWalls(prior, live_outlier, 0.10, 0.175));

  // 合理的近场单侧微偏（-0.04 m）允许作为临时单侧配准。
  srm27_passage::WallSection live_small;
  live_small.face[0] = 0.409;
  const auto small_match = srm27_passage::matchSideWalls(prior, live_small, 0.10, 0.175);
  ASSERT_TRUE(small_match);
  EXPECT_TRUE(small_match->single_wall);
  EXPECT_NEAR(small_match->observed_shift, -0.04, 1e-6);

  // 宽度自洽的双侧截面配准仍允许完整 registration_range 内的真定位偏置修正。
  srm27_passage::WallSection prior_pair;
  prior_pair.pair = srm27_passage::SideWalls{0.0, 0.70, 0.0};
  srm27_passage::WallSection live_pair;
  live_pair.pair = srm27_passage::SideWalls{-0.125, 0.70, 0.0};
  const auto pair_match = srm27_passage::matchSideWalls(prior_pair, live_pair, 0.10, 0.175);
  ASSERT_TRUE(pair_match);
  EXPECT_FALSE(pair_match->single_wall);
  EXPECT_NEAR(pair_match->observed_shift, -0.125, 1e-6);
}


TEST(PassageWalls, UsesMeasuredWallFacesAcrossCellQuantization)
{
  nav2_costmap_2d::Costmap2D grid(100, 100, 0.05, -2.5, -2.5, 0);
  for (unsigned int x = 0; x < grid.getSizeInCellsX(); ++x) {
    unsigned int mx, my;
    ASSERT_TRUE(grid.worldToMap(-2.475 + x * 0.05, 0.397, mx, my));
    grid.setCost(mx, my, 254);
    ASSERT_TRUE(grid.worldToMap(-2.475 + x * 0.05, -0.397, mx, my));
    grid.setCost(mx, my, 254);
  }
  const auto measured = [](unsigned int x, unsigned int y) -> const std::array<double, 4> * {
    static std::array<double, 4> face;
    const double wx = -2.475 + x * 0.05;
    const double wy = y >= 50 ? 0.397 : -0.397;
    face = {wx, wy, wx, wy};
    return &face;
  };
  const auto walls = srm27_passage::detectSideWalls(
    grid, Eigen::Vector2d::Zero(), Eigen::Vector2d::UnitX(),
    0.35, 0.3415, 0.175, 254, 0.20, measured);
  ASSERT_TRUE(walls.pair);
  EXPECT_NEAR(walls.pair->shift, 0.0, 1e-6);
  EXPECT_NEAR(walls.pair->width, 0.794, 1e-6);
}

}  // namespace
