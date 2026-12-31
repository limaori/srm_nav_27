// Copyright 2026 SRM
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include "srm27_map_core/grid_snapshot.hpp"
#include "srm27_minco_core/trajectory_validator.hpp"
#include "srm27_minco_pipeline/avoidance_reference.hpp"
#include "srm27_minco_pipeline/planning_worker.hpp"

namespace pipeline = srm27_minco_pipeline;
namespace map = srm27_map_core;

namespace
{
pipeline::PlanningRequest request(double _end_x)
{
  pipeline::PlanningRequest result;
  map::GridSnapshot grid;
  EXPECT_TRUE(grid.reset(
    -6, -6, 0.05, 240, 240, std::vector<map::CellState>(240 * 240, map::CellState::kFree), 1,
    100.0));
  auto esdf = std::make_shared<map::Esdf2D>();
  EXPECT_TRUE(esdf->build(grid));
  result.esdf = esdf;
  result.path = {Eigen::Vector2d(0, 0), Eigen::Vector2d(_end_x, 0)};
  result.state.valid = true;
  result.state.sample_stamp = 100.0;
  result.limits.max_linear_speed = 1.5;
  result.limits.max_linear_accel = 3.0;
  result.local_path_horizon = 3.0;
  result.request_stamp = 100.0;
  result.initializer_config.terminal_speed = 0.8;
  result.minco_config.w_jerk = 0.2;
  result.minco_config.w_time = 10.0;
  result.minco_config.w_velocity = 60.0;
  result.minco_config.w_acceleration = 300.0;
  result.validator_config.braking_deceleration = 3.0;
  result.validator_config.required_prefix_duration = 0.6;
  return result;
}

pipeline::PlanningResult runPlan(const pipeline::PlanningRequest & _request)
{
  pipeline::PlanningWorker worker;
  EXPECT_TRUE(worker.start());
  EXPECT_TRUE(worker.submit(_request));
  pipeline::PlanningResult result;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  bool ready = false;
  while (!(ready = worker.takeResult(result)) && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_TRUE(ready);
  worker.stop();
  return result;
}
}  // namespace

TEST(PlanningWorkerTest, HorizonProducesValidatedMovingEndpoint)
{
  const auto result = runPlan(request(5.0));
  ASSERT_TRUE(result.success) << result.status << ": " << result.reason;
  EXPECT_EQ(result.terminal_reason, "planning_horizon");
  EXPECT_FALSE(result.trajectory.terminal_is_global_goal);
  EXPECT_FALSE(result.trajectory.terminal_requires_stop);
  EXPECT_NEAR(result.trajectory.endVelocity().norm(), 0.8, 1.0e-6);
  EXPECT_NEAR(result.trajectory.endPosition().x(), 3.0, 1.0e-6);
  EXPECT_FALSE(result.local_path.empty());
  EXPECT_LE(result.max_speed, 1.5 + 1.0e-6);
}

TEST(PlanningWorkerTest, FinalGoalRetainsStopBoundary)
{
  const auto result = runPlan(request(1.0));
  ASSERT_TRUE(result.success) << result.status << ": " << result.reason;
  EXPECT_EQ(result.terminal_reason, "global_goal");
  EXPECT_TRUE(result.trajectory.terminal_is_global_goal);
  EXPECT_TRUE(result.trajectory.terminal_requires_stop);
  EXPECT_LT(result.trajectory.endVelocity().norm(), 1.0e-6);
}

TEST(PlanningWorkerTest, MapClippingStopsWithoutClaimingGoal)
{
  auto input = request(10.0);
  input.local_path_horizon = 10.0;
  const auto result = runPlan(input);
  ASSERT_TRUE(result.success) << result.status << ": " << result.reason;
  EXPECT_EQ(result.terminal_reason, "map_boundary");
  EXPECT_FALSE(result.trajectory.terminal_is_global_goal);
  EXPECT_TRUE(result.trajectory.terminal_requires_stop);
  EXPECT_LT(result.trajectory.endVelocity().norm(), 1.0e-6);
  EXPECT_LT(result.trajectory.endPosition().x(), 6.0 - 0.38);
}

TEST(PlanningWorkerTest, EmptyPathFailsWithoutDereferencingEnd)
{
  auto input = request(1.0);
  input.path.clear();
  const auto result = runPlan(input);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.status, "no_path");
}

TEST(PlanningWorkerTest, ShortGoalTrajectoryCanHoldAtRestForMpc)
{
  const auto result = runPlan(request(0.02));
  ASSERT_TRUE(result.success) << result.status << ": " << result.reason;
  EXPECT_TRUE(result.trajectory.terminal_requires_stop);
  EXPECT_TRUE(result.validation.coverage_ok);
  EXPECT_LE(result.trajectory.totalDuration(), 0.6 + 1.0e-6);
  EXPECT_GE(result.validation.effective_prefix_duration, 0.6);
}

TEST(PlanningWorkerTest, MovingGoalApproachReservesPhysicalStoppingTime)
{
  auto input = request(0.65);
  input.state.velocity = Eigen::Vector2d(1.7, 0.0);
  input.limits.max_linear_speed = 2.6;
  input.limits.max_linear_accel = 7.0;
  input.validator_config.reaction_latency = 0.30;
  input.validator_config.braking_deceleration = 3.0;
  const auto result = runPlan(input);
  ASSERT_TRUE(result.success) << result.reason;
  EXPECT_GE(result.trajectory.totalDuration() + 1.0e-6, result.validation.required_stop_time);
  EXPECT_NEAR(result.trajectory.startVelocity().x(), 1.7, 1.0e-6);
  EXPECT_LT(result.trajectory.endVelocity().norm(), 1.0e-6);
}

TEST(PlanningWorkerTest, LowSpeedHorizonWithFixedNonzeroBoundaryUsesFeasibleTiming)
{
  auto input = request(5.0);
  input.path.insert(input.path.begin() + 1, Eigen::Vector2d(0.7, 0.5));
  input.state.velocity = Eigen::Vector2d(0.03, 0.0);
  input.limits.max_linear_speed = 0.4;
  input.limits.max_linear_accel = 1.0;
  input.validator_config.braking_deceleration = 1.0;
  input.minco_config.w_jerk = 0.0;
  input.minco_config.w_time = 25.0;
  const auto result = runPlan(input);
  ASSERT_TRUE(result.success) << result.status << ": " << result.reason;
  EXPECT_EQ(result.terminal_reason, "planning_horizon");
  EXPECT_NEAR(result.trajectory.startVelocity().x(), 0.03, 1.0e-6);
  EXPECT_GT(result.trajectory.endVelocity().norm(), 0.0);
  EXPECT_LE(result.max_speed, 0.408);
  EXPECT_LE(result.max_acceleration, 1.02);
}

TEST(PlanningWorkerTest, MovingHorizonCoversBrakingTimeWithoutAddingAStop)
{
  auto input = request(5.0);
  input.local_path_horizon = 3.0;
  // The controller may observe a higher speed by the time this moving horizon
  // arrives. Its acceptance check must still have sufficient stopping coverage.
  input.state.velocity = Eigen::Vector2d(1.2, 0.0);
  input.limits.max_linear_speed = 4.0;
  input.limits.max_linear_accel = 14.0;
  input.initializer_config.terminal_speed = 1.2;
  input.validator_config.reaction_latency = 0.10;
  input.validator_config.braking_deceleration = 5.0;
  input.minco_config.w_jerk = 0.0;
  input.minco_config.w_time = 100.0;
  const auto result = runPlan(input);
  ASSERT_TRUE(result.success) << result.status << ": " << result.reason;
  EXPECT_GE(result.trajectory.totalDuration() + 1.0e-6, 0.90);
  EXPECT_NEAR(result.trajectory.startVelocity().x(), 1.2, 1.0e-6);
  EXPECT_NEAR(result.trajectory.endVelocity().norm(), 1.2, 1.0e-6);
  EXPECT_FALSE(result.trajectory.terminal_requires_stop);
  EXPECT_TRUE(result.validation.coverage_ok);

  srm27_minco_core::TrajectoryValidator validator;
  std::string reason;
  auto controller_validator_config = input.validator_config;
  controller_validator_config.max_linear_speed = input.limits.max_linear_speed;
  controller_validator_config.max_linear_accel = input.limits.max_linear_accel;
  ASSERT_TRUE(validator.configure(controller_validator_config, &reason)) << reason;
  auto controller_state = input.state;
  controller_state.velocity = Eigen::Vector2d(4.0, 0.0);
  srm27_minco_core::TrajectoryValidationReport controller_report;
  ASSERT_TRUE(validator.validate(
    result.trajectory, *input.esdf, controller_state, input.request_stamp, controller_report))
    << controller_report.reason;
  EXPECT_TRUE(controller_report.coverage_ok);
}

TEST(PlanningWorkerTest, VeryLowSpeedCanReachAStopWithinLimits)
{
  auto input = request(2.5);
  input.path.insert(input.path.begin() + 1, Eigen::Vector2d(1.3, 0.45));
  input.limits.max_linear_speed = 0.2;
  input.limits.max_linear_accel = 1.0;
  input.validator_config.braking_deceleration = 1.0;
  input.minco_config.w_jerk = 0.0;
  input.minco_config.w_time = 25.0;
  const auto result = runPlan(input);
  ASSERT_TRUE(result.success) << result.status << ": " << result.reason;
  EXPECT_NEAR(result.trajectory.endVelocity().norm(), 0.0, 1.0e-6);
  EXPECT_LE(result.max_speed, 0.204);
}

TEST(PlanningWorkerTest, ClearDiscardsTheResultOfAnAlreadyRunningTask)
{
  pipeline::PlanningWorker worker;
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.submit(request(5.0)));
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!worker.busy() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  ASSERT_TRUE(worker.busy());
  worker.clear();
  while (worker.busy() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_FALSE(worker.busy());
  pipeline::PlanningResult result;
  EXPECT_FALSE(worker.takeResult(result));
  EXPECT_GE(worker.discardedStaleCount(), 1u);
  worker.stop();
}

TEST(PlanningWorkerTest, ExecutionFenceSurvivesEveryResultBranch)
{
  auto input = request(5.0);
  input.versions.goal_epoch = 8;
  input.versions.path_version = 41;
  const auto success = runPlan(input);
  ASSERT_TRUE(success.success);
  input.state.x = 5.0;
  const auto arrived = runPlan(input);
  EXPECT_EQ(arrived.status, "already_at_goal");
  input.path.clear();
  const auto failure = runPlan(input);
  EXPECT_EQ(failure.status, "no_path");
  // Same goal after loss of localization: even non-motion results must carry the old token.
  ++input.versions.path_version;
  for (const auto * result : {&success, &arrived, &failure}) {
    EXPECT_EQ(result->versions.goal_epoch, input.versions.goal_epoch);
    EXPECT_EQ(result->versions.path_version, 41u);
    EXPECT_NE(result->versions.path_version, input.versions.path_version);
  }
}

TEST(PlanningWorkerTest, ClearReferenceKeepsNominalOptimizerAndRoute)
{
  auto input = request(5.0);
  input.path_starts_at_progress = true;
  input.minco_config.w_reference = 135.0;
  const auto normal = pipeline::PlanningWorker::runOnce(input);
  ASSERT_TRUE(normal.success) << normal.reason;
  input.adaptive_avoidance = true;
  input.velocity_field.targets.push_back({{1.5, 3.0}, {1.0, 0.0}, 0.275, 0.95});
  const auto clear = pipeline::PlanningWorker::runOnce(input);
  ASSERT_TRUE(clear.success) << clear.reason;
  EXPECT_FALSE(clear.reference_conflict);
  EXPECT_FALSE(clear.detour_seed);
  EXPECT_DOUBLE_EQ(clear.min_reference_scale, 1.0);
  EXPECT_EQ(normal.local_path, clear.local_path);
  EXPECT_EQ(normal.trajectory.durations(), clear.trajectory.durations());
}

TEST(PlanningWorkerTest, MovingObstacleReleasesOnlyConflictAndIgnoresStraightWarmStart)
{
  auto input = request(5.0);
  input.path_starts_at_progress = true;
  input.adaptive_avoidance = true;
  input.minco_config.w_reference = 135.0;
  input.minco_config.w_obstacle = 500.0;
  input.velocity_field.targets.push_back({{1.65, 0.12}, {-1.2, 0.0}, 0.275, 0.97});
  const auto reference = input.path;
  const auto avoided = pipeline::PlanningWorker::runOnce(input);
  EXPECT_TRUE(avoided.reference_conflict);
  EXPECT_TRUE(avoided.detour_seed);
  EXPECT_LT(avoided.min_reference_scale, 0.25);
  EXPECT_EQ(input.path, reference);
  ASSERT_TRUE(avoided.success) << avoided.status << ": " << avoided.reason;
  EXPECT_GT(avoided.terminal_speed, 0.0);
  double lateral = 0.0;
  for (const auto & p : avoided.local_path) {
    lateral = std::max(lateral, -p.y());
  }
  EXPECT_GT(lateral, 0.35);
  input.use_warm_start = true;
  input.warm_durations = avoided.trajectory.durations();
  input.warm_inner_points.assign(input.warm_durations.size() - 1, Eigen::Vector2d(1.0, 0.0));
  const auto repeated = pipeline::PlanningWorker::runOnce(input);
  ASSERT_TRUE(repeated.success) << repeated.reason;
  EXPECT_EQ(repeated.trajectory.durations(), avoided.trajectory.durations());
}

TEST(PlanningWorkerTest, DetourRejoinsOriginalGoalAndCannotCrossSealedWall)
{
  auto input = request(2.95);
  input.path_starts_at_progress = true;
  input.minco_config.w_reference = 135.0;
  input.minco_config.w_obstacle = 500.0;
  auto obstacle = [&](double half_height) {
    std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
    for (int j = 0; j < 240; ++j) {
      for (int i = 0; i < 240; ++i) {
        if (
          std::abs((i + 0.5) * 0.05 - 7.45) < 0.16 &&
          std::abs((j + 0.5) * 0.05 - 6.12) < half_height) {
          cells[j * 240 + i] = map::CellState::kOccupied;
        }
      }
    }
    map::GridSnapshot grid;
    ASSERT_TRUE(grid.reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
    auto esdf = std::make_shared<map::Esdf2D>();
    ASSERT_TRUE(esdf->build(grid));
    input.esdf = esdf;
  };
  obstacle(0.18);
  input.local_path_horizon = 4.0;
  const auto blocked = pipeline::PlanningWorker::runOnce(input);
  EXPECT_EQ(blocked.terminal_reason, "blocked");
  input.adaptive_avoidance = true;
  const auto avoided = pipeline::PlanningWorker::runOnce(input);
  ASSERT_TRUE(avoided.detour_seed);
  ASSERT_TRUE(avoided.success) << avoided.status << ": " << avoided.reason;
  EXPECT_TRUE(avoided.trajectory.terminal_is_global_goal);
  EXPECT_TRUE(avoided.trajectory.terminal_requires_stop);
  EXPECT_TRUE(avoided.local_path.back().isApprox(input.path.back()));
  EXPECT_LT(avoided.min_reference_scale, 0.25);
  obstacle(6.0);
  const auto sealed = pipeline::PlanningWorker::runOnce(input);
  EXPECT_TRUE(sealed.reference_conflict);
  EXPECT_FALSE(sealed.detour_seed);
  EXPECT_EQ(sealed.terminal_reason, "blocked");
  EXPECT_DOUBLE_EQ(sealed.terminal_speed, 0.0);
}

TEST(PlanningWorkerTest, OptimizedEncounterUsesWiderSideAndClearsMovingFootprint)
{
  // A straight through-pose reference slightly off the centre of a corridor.
  // The narrow side cannot fit both footprints, even though it is closer.
  auto input = request(5.0);
  input.path_starts_at_progress = true;
  input.adaptive_avoidance = true;
  input.limits.max_linear_speed = 3.0;
  input.limits.max_linear_accel = 10.0;
  input.minco_config.w_jerk = 0.0;
  input.minco_config.w_time = 25.0;
  input.minco_config.w_reference = 135.0;
  input.minco_config.w_obstacle = 500.0;
  input.minco_config.lbfgs_past = 3;
  input.minco_config.robot_radius = input.validator_config.robot_radius = 0.433;
  input.minco_config.clearance_margin = input.validator_config.clearance_margin = 0.015;
  input.minco_config.optimization_clearance_margin = 0.15;
  input.validator_config.braking_deceleration = 4.949;
  input.initializer_config.turn_angle_deadzone = 0.25;
  input.initializer_config.turn_angle_saturation = 1.30;
  input.initializer_config.min_turn_vel_ratio = 0.35;
  input.initializer_config.decay_power = 1.2;
  for (const double side : {-1.0, 1.0}) {
    std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
    for (int j = 0; j < 240; ++j) {
      const double y = side * ((j + 0.5) * 0.05 - 6.0);
      if (y < -0.90 || y > 1.65) {
        std::fill_n(cells.begin() + j * 240, 240, map::CellState::kOccupied);
      }
    }
    map::GridSnapshot grid;
    ASSERT_TRUE(grid.reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
    auto esdf = std::make_shared<map::Esdf2D>();
    ASSERT_TRUE(esdf->build(grid));
    input.esdf = esdf;
    input.velocity_field.targets = {{{2.25, side * 0.15}, {-1.0, 0.0}, 0.275, 0.95, 0.03}};
    const auto & car = input.velocity_field.targets.front();
    const auto result = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(result.success) << result.status << " " << result.reason;
    ASSERT_TRUE(result.reference_conflict);
    ASSERT_TRUE(result.detour_seed);
    double minimum = 10.0;
    for (int i = 0; i <= 100; ++i) {
      const double t = i * 0.01;
      const auto p = result.trajectory.positionAt(t);
      minimum = std::min(minimum, (p - car.center - t * car.velocity).norm());
    }
    EXPECT_GT(minimum, input.validator_config.robot_radius + car.radius + 0.10);
    EXPECT_GT(side * result.trajectory.positionAt(0.65).y(), 0.88);
    EXPECT_GT(result.trajectory.positionAt(0.80).x(), 1.0);
    EXPECT_DOUBLE_EQ(input.path.back().y(), 0.0);

    // While the same car is braking its velocity alone would predict a
    // clear corridor. Its recently observed sweep still overlaps the route.
    auto turn = input;
    turn.velocity_field.targets.front().velocity = {0.55, 0.0};
    turn.observed_motion.push_back({{2.25, side * 0.15}, {-1., 0.}, 1.6, 1.2, 0.275, 0.9});
    const auto before_reversal = pipeline::PlanningWorker::runOnce(turn);
    ASSERT_TRUE(before_reversal.success) << before_reversal.reason;
    EXPECT_TRUE(before_reversal.detour_seed);
    EXPECT_GT(side * before_reversal.trajectory.positionAt(0.70).y(), 0.80);
    EXPECT_GT(before_reversal.trajectory.positionAt(0.90).x(), 1.0);
  }
}

TEST(PlanningWorkerTest, OccupiedFinalPoseKeepsASideApproachWithoutChangingTheGoal)
{
  auto input = request(2.2);
  input.adaptive_avoidance = true;
  input.path_starts_at_progress = true;
  input.minco_config.w_reference = 135.0;
  input.minco_config.w_obstacle = 500.0;
  const auto original = input.path;
  auto blocked = input;
  std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
  for (int j = 0; j < 240; ++j) {
    for (int i = 0; i < 240; ++i) {
      if (std::hypot((i + 0.5) * 0.05 - 8.2, (j + 0.5) * 0.05 - 6.1) < 0.275) {
        cells[j * 240 + i] = map::CellState::kOccupied;
      }
    }
  }
  map::GridSnapshot grid;
  ASSERT_TRUE(grid.reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
  auto esdf = std::make_shared<map::Esdf2D>();
  ASSERT_TRUE(esdf->build(grid));
  blocked.esdf = esdf;
  blocked.velocity_field.targets = {{{2.2, 0.1}, {-0.9, 0.0}, 0.275, 0.95, 0.03}};
  const auto approach = pipeline::PlanningWorker::runOnce(blocked);
  ASSERT_TRUE(approach.detour_seed);
  ASSERT_TRUE(approach.success) << approach.reason;
  EXPECT_FALSE(approach.trajectory.terminal_is_global_goal);
  EXPECT_TRUE(approach.trajectory.terminal_requires_stop);
  EXPECT_DOUBLE_EQ(approach.terminal_speed, 0.0);
  EXPECT_GT(approach.local_path.back().x(), 1.45);
  EXPECT_LT(approach.local_path.back().y(), -0.55);
  EXPECT_EQ(blocked.path, original);

  input.previous_detour = approach.local_path;
  input.avoidance_release = 0.5;
  const auto clear = pipeline::PlanningWorker::runOnce(input);
  ASSERT_TRUE(clear.success) << clear.reason;
  EXPECT_FALSE(clear.reference_conflict);
  EXPECT_TRUE(clear.trajectory.terminal_is_global_goal);
  EXPECT_TRUE(clear.trajectory.endPosition().isApprox(original.back(), 1e-6));
}

TEST(PlanningWorkerTest, ReversingBeforeTheCurrentProjectionDoesNotLoseThePassingSeed)
{
  auto input = request(5.5);
  input.adaptive_avoidance = true;
  input.path_starts_at_progress = true;
  input.minco_config.w_reference = 135.0;
  input.minco_config.w_obstacle = 500.0;
  input.path.front() = Eigen::Vector2d(1.25, 0.0);
  input.velocity_field.targets = {{{1.9, 0.1}, {-1.0, 0.0}, 0.275, 0.95, 0.03}};
  const auto original = input.path;
  const auto avoided = pipeline::PlanningWorker::runOnce(input);
  ASSERT_TRUE(avoided.reference_conflict);
  ASSERT_TRUE(avoided.detour_seed);
  ASSERT_TRUE(avoided.success) << avoided.reason;
  EXPECT_EQ(input.path, original);
  EXPECT_EQ(avoided.local_path.front(), input.state.position());
  EXPECT_GT(avoided.local_path.back().x(), 1.55);
  const auto & car = input.velocity_field.targets.front();
  double gap = 10.0;
  double offset = 0.0;
  for (int k = 0; k <= 150; ++k) {
    const double t = 0.01 * k;
    const auto position = avoided.trajectory.positionAt(t);
    const double distance = (position - car.center - t * car.velocity).norm();
    if (distance < gap) {
      gap = distance;
      offset = position.y();
    }
  }
  EXPECT_GT(gap, input.validator_config.robot_radius + car.radius);
  EXPECT_LT(offset, -0.50);
}

TEST(PlanningWorkerTest, RecentLongitudinalSweepDelaysReturnWithoutMovingFinalPose)
{
  for (const double side : {-1.0, 1.0}) {
    auto input = request(1.45);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.minco_config.w_jerk = 0.0;
    input.minco_config.w_reference = 135.0;
    input.minco_config.w_obstacle = 500.0;
    input.state.y = side * 0.54;
    input.state.velocity = {1.0, 0.0};
    const auto original = input.path;
    // The target has gone past the ego car. Its measured sweep covered
    // the stopping area and it can return there within a second.
    input.velocity_field.targets = {{{-0.60, -side * 0.43}, {-2.7, 0.0}, 0.275, 0.90, 0.0}};
    input.observed_motion.push_back({{-0.60, -side * 0.43}, {1., 0.}, 2.7, 2.8, 0.275, 0.90});
    const auto pass = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(pass.success) << pass.reason;
    ASSERT_TRUE(pass.reference_conflict);
    ASSERT_TRUE(pass.detour_seed);
    EXPECT_GT(side * pass.observed_approach_offset, 0.34);
    EXPECT_GT(side * pass.trajectory.positionAt(0.45).y(), 0.32);
    EXPECT_TRUE(pass.trajectory.terminal_is_global_goal);
    EXPECT_TRUE(pass.trajectory.endPosition().isApprox(original.back(), 1e-6));
    EXPECT_LT(pass.trajectory.endVelocity().norm(), 1e-6);
    EXPECT_EQ(input.path, original);

    // One blind sweep is not evidence that the stop is clear. It must
    // neither refresh the memory nor create a permanent occupied lane.
    input.velocity_field.targets.clear();
    input.observed_motion.clear();
    input.previous_approach_offset = pass.observed_approach_offset;
    const auto blind = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(blind.success) << blind.reason;
    EXPECT_TRUE(blind.detour_seed);
    EXPECT_FALSE(blind.reference_conflict);
    EXPECT_DOUBLE_EQ(blind.observed_approach_offset, 0.0);
    EXPECT_GT(side * blind.trajectory.positionAt(0.45).y(), 0.32);
    EXPECT_TRUE(blind.trajectory.endPosition().isApprox(original.back(), 1e-6));
    input.previous_approach_offset = 0.0;
    const auto clear = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(clear.success) << clear.reason;
    EXPECT_FALSE(clear.detour_seed);
    EXPECT_DOUBLE_EQ(clear.min_reference_scale, 1.0);
    EXPECT_TRUE(clear.trajectory.endPosition().isApprox(original.back(), 1e-6));
  }
}

TEST(PlanningWorkerTest, DepartingCrossingCannotRefreshTerminalPreference)
{
  auto input = request(1.5);
  input.adaptive_avoidance = true;
  input.path_starts_at_progress = true;
  input.velocity_field.targets = {{{1.5, 1.3}, {0., 2.7}, 0.275, 0.95, 0.0}};
  input.observed_motion.push_back({{1.5, 1.3}, {0., -1.}, 2.6, 2.7, 0.275, 0.95});
  const auto pass = pipeline::PlanningWorker::runOnce(input);
  ASSERT_TRUE(pass.success) << pass.reason;
  EXPECT_FALSE(pass.reference_conflict);
  EXPECT_DOUBLE_EQ(pass.observed_approach_offset, 0.0);
  EXPECT_DOUBLE_EQ(pass.min_reference_scale, 1.0);
}

TEST(PlanningWorkerTest, SurveyedWidthChoosesAnOpeningWithoutSwitchingAlongside)
{
  for (const double side : {-1.0, 1.0}) {
    auto input = request(5.0);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.minco_config.w_jerk = 0.0;
    input.minco_config.w_time = 25.0;
    input.minco_config.lbfgs_past = 3;
    input.limits.max_linear_speed = 3.0;
    input.limits.max_linear_accel = 10.0;
    input.validator_config.braking_deceleration = 4.949;
    input.minco_config.w_reference = 135.0;
    input.minco_config.w_obstacle = 500.0;
    std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
    for (int j = 0; j < 240; ++j) {
      const double y = side * ((j + 0.5) * 0.05 - 6.0);
      if (y < -0.86 || y > 1.40) {
        std::fill_n(cells.begin() + j * 240, 240, map::CellState::kOccupied);
      }
    }
    auto road = std::make_shared<map::GridSnapshot>();
    ASSERT_TRUE(road->reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
    input.road_space = road;
    input.velocity_field.targets = {{{1.85, side * 0.05}, {-1.0, 0.0}, 0.275, 0.95, 0.03}};
    const auto entry = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(entry.success) << entry.reason;
    ASSERT_TRUE(entry.detour_seed);
    double gap = 1e6;
    double offset = 0.0;
    const auto & car = input.velocity_field.targets.front();
    for (int i = 0; i <= 100; ++i) {
      const double t = 0.01 * i;
      const auto point = entry.trajectory.positionAt(t);
      const double distance = (point - car.center - t * car.velocity).norm();
      if (distance < gap) {
        gap = distance;
        offset = side * point.y();
      }
    }
    EXPECT_GT(gap, input.validator_config.robot_radius + car.radius + 0.1);
    EXPECT_GT(offset, 0.80);
    // A prior escape has already put us on the opposite side. Following
    // the new width ranking from here would cross the oncoming chassis.
    input.state.y = -side * 0.84;
    input.velocity_field.targets.front().center = {0.50, side * 0.05};
    const auto near = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(near.success) << near.reason;
    ASSERT_TRUE(near.detour_seed);
    EXPECT_LT(side * near.trajectory.positionAt(0.50).y(), -0.55);
  }
}

TEST(PlanningWorkerTest, FollowsInANarrowingUntilThePassingSideOpens)
{
  for (const double side : {-1.0, 1.0}) {
    auto input = request(5.0);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.validator_config.robot_radius = 0.388;
    input.validator_config.clearance_margin = 0.060;
    input.minco_config.w_jerk = 0.0;
    input.minco_config.w_reference = 135.0;
    input.minco_config.w_obstacle = 500.0;
    std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
    for (int j = 0; j < 240; ++j) {
      const double y = side * ((j + 0.5) * 0.05 - 6.0);
      if (y < -0.62 || y > 0.84) {
        std::fill_n(cells.begin() + j * 240, 240, map::CellState::kOccupied);
      }
    }
    auto road = std::make_shared<map::GridSnapshot>();
    ASSERT_TRUE(road->reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
    input.road_space = road;
    input.velocity_field.targets = {{{1.95, 0.0}, {-1.0, 0.0}, 0.275, 0.90, 0.04}};
    const auto approach = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(approach.success) << approach.reason;
    EXPECT_TRUE(approach.detour_seed);
    EXPECT_FALSE(approach.trajectory.terminal_is_global_goal);
    EXPECT_TRUE(approach.trajectory.terminal_requires_stop);
    EXPECT_GT(approach.trajectory.endPosition().x(), 0.3);
    EXPECT_LT(approach.trajectory.endPosition().x(), 1.6);
    EXPECT_LT(std::abs(approach.trajectory.endPosition().y()), 0.26);
    auto leader = input;
    leader.velocity_field.targets.front() = {
      {1.47, 0.38 * side}, {0.63, -0.78 * side}, 0.275, 0.95, 0.035};
    const auto gap = pipeline::PlanningWorker::runOnce(leader);
    ASSERT_TRUE(gap.success) << gap.reason;
    EXPECT_TRUE(gap.detour_seed);
    EXPECT_TRUE(gap.trajectory.terminal_requires_stop);
    EXPECT_FALSE(gap.trajectory.terminal_is_global_goal);
    EXPECT_LT(gap.trajectory.endPosition().x(), 0.68);
    EXPECT_LT(std::abs(gap.trajectory.endPosition().y()), 0.26);
    // A diagonal leader turns, then disappears for a handful of scans.
    // Keep enough longitudinal space to handle the opening closing.
    auto diagonal = leader;
    diagonal.velocity_field.targets.front() = {
      {1.72, 0.63 * side}, {0.53, 0.87 * side}, 0.275, 0.54, 0.25};
    const auto hidden = pipeline::PlanningWorker::runOnce(diagonal);
    ASSERT_TRUE(hidden.success) << hidden.reason;
    EXPECT_TRUE(hidden.trajectory.terminal_requires_stop);
    EXPECT_LT(hidden.trajectory.endPosition().x(), 0.75);
    auto slowing = input;
    slowing.velocity_field.targets.front() = {{1.75, 0.0}, {0.30, 0.0}, 0.275, 0.95, 0.01};
    const auto braking = pipeline::PlanningWorker::runOnce(slowing);
    ASSERT_TRUE(braking.success) << braking.reason;
    EXPECT_TRUE(braking.trajectory.terminal_requires_stop);
    EXPECT_LT(braking.trajectory.endPosition().x(), 0.65);
    leader.velocity_field.targets.front().velocity = {0.98, 0.};
    const auto pass = pipeline::PlanningWorker::runOnce(leader);
    ASSERT_TRUE(pass.success) << pass.reason;
    EXPECT_GT(pass.trajectory.endPosition().x(), 1.8);
    EXPECT_LT(approach.trajectory.endVelocity().norm(), 1.e-6);
    // The same open shoulder is unsafe for a pass during a weave.
    leader.observed_motion.push_back(
      {{1.43, 0.38 * side}, {-0.6, -0.8 * side}, 0.60, 1.0, 0.275, 0.93, 0});
    const auto weaving = pipeline::PlanningWorker::runOnce(leader);
    ASSERT_TRUE(weaving.success) << weaving.reason;
    EXPECT_TRUE(weaving.trajectory.terminal_requires_stop);
    EXPECT_LT(weaving.trajectory.endPosition().x(), 0.68);
    input.velocity_field.targets.front().center.y() = -side * 0.40;
    const auto open = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(open.success) << open.reason;
    EXPECT_TRUE(open.detour_seed);
    EXPECT_GT(open.trajectory.endPosition().x(), 1.9);
    EXPECT_DOUBLE_EQ(input.path.back().y(), 0.0);
  }
}

TEST(PlanningWorkerTest, ShortOccupiedGoalDoesNotClipBackAcrossThePassingSide)
{
  for (const double side : {-1., 1.}) {
    auto input = request(0.43);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.validator_config.robot_radius = 0.388;
    input.validator_config.clearance_margin = 0.06;
    input.minco_config.w_jerk = 0.;
    input.minco_config.w_reference = 135.;
    input.minco_config.w_obstacle = 500.;
    input.state.y = side * 0.37;
    input.state.velocity = {0.5, 0.};
    input.previous_approach_offset = side * 0.54;
    const auto original = input.path;
    auto blocked = input;
    std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
    for (int j = 0; j < 240; ++j) {
      for (int i = 0; i < 240; ++i) {
        if (std::hypot((i + 0.5) * 0.05 - 6.43, (j + 0.5) * 0.05 - 6.0 + side * 0.56) < 0.275) {
          cells[j * 240 + i] = map::CellState::kOccupied;
        }
      }
    }
    map::GridSnapshot grid;
    ASSERT_TRUE(grid.reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
    auto esdf = std::make_shared<map::Esdf2D>();
    ASSERT_TRUE(esdf->build(grid));
    blocked.esdf = esdf;
    const auto wait = pipeline::PlanningWorker::runOnce(blocked);
    ASSERT_TRUE(wait.success) << wait.reason;
    EXPECT_TRUE(wait.detour_seed);
    EXPECT_FALSE(wait.trajectory.terminal_is_global_goal);
    EXPECT_TRUE(wait.trajectory.terminal_requires_stop);
    EXPECT_GT(wait.trajectory.endPosition().x(), 0.25);
    EXPECT_GT(side * wait.trajectory.endPosition().y(), 0.30);
    EXPECT_EQ(blocked.path, original);
    const auto clear = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(clear.success) << clear.reason;
    EXPECT_TRUE(clear.trajectory.terminal_is_global_goal);
    EXPECT_TRUE(clear.trajectory.endPosition().isApprox(original.back(), 1.e-6));
  }
}

TEST(PlanningWorkerTest, KeepsFullReleaseAcrossTheLateralPassAndFadesAfterClearance)
{
  auto input = request(5.);
  input.path_starts_at_progress = true;
  input.adaptive_avoidance = true;
  input.velocity_field.targets = {{{2.15, 0.06}, {-1.15, 0.}, 0.275, 0.95, 0.03}};
  pipeline::LocalPathConfig cfg;
  cfg.required_clearance = 0.448;
  cfg.max_speed = 3.;
  cfg.path_starts_at_progress = true;
  pipeline::LocalPathResult path;
  const auto ref = pipeline::adaptReference(input, cfg, path);
  ASSERT_TRUE(ref.detour);
  ASSERT_TRUE(ref.conflict);
  int passed = 0;
  for (const auto & knot : ref.stations) {
    EXPECT_DOUBLE_EQ(knot.reference.y(), 0.);
    if (std::abs(knot.seed.y()) > 0.55) {
      EXPECT_DOUBLE_EQ(knot.release, 1.);
      ++passed;
    }
  }
  EXPECT_GT(passed, 2);
  input.previous_detour = path.points;
  input.avoidance_release = 0.35;
  input.velocity_field.targets.clear();
  const auto recovering = pipeline::adaptReference(input, cfg, path);
  EXPECT_FALSE(recovering.conflict);
  ASSERT_FALSE(recovering.stations.empty());
  for (const auto & knot : recovering.stations) {
    EXPECT_LE(knot.release, 0.35);
  }
  input.avoidance_release = 0.;
  EXPECT_TRUE(pipeline::adaptReference(input, cfg, path).stations.empty());
}

TEST(PlanningWorkerTest, ConflictKeepsAFullHorizonDetourWithAStoppingBoundary)
{
  auto input = request(5.8);
  input.adaptive_avoidance = true;
  input.path_starts_at_progress = true;
  input.limits.max_linear_speed = 3.;
  input.velocity_field.targets = {{{1.75, 0.1}, {-1., 0.}, 0.275, 0.95, 0.02}};
  pipeline::LocalPathConfig cfg;
  cfg.path_starts_at_progress = true;
  cfg.required_clearance = 0.448;
  cfg.max_speed = cfg.terminal_speed = 3.;
  cfg.horizon = 3.;
  cfg.reaction_latency = 0.14;
  cfg.braking_deceleration = 2.5;
  auto path =
    pipeline::extractLocalPath(input.path, input.state.position(), *input.esdf, cfg, true);
  ASSERT_GT(path.terminal_speed, 0.);
  const auto ref = pipeline::adaptReference(input, cfg, path);
  ASSERT_TRUE(ref.conflict);
  ASSERT_TRUE(ref.detour);
  EXPECT_EQ(path.end, pipeline::LocalPathEnd::kHorizon);
  EXPECT_DOUBLE_EQ(path.terminal_speed, 0.);
  double lateral = 0.;
  for (const auto & point : path.points) lateral = std::max(lateral, -point.y());
  EXPECT_GT(lateral, 0.55);
  EXPECT_DOUBLE_EQ(input.path.back().y(), 0.);
}

TEST(PlanningWorkerTest, OccupiedStartSkipsSearchAndNeverCreatesAPrefix)
{
  auto input = request(5.);
  input.adaptive_avoidance = true;
  input.path_starts_at_progress = true;
  std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
  cells[120 * 240 + 120] = map::CellState::kOccupied;
  map::GridSnapshot grid;
  ASSERT_TRUE(grid.reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.));
  auto esdf = std::make_shared<map::Esdf2D>();
  ASSERT_TRUE(esdf->build(grid));
  input.esdf = esdf;
  const auto result = pipeline::PlanningWorker::runOnce(input);
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.reference_conflict);
  EXPECT_FALSE(result.detour_seed);
  EXPECT_EQ(result.status, "no_path");
  EXPECT_EQ(result.terminal_reason, "blocked");
  EXPECT_LE(result.local_path.size(), 1u);
}

TEST(PlanningWorkerTest, CrossesBehindARecedingLeaderOnlyWithConfirmedOpening)
{
  for (const double side : {-1.0, 1.0}) {
    auto input = request(5.0);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.limits.max_linear_speed = 3.0;
    input.limits.max_linear_accel = 10.0;
    input.state.y = -side * 0.69;
    input.state.velocity = {1.70, 0.0};
    std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
    for (int j = 0; j < 240; ++j) {
      const double y = side * ((j + 0.5) * 0.05 - 6.0);
      if (y < -1.05 || y > 0.89) {
        std::fill_n(cells.begin() + j * 240, 240, map::CellState::kOccupied);
      }
    }
    auto road = std::make_shared<map::GridSnapshot>();
    ASSERT_TRUE(road->reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
    input.road_space = road;
    input.velocity_field.targets = {
      {{1.18, -side * 0.08}, {2.75, -side * 0.85}, 0.275, 0.95, 0.03}};
    pipeline::LocalPathConfig cfg;
    cfg.required_clearance = 0.448;
    cfg.max_speed = 3.0;
    cfg.path_starts_at_progress = true;
    pipeline::LocalPathResult path;
    auto lateral = [&]() {
      const auto ref = pipeline::adaptReference(input, cfg, path);
      EXPECT_TRUE(ref.detour);
      if (ref.stations.empty()) {
        return 0.;
      }
      // An oncoming vehicle can shorten the trajectory to a safe stop.
      const auto & station = ref.stations[std::min<std::size_t>(8, ref.stations.size() - 1)];
      EXPECT_DOUBLE_EQ(station.reference.y(), 0.);
      return side * station.seed.y();
    };
    EXPECT_LT(lateral(), -0.45);
    input.observed_motion.push_back(
      {{1.10, -side * 0.05}, {-0.96, side * 0.28}, 0.93, 2.9, 0.275, 0.95, 0});
    // A long sweep alone cannot confirm the direction after a reversal.
    EXPECT_LT(lateral(), -0.45);
    input.observed_motion.front().recent = {0.41, side * 0.17};
    EXPECT_LT(lateral(), -0.45);
    input.observed_motion.front().recent = {0.41, -side * 0.14};
    EXPECT_GT(lateral(), 0.25);
    auto & target = input.velocity_field.targets.front();
    target.observation_age = 0.33;
    EXPECT_LT(lateral(), -0.45);
    target.observation_age = 0.03;
    target.velocity.x() = -2.75;
    EXPECT_LT(lateral(), -0.45);
  }
}

TEST(PlanningWorkerTest, ProjectedEndpointStillChecksLateralApproachAndKeepsOriginalStop)
{
  for (double side : {-1., 1.}) {
    auto input = request(1.);
    input.path_starts_at_progress = true;
    input.adaptive_avoidance = true;
    input.path = {{1., 0.}};
    input.state.x = 1.;
    input.state.y = 0.68 * side;
    input.minco_config.w_jerk = 0.;
    input.minco_config.w_reference = 135.;
    input.minco_config.w_obstacle = 500.;
    input.validator_config.robot_radius = 0.388;
    input.validator_config.clearance_margin = 0.06;
    const auto original = input.path;
    const auto clear = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(clear.success) << clear.reason;
    EXPECT_FALSE(clear.reference_conflict);
    EXPECT_FALSE(clear.detour_seed);
    EXPECT_TRUE(clear.trajectory.terminal_is_global_goal);
    EXPECT_DOUBLE_EQ(clear.min_reference_scale, 1.);
    EXPECT_TRUE(clear.trajectory.endPosition().isApprox(original.back(), 1e-6));
    input.velocity_field.targets = {{{1.03, -0.43 * side}, {0.03, 0.45 * side}, 0.275, 0.93, 0.01}};
    pipeline::LocalPathConfig cfg;
    cfg.required_clearance = 0.448;
    cfg.path_starts_at_progress = true;
    pipeline::LocalPathResult path;
    const auto ref = pipeline::adaptReference(input, cfg, path);
    ASSERT_TRUE(ref.conflict);
    ASSERT_TRUE(ref.detour);
    ASSERT_GE(ref.stations.size(), 3u);
    EXPECT_TRUE(ref.stations.front().reference.isApprox(input.state.position(), 1.e-6));
    EXPECT_TRUE(ref.stations.back().reference.isApprox(original.back(), 1.e-6));
    EXPECT_GT(ref.stations[1].release, 0.7);
    const auto result = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(result.success) << result.reason;
    EXPECT_TRUE(result.reference_conflict);
    EXPECT_LT(result.min_reference_scale, 0.50);
    EXPECT_TRUE(result.trajectory.terminal_is_global_goal);
    EXPECT_TRUE(result.trajectory.endPosition().isApprox(original.back(), 1e-6));
    EXPECT_TRUE(result.trajectory.terminal_requires_stop);
    EXPECT_EQ(input.path, original);
    input.path.insert(input.path.begin(), {0.96, 0.});
    const auto short_leg = pipeline::adaptReference(input, cfg, path);
    ASSERT_TRUE(short_leg.conflict);
    input.terminal_is_global_goal = false;
    input.path = original;
    EXPECT_FALSE(pipeline::adaptReference(input, cfg, path).detour);
  }
}

TEST(PlanningWorkerTest, LongRetreatChecksTheConnectorAndDoesNotReprojectTheRoute)
{
  for (double offset : {0., 0.35, -0.35}) {
    auto input = request(5.5);
    input.path.front() = {2.94, offset};
    input.path.back().y() = offset;
    input.path_starts_at_progress = true;
    input.adaptive_avoidance = true;
    input.minco_config.w_reference = 135.;
    input.minco_config.w_obstacle = 500.;
    const auto poses = input.path;
    const auto clear = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(clear.success) << clear.reason;
    EXPECT_FALSE(clear.reference_conflict);
    EXPECT_FALSE(clear.detour_seed);
    EXPECT_DOUBLE_EQ(clear.min_reference_scale, 1.);
    input.velocity_field.targets = {{{1.90, 0.1 + 0.65 * offset}, {-1., 0.}, 0.275, 0.95, 0.03}};
    const auto result = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(result.reference_conflict);
    EXPECT_TRUE(result.detour_seed);
    EXPECT_LT(result.min_reference_scale, 0.25);
    ASSERT_TRUE(result.success) << result.reason;
    EXPECT_FALSE(result.trajectory.terminal_is_global_goal);
    EXPECT_EQ(input.path, poses);
    EXPECT_EQ(result.local_path.front(), input.state.position());
  }
}

TEST(PlanningWorkerTest, BlockedLateralConnectionDoesNotLookLikeAClearReference)
{
  auto input = request(5.);
  input.path_starts_at_progress = true;
  input.adaptive_avoidance = true;
  input.state.y = 1.25;
  std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
  cells[132 * 240 + 120] = map::CellState::kOccupied;
  map::GridSnapshot map;
  ASSERT_TRUE(map.reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
  auto esdf = std::make_shared<map::Esdf2D>();
  ASSERT_TRUE(esdf->build(map));
  input.esdf = esdf;
  pipeline::LocalPathConfig cfg;
  cfg.required_clearance = 0.448;
  cfg.path_starts_at_progress = true;
  auto path =
    pipeline::extractLocalPath(input.path, input.state.position(), *input.esdf, cfg, true);
  ASSERT_EQ(path.end, pipeline::LocalPathEnd::kBlocked);
  const auto ref = pipeline::adaptReference(input, cfg, path);
  ASSERT_TRUE(ref.conflict);
  EXPECT_TRUE(ref.detour);
  EXPECT_EQ(path.end, pipeline::LocalPathEnd::kHorizon);
  EXPECT_EQ(input.path.front(), Eigen::Vector2d::Zero());
  ASSERT_FALSE(ref.stations.empty());
  EXPECT_DOUBLE_EQ(ref.stations.front().release, 1.);
  EXPECT_DOUBLE_EQ(ref.stations.back().release, 0.);
}

TEST(PlanningWorkerTest, ConfirmedLaneOpeningKeepsProgressWithoutAnUnconditionalStop)
{
  for (double side : {-1., 1.}) {
    auto input = request(5.);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.validator_config.robot_radius = 0.388;
    input.validator_config.clearance_margin = 0.060;
    input.minco_config.w_jerk = 0.;
    input.minco_config.w_reference = 135.;
    input.minco_config.w_obstacle = 500.;
    std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
    for (int j = 0; j < 240; ++j) {
      const double y = side * ((j + 0.5) * 0.05 - 6.);
      if (y < -0.64 || y > 0.86)
        std::fill_n(cells.begin() + j * 240, 240, map::CellState::kOccupied);
    }
    auto road = std::make_shared<map::GridSnapshot>();
    ASSERT_TRUE(road->reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.));
    input.road_space = road;
    input.velocity_field.targets = {
      {{1.68, -0.34 * side}, {0.82, -0.44 * side}, 0.275, 0.94, 0.03}};
    input.observed_motion.push_back(
      {{1.65, -0.33 * side}, {-0.88, 0.47 * side}, 0.68, 1.0, 0.275, 0.94, 0, {0.2, -0.1 * side}});
    const auto clear = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(clear.success) << clear.reason;
    ASSERT_TRUE(clear.detour_seed);
    EXPECT_GT(clear.local_path.back().x(), 1.9);
    input.observed_motion.front().axis = {-0.6, 0.8 * side};
    const auto covered = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(covered.success) << covered.reason;
    EXPECT_TRUE(covered.trajectory.terminal_requires_stop);
    EXPECT_LT(covered.local_path.back().x(), 0.85);
    input.observed_motion.front().axis = {-0.88, 0.47 * side};
    input.velocity_field.targets.front().velocity.y() = 0.73 * side;
    const auto closing = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(closing.success) << closing.reason;
    EXPECT_TRUE(closing.trajectory.terminal_requires_stop);
    EXPECT_LT(closing.local_path.back().x(), 0.85);
    input.velocity_field.targets.front() = {{1.88, 0.0}, {-0.98, 0.0}, 0.275, 0.95, 0.04};
    input.observed_motion.front() = {{1.92, 0.0}, {1., 0.}, 0.62, 1.0,
                                     0.275,       0.95,     0,    {-0.23, 0.0}};
    const auto oncoming = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(oncoming.success) << oncoming.reason;
    EXPECT_TRUE(oncoming.trajectory.terminal_requires_stop);
    EXPECT_GT(side * oncoming.local_path.back().y(), 0.4);
    EXPECT_LT(oncoming.local_path.back().x(), 1.3);
  }
}

TEST(PlanningWorkerTest, BendReservesOuterArcWhenCaughtFromBehind)
{
  for (double side : {-1., 1.}) {
    auto input = request(3.);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.state.y = -side * 0.68;
    input.state.velocity = {2.55, 0.28 * side};
    input.limits.max_linear_speed = 3.;
    input.limits.max_linear_accel = 10.;
    input.minco_config.w_jerk = 0.;
    input.minco_config.w_reference = 135.;
    input.minco_config.w_obstacle = 500.;
    input.validator_config.robot_radius = 0.388;
    input.validator_config.clearance_margin = 0.060;
    input.validator_config.braking_deceleration = 4.949;
    input.path = {{0., 0.},           {1.57, 0.},         {2.04, 0.12 * side}, {2.44, 0.51 * side},
                  {2.52, 1.1 * side}, {2.52, 2.55 * side}};
    input.velocity_field.targets = {
      {{2.75, 1.57 * side}, {0., -2.91 * side}, 0.275, 0.98, 0.02},
      {{-0.93, -0.19 * side}, {2.96, -0.21 * side}, 0.275, 0.94, 0.04}};
    auto original = input.path;
    pipeline::LocalPathConfig cfg;
    cfg.path_starts_at_progress = true;
    cfg.max_speed = 3.;
    cfg.braking_deceleration = 4.949;
    cfg.required_clearance = 0.448;
    pipeline::LocalPathResult seed;
    const auto detour = pipeline::adaptReference(input, cfg, seed);
    ASSERT_TRUE(detour.conflict);
    ASSERT_TRUE(detour.detour);
    ASSERT_GE(detour.stations.size(), 7u);
    EXPECT_LT(side * detour.stations[5].seed.y(), -0.54);
    const auto solution = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(solution.success) << solution.reason;
    EXPECT_EQ(input.path, original);
    EXPECT_LT(side * solution.trajectory.positionAt(0.4).y(), -0.46);
    EXPECT_GT(solution.trajectory.positionAt(0.4).x(), 0.7);
    // When no car can reach the bend from behind, don't hold the
    // outer arc just because a car is travelling in the other direction.
    input.velocity_field.targets.back().velocity.x() = -2.96;
    const auto departing = pipeline::adaptReference(input, cfg, seed);
    ASSERT_GE(departing.stations.size(), 7u);
    EXPECT_GT(side * (departing.stations[5].seed.y() - detour.stations[5].seed.y()), 0.12);
  }
}

TEST(PlanningWorkerTest, UsesSidewaysOpeningWithoutDrivingIntoTheLastObservation)
{
  for (const double sign : {-1., 1.}) {
    auto input = request(5.);
    input.path_starts_at_progress = true;
    input.adaptive_avoidance = true;
    input.limits.max_linear_speed = 3.;
    input.limits.max_linear_accel = 10.;
    input.validator_config.robot_radius = 0.388;
    input.validator_config.clearance_margin = 0.06;
    input.validator_config.braking_deceleration = 4.949;
    input.minco_config.w_jerk = 0.;
    input.minco_config.w_reference = 135.;
    input.minco_config.w_obstacle = 500.;
    input.state.y = 0.81 * sign;
    input.state.velocity = {1.42, -0.16 * sign};
    std::vector<map::CellState> cells(240 * 240, map::CellState::kFree);
    for (int j = 0; j < 240; ++j) {
      const double y = sign * ((j + 0.5) * 0.05 - 6.);
      if (y < -1.05 || y > 0.94) {
        std::fill_n(cells.begin() + j * 240, 240, map::CellState::kOccupied);
      }
    }
    auto road = std::make_shared<map::GridSnapshot>();
    ASSERT_TRUE(road->reset(-6, -6, 0.05, 240, 240, std::move(cells), 1, 100.0));
    input.road_space = road;
    input.velocity_field.targets = {{{1.52, 0.24 * sign}, {2.85, 0.80 * sign}, 0.275, 0.95, 0.03}};
    input.observed_motion.push_back(
      {{1.43, 0.22 * sign}, {-0.96, -0.28 * sign}, 1.3, 2.95, 0.275, 0.95, 0, {0.66, 0.20 * sign}});
    const auto original = input.path;
    const auto slide = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(slide.success) << slide.reason;
    EXPECT_TRUE(slide.detour_seed);
    EXPECT_TRUE(slide.reference_conflict);
    EXPECT_TRUE(slide.trajectory.terminal_requires_stop);
    EXPECT_FALSE(slide.trajectory.terminal_is_global_goal);
    EXPECT_LT(slide.trajectory.endPosition().x(), 0.35);
    EXPECT_LT(sign * slide.trajectory.endPosition().y(), -0.50);
    EXPECT_LT(slide.min_reference_scale, 0.18);
    for (int j = 0; j < 21; ++j) {
      const auto p = slide.trajectory.positionAt(slide.trajectory.totalDuration() * j / 20.);
      EXPECT_GT((p - input.observed_motion.front().point).norm(), 1.0);
    }
    input.observed_motion.front().recent = {0., 0.};
    const auto unverified = pipeline::PlanningWorker::runOnce(input);
    EXPECT_GT(unverified.local_path.back().x(), 1.);
    EXPECT_EQ(original, input.path);
  }
}

TEST(PlanningWorkerTest, ProjectedFinalPoseKeepsTheOriginalPassingSideAcrossTheCutoff)
{
  for (double side : {1., -1.}) {
    for (double remain : {1.25, 0.68, 0.42, 0.205, 0.19, 0.08, 0.}) {
      auto input = request(remain);
      if (remain == 0.) {
        input.path.resize(1);
      }
      input.adaptive_avoidance = true;
      input.path_starts_at_progress = true;
      input.validator_config.robot_radius = 0.388;
      input.validator_config.clearance_margin = 0.06;
      input.minco_config.robot_radius = 0.388;
      input.minco_config.clearance_margin = 0.06;
      input.minco_config.optimization_clearance_margin = 0.15;
      input.limits.max_linear_speed = 3.0;
      input.limits.max_linear_accel = 7.0;
      input.validator_config.braking_deceleration = 4.949;
      input.minco_config.w_jerk = 0.;
      input.minco_config.w_time = 25.;
      input.minco_config.w_reference = 135.;
      input.minco_config.w_obstacle = 500.;
      input.minco_config.lbfgs_past = 3;
      input.state.y = side * 0.56;
      input.state.velocity = {std::min(1.45, 1.9 * remain), -side * 0.35};
      input.previous_approach_offset = side * 0.70;
      input.terminal_direction = {1., 0.};
      input.velocity_field.targets = {{{remain - 1.35, -side * .37}, {2.9, 0.}, 0.275, .95, 0.0}};

      const auto original = input.path;
      const auto result = pipeline::PlanningWorker::runOnce(input);
      ASSERT_TRUE(result.success) << result.reason;
      ASSERT_TRUE(result.reference_conflict);
      EXPECT_GT(side * result.observed_approach_offset, 0.50);
      ASSERT_TRUE(result.detour_seed);
      const auto & tr = result.trajectory;
      EXPECT_EQ(input.path, original);
      EXPECT_TRUE(tr.terminal_requires_stop);
      EXPECT_LT(tr.endVelocity().norm(), 1.e-6);
      if (!tr.terminal_is_global_goal) {
        // A live target can block the physical goal. A temporary stop
        // is only acceptable if it stays on the selected passing side.
        EXPECT_GT(side * tr.endPosition().y(), 0.45);
        EXPECT_GT(remain, 0.20);
        continue;
      }
      ASSERT_LT((tr.endPosition() - original.back()).norm(), 1.e-6);
      // Check the approach before the controller's terminal stop can
      // take over. A lateral connector must not flip the passing normal.
      double t = 0.;
      while (t < tr.totalDuration() && (tr.positionAt(t) - original.back()).norm() > 0.40) {
        t += 0.005;
      }
      ASSERT_LT(t, tr.totalDuration());
      EXPECT_LT(std::abs(tr.positionAt(t).x() - remain), 0.15);
      EXPECT_GT(side * tr.positionAt(t).y(), 0.35);
      // The direction hint alone must never trigger the avoidance branch.
      input.velocity_field.targets.clear();
      input.previous_approach_offset = 0.;
      const auto clear = pipeline::PlanningWorker::runOnce(input);
      EXPECT_FALSE(clear.reference_conflict);
      EXPECT_FALSE(clear.detour_seed);
      EXPECT_DOUBLE_EQ(clear.min_reference_scale, 1.);
    }
  }
}

TEST(PlanningWorkerTest, BrakesBesideAFreshSweepThenTurnsIntoTheSameGoal)
{
  for (double side : {1., -1.}) {
    for (double remain : {1.25, 0.68, 0.42, 0.205, 0.19, 0.08, 0.}) {
      auto input = request(remain);
      if (remain == 0.) {
        input.path.resize(1);
      }
      input.adaptive_avoidance = true;
      input.path_starts_at_progress = true;
      input.validator_config.robot_radius = 0.388;
      input.validator_config.clearance_margin = 0.06;
      input.minco_config.robot_radius = 0.388;
      input.minco_config.clearance_margin = 0.06;
      input.minco_config.optimization_clearance_margin = 0.15;
      input.limits.max_linear_speed = 3.0;
      input.limits.max_linear_accel = 10.0;
      input.validator_config.braking_deceleration = 4.949;
      input.minco_config.w_jerk = 0.;
      input.minco_config.w_time = 25.;
      input.minco_config.w_reference = 135.;
      input.minco_config.w_obstacle = 500.;
      input.minco_config.lbfgs_past = 3;
      input.minco_config.max_iterations = 150;
      input.initializer_config.min_turn_vel_ratio = .35;
      input.initializer_config.turn_angle_deadzone = .25;
      input.initializer_config.turn_angle_saturation = 1.30;
      input.initializer_config.resample_step = .10;
      input.state.y = side * (.42 + .19 * remain);
      input.state.velocity = {std::min(2.1, 1.9 * remain), -side * .45};
      input.terminal_direction = {1., 0.};
      input.previous_approach_offset = side * 0.54;
      input.velocity_field.targets = {{{remain - 1.85, -side * .61}, {-2.45, 0.}, 0.275, .95, 0.0}};
      input.observed_motion.push_back(
        {{remain - 1.85, -side * .61}, {1., 0.}, 2.75, 2.95, .275, .95});
      const auto result = pipeline::PlanningWorker::runOnce(input);

      ASSERT_TRUE(result.success) << result.reason;
      const auto & tr = result.trajectory;
      EXPECT_TRUE(tr.terminal_requires_stop);
      EXPECT_LT(tr.endVelocity().norm(), 1.e-6);
      if (remain > 0.3 && remain < 1.) {
        // A diagonal entry would still be moving towards a recently
        // swept stopping area at the instant the goal checker cuts drive.
        EXPECT_FALSE(tr.terminal_is_global_goal);
        EXPECT_GT(side * tr.endPosition().y(), 0.48);
        EXPECT_NEAR(tr.endPosition().x(), remain, 0.14);
      } else if (remain < 0.20) {
        EXPECT_TRUE(tr.terminal_is_global_goal);
        EXPECT_LT((tr.endPosition() - input.path.back()).norm(), 1.e-6);
      }
      input.observed_motion.clear();
      input.velocity_field.targets.clear();
      input.previous_approach_offset = 0.;
      const auto clear = pipeline::PlanningWorker::runOnce(input);
      ASSERT_TRUE(clear.success) << clear.reason;
      EXPECT_TRUE(clear.trajectory.terminal_is_global_goal);
      EXPECT_LT((clear.trajectory.endPosition() - input.path.back()).norm(), 1.e-6);
      EXPECT_FALSE(clear.detour_seed);
    }
  }
}

TEST(PlanningWorkerTest, PinchedTurnKeepsClearOfBothTheFollowerAndTheOncomingCar)
{
  for (double side : {1., -1.}) {
    auto input = request(3.);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.path = {
      {0., 0.},           {0.64, 0.}, {0.93, 0.13 * side}, {1.09, 0.41 * side}, {1.13, 1.15 * side},
      {1.14, 2.45 * side}};
    const auto original = input.path;
    input.state.y = -0.52 * side;
    input.state.velocity = {1.61, 0.67 * side};
    input.limits.max_linear_speed = 3.;
    input.limits.max_linear_accel = 10.;
    input.minco_config.w_jerk = 0.;
    input.minco_config.w_time = 25.;
    input.minco_config.w_reference = 135.;
    input.minco_config.w_obstacle = 500.;
    input.minco_config.robot_radius = 0.388;
    input.minco_config.clearance_margin = 0.06;
    input.minco_config.optimization_clearance_margin = 0.15;
    input.validator_config.robot_radius = 0.388;
    input.validator_config.clearance_margin = 0.06;
    input.validator_config.braking_deceleration = 4.949;
    input.validator_config.reaction_latency = 0.15;
    input.velocity_field.targets = {
      {{-1.74, -0.24 * side}, {2.98, -0.25 * side}, 0.275, 0.91, 0.05},
      {{1.45, 2.10 * side}, {-0.15, -2.96 * side}, 0.275, 0.93, 0.04}};
    const auto result = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(result.success) << result.reason;
    EXPECT_TRUE(result.reference_conflict);
    EXPECT_TRUE(result.detour_seed);
    EXPECT_EQ(input.path, original);
    EXPECT_TRUE(result.validation.coverage_ok);
    EXPECT_TRUE(result.validation.collision_ok);
    for (const auto & target : input.velocity_field.targets) {
      double gap = 1.e9;
      for (int i = 0; i <= 30; ++i) {
        const double time = .02 * i;
        gap = std::min(
          gap,
          (result.trajectory.positionAt(time) - target.center - time * target.velocity).norm());
      }
      EXPECT_GE(
        gap, input.validator_config.robot_radius + input.validator_config.clearance_margin +
               target.radius);
    }
    EXPECT_GT(result.trajectory.positionAt(0.4).x(), 0.35);
  }
}

TEST(PlanningWorkerTest, RecentPassSlowsOnlyTheClearReturnBesideTheGoal)
{
  for (const double side : {-1., 1.}) {
    auto input = request(.08);
    input.adaptive_avoidance = true;
    input.path_starts_at_progress = true;
    input.validator_config.robot_radius = .388;
    input.validator_config.clearance_margin = .06;
    input.validator_config.reaction_latency = .15;
    input.minco_config.optimization_clearance_margin = .15;
    input.minco_config.w_jerk = 0.;
    input.minco_config.w_reference = 135.;
    input.minco_config.w_obstacle = 500.;
    input.state.y = side * .55;
    input.state.velocity = {.08, -side * .07};
    input.terminal_direction = {1., 0.};
    input.previous_approach_offset = side * .78;
    const auto poses = input.path;
    const auto release = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(release.success) << release.reason;
    EXPECT_TRUE(release.trajectory.terminal_is_global_goal);
    EXPECT_LT((release.trajectory.endPosition() - poses.back()).norm(), 1.e-6);
    EXPECT_LT(release.trajectory.endVelocity().norm(), 1.e-6);
    const double v = release.corner_speed_limit_min;
    EXPECT_NEAR(v * .15 + v * v / (2. * input.validator_config.braking_deceleration), .06, 1.e-6);
    // Preserve the encounter timing while another car is crossing.
    input.velocity_field.targets = {{{-1.27, -side * .37}, {2.9, 0.}, .275, .95, 0.0}};
    const auto live = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(live.success) << live.reason;
    EXPECT_TRUE(live.reference_conflict);
    EXPECT_NEAR(live.corner_speed_limit_min, .46, 1.e-6);
    input.velocity_field.targets.clear();
    input.previous_approach_offset = 0.;
    const auto clear = pipeline::PlanningWorker::runOnce(input);
    ASSERT_TRUE(clear.success) << clear.reason;
    EXPECT_FALSE(clear.reference_conflict);
    EXPECT_DOUBLE_EQ(clear.min_reference_scale, 1.);
    EXPECT_GT(clear.corner_speed_limit_min, .46);
    EXPECT_EQ(input.path, poses);
  }
}

TEST(PlanningWorkerTest, DiagonalSurvey)
{
  for (double side : {-1., 1.})
    for (double half : {.75, .85, .95, 1.05})
      for (double drift : {.25, .45, .65})
        for (double bias : {.05, .13, .21})
          for (double gap : {1.65, 2.10})
            for (int occupied : {0, 1}) {
              auto input = request(5.);
              input.adaptive_avoidance = true;
              input.path_starts_at_progress = true;
              input.state.velocity = {0.5, 0.};
              input.limits.max_linear_speed = 3.;
              input.limits.max_linear_accel = 10.;
              input.minco_config.w_jerk = 0.;
              input.minco_config.w_time = 25.;
              input.minco_config.w_reference = 135.;
              input.minco_config.w_obstacle = 500.;
              input.minco_config.robot_radius = 0.388;
              input.minco_config.clearance_margin = 0.06;
              input.minco_config.optimization_clearance_margin = 0.15;
              input.validator_config.robot_radius = 0.388;
              input.validator_config.clearance_margin = 0.06;
              input.validator_config.braking_deceleration = 4.949;
              input.validator_config.reaction_latency = 0.15;

              const Eigen::Vector2d seen(gap, -side * bias);
              const Eigen::Vector2d velocity(-.85, side * drift);
              input.velocity_field.targets = {{seen + .03 * velocity, velocity, .275, .93, .03}};
              input.observed_motion = {
                {seen, -velocity.normalized(), .48, velocity.norm(), .275, .93, 0, .22 * velocity}};
              std::vector<map::CellState> road_cells(240 * 240, map::CellState::kFree);
              auto live = road_cells;
              for (int j = 0; j < 240; ++j) {
                const double y = (j + .5) * .05 - 6.;
                if (std::abs(y) > half)
                  std::fill_n(road_cells.begin() + j * 240, 240, map::CellState::kOccupied);
                for (int i = 0; i < 240; ++i) {
                  if (
                    std::abs(y) > half + .46 ||
                    (occupied && std::hypot((i + .5) * .05 - 6. - seen.x(), y - seen.y()) < .275))
                    live[j * 240 + i] = map::CellState::kOccupied;
                }
              }
              auto road = std::make_shared<map::GridSnapshot>();
              ASSERT_TRUE(road->reset(-6, -6, .05, 240, 240, std::move(road_cells), 1, 100.));
              input.road_space = road;
              map::GridSnapshot grid;
              ASSERT_TRUE(grid.reset(-6, -6, .05, 240, 240, std::move(live), 1, 100.));
              auto esdf = std::make_shared<map::Esdf2D>();
              ASSERT_TRUE(esdf->build(grid));
              input.esdf = esdf;
              auto result = pipeline::PlanningWorker::runOnce(input);
              if (!result.success)
                std::cout << "surveyfailed " << side << " " << half << " " << drift << " " << bias
                          << " " << gap << " " << occupied << " " << result.reason << " "
                          << result.status << std::endl;
              double distance = 1.e8, coast = 1.e8, reverse = 1.e8;
              double along = 0., across = 0., step = 0.;
              if (result.success) {
                for (int i = 0; i <= 100; ++i) {
                  double t = .01 * i;
                  const Eigen::Vector2d pt = result.trajectory.positionAt(t);
                  distance = std::min(distance, (pt - seen - (t + .03) * velocity).norm());
                  coast = std::min(coast, (pt - seen - std::min(.33, t + .03) * velocity).norm());
                  reverse =
                    std::min(reverse, (pt - seen - std::min(.63 - t, t + .03) * velocity).norm());
                }
                const Eigen::Vector2d p = result.trajectory.positionAt(.6);
                along = p.x();
                across = side * p.y();
                step = result.trajectory.positionAt(1.).x();
              }
              std::cout << "oblique " << side << " " << half << " " << drift << " " << bias << " "
                        << gap << " " << occupied << " " << result.success << " "
                        << result.detour_seed << " " << along << " " << across << " " << distance
                        << " " << step << " " << coast << " " << reverse << std::endl;
            }
}
