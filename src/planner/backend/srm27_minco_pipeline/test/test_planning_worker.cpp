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

#include "srm27_minco_pipeline/planning_worker.hpp"
#include "srm27_map_core/grid_snapshot.hpp"
#include "srm27_minco_core/trajectory_validator.hpp"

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
