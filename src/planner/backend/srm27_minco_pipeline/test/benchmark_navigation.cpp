// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <memory>
#include <random>
#include <vector>

#include "srm27_map_core/grid_snapshot.hpp"
#include "srm27_minco_core/mpc_solver.hpp"
#include "srm27_minco_pipeline/planning_worker.hpp"

namespace map = srm27_map_core;
namespace core = srm27_minco_core;
namespace pipeline = srm27_minco_pipeline;
using Clock = std::chrono::steady_clock;

double elapsed(Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// Replay identical pose/reference samples at two first-step control intervals.
// This measures solve(), not a ROS callback or closed-loop physical response.
bool measure(std::ostream & csv, int seed, int hz, int count)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> offset(-0.5, 0.5);
  pipeline::PlanningRequest r;
  r.state.valid = true;
  r.state.sample_stamp = r.request_stamp = 100.0;
  r.limits.max_linear_speed = 1.5;
  r.limits.max_linear_accel = 3.0;
  r.local_path_horizon = 3.0;
  r.initializer_config.terminal_speed = 0.8;
  r.minco_config.w_jerk = 0.2;
  r.minco_config.w_time = 10.0;
  r.minco_config.w_velocity = 60.0;
  r.minco_config.w_acceleration = 300.0;
  r.validator_config.braking_deceleration = 3.0;
  r.validator_config.required_prefix_duration = 0.6;
  core::MpcModel::Config model;
  model.prediction_steps = 30;
  model.prediction_dt = 0.02;
  model.type = core::MpcModelType::kVelocityIntegrator;
  core::MpcSolver solver;
  if (!solver.configure(model, {}) || !solver.setLimits(r.limits) || !solver.warmUp()) {
    throw std::runtime_error("MPC initialization failed");
  }
  bool ok = true;
  for (int i = 0; i < count; ++i) {
    const double y = offset(rng);
    r.path = {Eigen::Vector2d(0, 0), Eigen::Vector2d(5, y)};
    map::GridSnapshot grid;
    const auto start = Clock::now();
    if (!grid.reset(-6, -6, 0.05, 240, 240,
      std::vector<map::CellState>(240 * 240, map::CellState::kFree), i + 1, 100.0))
    {
      throw std::runtime_error("grid reset failed");
    }
    const auto build = Clock::now();
    auto field = std::make_shared<map::Esdf2D>();
    if (!field->build(grid)) {throw std::runtime_error("ESDF failed");}
    r.esdf = field;
    const auto plan = Clock::now();
    const auto result = pipeline::PlanningWorker::runOnce(r);
    const double plan_ms = elapsed(plan);
    if (seed) {
      csv << seed << ',' << hz << ',' << i << ",plan," << result.success << ','
                << plan_ms << ',' << (plan_ms > 100.0) << ','
                << std::chrono::duration<double, std::milli>(build - start).count() << ','
                << std::chrono::duration<double, std::milli>(plan - build).count() << ','
                << result.frontend_time_ms << ',' << result.validation_time_ms << '\n';
    }
    if (!result.success) {
      ok = false;
      std::cerr << seed << ':' << i << ' ' << result.reason << '\n';
      continue;
    }
    const auto & trajectory = result.trajectory;
    for (int j = 0; j < 10; ++j) {
      const double t = 0.02 * j;
      core::MpcInitialState state;
      state.z0 = Eigen::Vector3d::Zero();
      state.z0.head<2>() = trajectory.positionAt(t);
      state.has_previous_input = true;
      state.control_interval = 1.0 / hz;
      state.previous_applied_input = Eigen::Vector3d::Zero();
      state.previous_applied_input.head<2>() = trajectory.velocityAt(t);
      core::MpcReference ref;
      ref.z_ref = ref.u_ref = Eigen::MatrixXd::Zero(3, model.prediction_steps);
      for (int k = 0; k < model.prediction_steps; ++k) {
        const double s = t + k * model.prediction_dt;
        ref.z_ref.col(k).head<2>() = trajectory.positionAt(s + model.prediction_dt);
        ref.u_ref.col(k).head<2>() = trajectory.velocityAt(s);
      }
      core::MpcSolution solution;
      const auto solve = Clock::now();
      const bool usable = solver.solve(state, ref, solution) && solution.usable();
      const double ms = elapsed(solve);
      ok &= usable;
      if (seed) {
        csv << seed << ',' << hz << ',' << 10 * i + j << ",mpc," << usable << ','
                  << ms << ',' << solution.deadline_exceeded << ",,,,\n";
      }
    }
  }
  return ok;
}

int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  std::ofstream csv(argv[1]);
  csv.exceptions(std::ios::failbit | std::ios::badbit);
  csv << "seed,hz,index,stage,ok,ms,deadline,grid_ms,esdf_ms,frontend_ms,validation_ms\n";
  if (!measure(csv, 0, 50, 1)) {return 1;}
  bool ok = true;
  for (int seed = 1; seed <= 5; ++seed) {
    const int first = seed % 2 ? 50 : 100;
    ok &= measure(csv, seed, first, 40);
    ok &= measure(csv, seed, 150 - first, 40);
  }
  return ok ? 0 : 1;
}
