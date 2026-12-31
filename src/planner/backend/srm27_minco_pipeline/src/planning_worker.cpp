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

#include "srm27_minco_pipeline/planning_worker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>

#include "srm27_minco_core/kinematics.hpp"
#include "srm27_minco_pipeline/avoidance_reference.hpp"
#include "srm27_minco_pipeline/local_path.hpp"

namespace srm27_minco_pipeline
{

namespace
{

/// \brief 单调时钟（秒），只用于耗时统计。
double steadyNow()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::steady_clock::now().time_since_epoch())
           .count() *
         1.0e-9;
}

srm27_minco_core::Trajectory2D repairTiming(
  srm27_minco_core::MincoOptimizer & optimizer,
  const srm27_minco_core::TrajectoryValidator & validator,
  const srm27_minco_core::Limits2D & limits, const srm27_minco_core::Trajectory2D & original,
  double min_duration, PlanningResult & result)
{
  auto trajectory = original;
  result.time_scale = 1.0;
  const auto violation = [&limits, min_duration](
                           double speed, double acceleration, double duration) {
    return std::max(
      {speed / limits.max_linear_speed, std::sqrt(acceleration / limits.max_linear_accel),
       min_duration / duration});
  };
  double speed = 0.0;
  double acceleration = 0.0;
  if (!validator.computeExtrema(original, speed, acceleration)) {
    return trajectory;
  }

  // Fixed derivatives can make the extrema increase as segments get longer.
  constexpr int kMaxRepairAttempts = 8;
  constexpr double kMaxTimeScale = 4.0;
  double current_violation = violation(speed, acceleration, original.totalDuration());
  double best_violation = current_violation;
  double scale = 1.0;
  for (int attempt = 0;
       attempt < kMaxRepairAttempts && best_violation > 1.0 + 1.0e-6 && scale < kMaxTimeScale;
       ++attempt) {
    // Near cruise speed a tiny overshoot should not stretch every segment by
    // 5%. Try proportional corrections first, retaining coarser steps when
    // fixed endpoint derivatives prevent convergence.
    const double min_step = attempt < 3 ? 1.0001 : 1.05;
    scale = std::min(kMaxTimeScale, scale * std::max(current_violation, min_step));
    srm27_minco_core::Trajectory2D repaired;
    if (
      !optimizer.rescaleDurations(original, scale, repaired) ||
      !validator.computeExtrema(repaired, speed, acceleration)) {
      break;
    }
    ++result.speed_repair_count;
    current_violation = violation(speed, acceleration, repaired.totalDuration());
    if (current_violation < best_violation) {
      trajectory = std::move(repaired);
      result.time_scale = scale;
      best_violation = current_violation;
    }
  }
  return trajectory;
}

}  // namespace

PlanningWorker::~PlanningWorker() { stop(); }

bool PlanningWorker::start()
{
  if (running_.load()) {
    return true;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    shutdown_ = false;
    has_request_ = false;
    has_result_ = false;
  }
  running_.store(true);
  thread_ = std::thread(&PlanningWorker::run, this);
  return true;
}

void PlanningWorker::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    shutdown_ = true;
    has_request_ = false;
  }
  condition_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
  running_.store(false);
  busy_.store(false);
}

void PlanningWorker::clear()
{
  std::lock_guard<std::mutex> lock(mutex_);
  ++generation_;
  has_request_ = false;
  has_result_ = false;
  result_ = PlanningResult();
}

bool PlanningWorker::submit(const PlanningRequest & _request)
{
  if (!running_.load()) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutdown_) {
      return false;
    }
    if (has_request_) {
      // 队列长度取 1：忙时只保留最新请求。
      discarded_stale_.fetch_add(1);
    }
    request_ = _request;
    has_request_ = true;
  }
  condition_.notify_one();
  return true;
}

bool PlanningWorker::takeResult(PlanningResult & _result)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_result_) {
    return false;
  }
  _result = result_;
  has_result_ = false;
  result_ = PlanningResult();
  return true;
}

void PlanningWorker::run()
{
  while (true) {
    PlanningRequest request;
    std::uint64_t generation;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      condition_.wait(lock, [this] { return shutdown_ || has_request_; });
      if (shutdown_) {
        break;
      }
      generation = generation_;
      request = request_;
      has_request_ = false;
      busy_.store(true);
    }

    const PlanningResult result = runOnce(request);

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (shutdown_) {
        // 生命周期已停止：不回写任何结果。
        busy_.store(false);
        break;
      }
      if (generation != generation_) {
        discarded_stale_.fetch_add(1);
        busy_.store(false);
        continue;
      }
      result_ = result;
      has_result_ = true;
      busy_.store(false);
    }
  }
}

PlanningResult PlanningWorker::runOnce(const PlanningRequest & _request)
{
  using srm27_minco_core::MincoOptimizer;
  using srm27_minco_core::MincoOptimizeResult;
  using srm27_minco_core::SolveStatus;
  using srm27_minco_core::Trajectory2D;
  using srm27_minco_core::TrajectoryInitialGuess;
  using srm27_minco_core::TrajectoryInitializer;
  using srm27_minco_core::TrajectoryValidationReport;
  using srm27_minco_core::TrajectoryValidator;

  PlanningResult result;
  result.versions = _request.versions;
  const double begin = steadyNow();

  if (!_request.esdf || !_request.esdf->valid()) {
    result.status = "no_map";
    result.reason = "distance field is not available";
    return result;
  }

  // 1) 局部路径裁剪。
  const double frontend_begin = steadyNow();
  LocalPathConfig path_config;
  path_config.path_starts_at_progress = _request.path_starts_at_progress;
  path_config.horizon = _request.local_path_horizon;
  path_config.required_clearance =
    _request.validator_config.robot_radius + _request.validator_config.clearance_margin;
  path_config.terminal_speed = _request.initializer_config.terminal_speed;
  path_config.max_speed = _request.limits.max_linear_speed;
  path_config.braking_deceleration = _request.validator_config.braking_deceleration;
  path_config.reaction_latency = _request.validator_config.reaction_latency;
  // Global inflation and the local conservative ESDF can disagree by a cell.
  // Seed away from that boundary before clipping; otherwise a smoothed corner
  // is truncated at the hard threshold and repeatedly creates invalid curves.
  const auto reference_path = improvePathClearance(
    _request.path, *_request.esdf,
    // Keep the explicit vehicle safety margin plus the optimizer reserve. The
    // previous fixed 0.10 m reserve made the narrow slalom corridor look
    // blocked even though the hard 0.453 m clearance was feasible. That forced
    // the controller into repeated zero-command recovery at each pole.
    path_config.required_clearance +
      std::max(0.02, _request.minco_config.optimization_clearance_margin),
    std::max(
      _request.path_centering_max_displacement,
      _request.minco_config.optimization_clearance_margin));
  LocalPathResult clipped = extractLocalPath(
    reference_path, _request.state.position(), *_request.esdf, path_config,
    _request.terminal_is_global_goal);
  const auto avoidance = adaptReference(_request, path_config, clipped);
  result.reference_conflict = avoidance.conflict;
  result.detour_seed = avoidance.detour;
  result.observed_approach_offset = avoidance.observed_approach_offset;
  const auto & local_path = clipped.points;
  const bool terminal_reached = clipped.end == LocalPathEnd::kGlobalGoal;
  result.local_path = local_path;
  result.terminal_reason = toString(clipped.end);
  result.terminal_speed = clipped.terminal_speed;
  if (local_path.size() < 2) {
    // 走到这里说明"当前位置已经就是路径终点"或"终点在地图外"。
    // 前者不该报错：由目标检查器和控制器一起完成停车，重复报 no_path 只会制造噪声，
    // 并被上层误判成规划失败。
    const double distance_to_end = _request.path.empty()
                                     ? std::numeric_limits<double>::infinity()
                                     : (_request.path.back() - _request.state.position()).norm();
    const bool at_goal = terminal_reached && distance_to_end <= _request.terminal_reached_radius;
    result.status = at_goal ? "already_at_goal" : "no_path";
    result.reason = at_goal ? "robot is already at the path end"
                            : "local path is empty after clipping: " + result.terminal_reason;
    result.frontend_time_ms = (steadyNow() - frontend_begin) * 1.0e3;
    result.local_path = local_path;
    result.total_time_ms = (steadyNow() - begin) * 1.0e3;
    return result;
  }

  // 2) 前端初值（路标点 + 时间分配）。
  TrajectoryInitializer::Config initializer_config = _request.initializer_config;
  initializer_config.max_speed = _request.limits.max_linear_speed;
  initializer_config.max_accel = _request.limits.max_linear_accel;
  initializer_config.max_brake =
    std::min(_request.limits.max_linear_accel, _request.validator_config.braking_deceleration);
  initializer_config.terminal_is_global_goal = terminal_reached;
  initializer_config.terminal_speed = clipped.terminal_speed;
  if (avoidance.detour && terminal_reached) {
    // Keep an interior degree of freedom on short final approaches.
    initializer_config.nominal_piece_duration =
      std::min(initializer_config.nominal_piece_duration, 0.20);
  }

  TrajectoryInitialGuess guess;
  std::string reason;
  if (!TrajectoryInitializer::initialize(
        local_path, _request.state.velocity, initializer_config, guess, &reason)) {
    result.status = "frontend_failed";
    result.reason = reason;
    result.frontend_time_ms = (steadyNow() - frontend_begin) * 1.0e3;
    result.total_time_ms = (steadyNow() - begin) * 1.0e3;
    return result;
  }
  if (
    terminal_reached && _request.adaptive_avoidance &&
    (std::abs(avoidance.approach_offset) > 0.10 ||
     std::abs(_request.previous_approach_offset) > 0.10)) {
    // A fast vehicle just swept the stopping area. Ease into the final
    // return from the passing side. This changes neither the global pose
    // nor the mandatory zero velocity at that pose.
    // Slow the final lateral return after a pass, leaving the encounter
    // timing unchanged while a measured vehicle is set to cross the stop.
    // The existing speed cap still applies throughout the approach.
    double entry_speed = 0.46;
    const auto & safety = _request.validator_config;
    const double margin = safety.clearance_margin;
    if (
      margin > 0. &&
      (guess.tail_position - guess.head_position).norm() <=
        path_config.required_clearance + _request.minco_config.optimization_clearance_margin) {
      const auto crossing = [&](const auto & car) {
        const Eigen::Vector2d delta = guess.tail_position - car.center;
        const double t = std::clamp(
          delta.dot(car.velocity) / std::max(1.e-6, car.velocity.squaredNorm()), 0., 0.8);
        return (delta - t * car.velocity).norm() < path_config.required_clearance + car.radius;
      };
      const auto & tracks = _request.velocity_field.targets;
      if (!std::any_of(tracks.begin(), tracks.end(), crossing)) {
        // v * latency + v^2 / (2 * braking) = margin. This soft speed
        // target does not replace validation or the independent stop check.
        const double brake = initializer_config.max_brake;
        const double lag = brake * path_config.reaction_latency;
        entry_speed = std::min(entry_speed, std::sqrt(lag * lag + 2. * brake * margin) - lag);
      }
    }
    for (std::size_t i = 0; i < guess.speed_limits.size(); ++i) {
      const double remaining = (guess.waypoints.back() - guess.waypoints[i + 1]).norm();
      const double entry_limit = entry_speed + 2.6 * std::max(0.0, remaining - 0.32);
      guess.speed_limits[i] = std::min(guess.speed_limits[i], entry_limit);
    }
  }
  result.frontend_time_ms = (steadyNow() - frontend_begin) * 1.0e3;

  // 转角降速诊断（对齐 navi_minco_bit 语义时新增）：量到的最大转角 + 逐段上限的最小值。
  // 逐段上限 = 场景上限表示这一段没有被转角降速约束；全部等于上限说明这条参考折线上
  // 根本没有“够尖”的转角（平滑后的密集路径很常见）。
  {
    result.corner_angle_max = guess.corner_angle_max;
    const double scene_limit = _request.limits.max_linear_speed;
    result.corner_speed_limit_min = scene_limit;
    result.corner_limited_pieces = 0;
    for (const double limit : guess.speed_limits) {
      result.corner_speed_limit_min = std::min(result.corner_speed_limit_min, limit);
      if (limit < scene_limit - 1.0e-6) {
        result.corner_limited_pieces += 1;
      }
    }
  }

  // 3) MINCO 优化（PRE / FINELY 两阶段）。
  MincoOptimizer optimizer;
  srm27_minco_core::MincoOptimizerConfig minco_config = _request.minco_config;
  if (!optimizer.configure(minco_config, &reason)) {
    result.status = "invalid_config";
    result.reason = reason;
    result.total_time_ms = (steadyNow() - begin) * 1.0e3;
    return result;
  }
  // 距离场以 shared_ptr<const Esdf2D> 传入，工作线程与优化器只读它。
  optimizer.setEsdf(_request.esdf);
  optimizer.setVelocityField(_request.velocity_field);
  // An earlier straight or opposite-side warm start must not overwrite a
  // free passing seed. The original path remains the soft reference.
  bool warm_start = false;
  if (!avoidance.stations.empty()) {
    auto refs = avoidance.profile(guess, _request.avoidance_reference_ratio);
    for (const auto & ref : refs) {
      result.min_reference_scale = std::min(result.min_reference_scale, ref.scale);
    }
    optimizer.setReferenceProfile(std::move(refs));
  } else if (
    _request.use_warm_start && !_request.warm_inner_points.empty() &&
    _request.warm_durations.size() == guess.durations.size()) {
    warm_start = optimizer.setWarmStart(_request.warm_inner_points, _request.warm_durations);
  }

  // 4) 独立验证使用本次请求的有效约束。
  TrajectoryValidator validator;
  srm27_minco_core::TrajectoryValidatorConfig validator_config = _request.validator_config;
  validator_config.max_linear_speed = _request.limits.max_linear_speed;
  validator_config.max_linear_accel = _request.limits.max_linear_accel;
  if (!validator.configure(validator_config, &reason)) {
    result.status = "invalid_validator_config";
    result.reason = reason;
    result.total_time_ms = (steadyNow() - begin) * 1.0e3;
    return result;
  }

  Trajectory2D trajectory;
  TrajectoryValidationReport report;
  bool valid = false;
  for (int attempt = 0; attempt < 2; ++attempt) {
    result.terminal_speed = guess.tail_velocity.norm();
    MincoOptimizeResult optimized;
    optimizer.optimize(guess, _request.limits, optimized);
    result.pre_time_ms += optimized.pre_time_ms;
    result.finely_time_ms += optimized.fine_time_ms;
    result.iterations += optimized.iterations;
    if (optimized.status != SolveStatus::kSuccess) {
      result.status = std::string("optimize_") + srm27_minco_core::toString(optimized.status);
      result.reason = optimized.message;
      result.total_time_ms = (steadyNow() - begin) * 1.0e3;
      return result;
    }

    // Both transit and stop trajectories must cover the measured state's
    // braking time. A moving horizon also needs a real MPC prefix because it
    // cannot use the validator's stationary extension at the endpoint.
    // The controller validates this trajectory against a newer odometry sample.
    // During the planner's request/solve/publish latency the robot can accelerate,
    // so sizing the horizon from only this request's measured speed can leave the
    // controller with less stopping coverage than it requires. Reserve enough
    // time for the fastest speed the controller is allowed to command. The
    // measured speed remains the validator's per-request requirement, while this
    // upper bound makes the published moving horizon safe across that speed drift.
    const double stopping_speed = _request.state.valid ? _request.limits.max_linear_speed : 0.0;
    const double stopping_time =
      validator_config.reaction_latency + stopping_speed / validator_config.braking_deceleration;
    const double min_duration =
      result.terminal_speed <= 1.0e-6
        ? stopping_time
        : std::max(stopping_time, validator_config.required_prefix_duration);
    trajectory = repairTiming(
      optimizer, validator, _request.limits, optimized.trajectory, min_duration, result);
    trajectory.versions = _request.versions;
    trajectory.generated_stamp = _request.request_stamp;
    trajectory.valid_after = _request.request_stamp;
    trajectory.valid_until = _request.request_stamp + _request.validity_window;
    trajectory.terminal_is_global_goal = terminal_reached;
    trajectory.terminal_requires_stop = result.terminal_speed <= 1.0e-6;
    trajectory.terminal_reason = result.terminal_reason;

    const double validation_begin = steadyNow();
    valid = validator.validate(
      trajectory, *_request.esdf, _request.state, _request.request_stamp, report);
    result.validation_time_ms += (steadyNow() - validation_begin) * 1.0e3;
    // MINCO is an optimizer over soft obstacle costs. Near the slalom poles it
    // can occasionally shave a few millimetres off the hard clearance while
    // the initialized corridor itself remains valid. Reuse that validated
    // initializer trajectory instead of returning a zero command and waiting
    // for a fresh replan. The controller still performs its per-cycle ESDF
    // braking check on the fallback trajectory.
    if (!valid) {
      Trajectory2D initialized;
      if (TrajectoryInitializer::buildInitialTrajectory(guess, initialized)) {
        initialized =
          repairTiming(optimizer, validator, _request.limits, initialized, min_duration, result);
        initialized.versions = trajectory.versions;
        initialized.generated_stamp = trajectory.generated_stamp;
        initialized.valid_after = trajectory.valid_after;
        initialized.valid_until = trajectory.valid_until;
        initialized.terminal_is_global_goal = trajectory.terminal_is_global_goal;
        initialized.terminal_requires_stop = trajectory.terminal_requires_stop;
        initialized.terminal_reason = trajectory.terminal_reason;
        TrajectoryValidationReport initialized_report;
        const double fallback_begin = steadyNow();
        if (validator.validate(
              initialized, *_request.esdf, _request.state, _request.request_stamp,
              initialized_report)) {
          trajectory = std::move(initialized);
          report = initialized_report;
          valid = true;
        }
        result.validation_time_ms += (steadyNow() - fallback_begin) * 1.0e3;
      }
    }
    // A cold retry only changes the solution if the first attempt actually
    // consumed a warm start. Keep the same moving boundary and initial guess.
    if (valid || trajectory.terminal_requires_stop || !warm_start) {
      break;
    }
    warm_start = false;
    optimizer.clearWarmStart();
  }
  result.validation = report;
  result.min_clearance = report.min_clearance;
  result.max_speed = report.max_speed;
  result.max_acceleration = report.max_acceleration;

  if (!valid) {
    result.status = "validation_failed";
    // 把"失败点"写清楚：只报一句原因，现场只能猜是几何、动力学还是覆盖不足。
    // 这里带上首次违例的时间与位置（odom 下）以及关键数值，便于直接定位。
    std::ostringstream detail;
    detail.precision(4);
    detail << report.reason << " | terminal=" << result.terminal_reason
           << " terminal_speed=" << result.terminal_speed;
    const double total = trajectory.totalDuration();
    if (report.first_violation_time > 0.0 && report.first_violation_time < total) {
      const Eigen::Vector2d violation_position = trajectory.positionAt(report.first_violation_time);
      detail << " | t=" << report.first_violation_time << "s/ " << total << "s pos=("
             << violation_position.x() << ", " << violation_position.y() << ")";
    }
    detail << " | 最小净空=" << report.min_clearance
           << "m 需要=" << (minco_config.robot_radius + minco_config.clearance_margin) << "m"
           << " 有效前缀=" << report.effective_prefix_duration
           << "s 需要=" << report.required_prefix_duration << "s"
           << " 最大速度=" << report.max_speed << " 最大加速度=" << report.max_acceleration;
    // 覆盖不足是最难归因的一类失败：它取决于**当前速度**（制动要覆盖
    // reaction_latency + v/a_brake）与轨迹的**实际总时长**，两者都不在上面那几个数里。
    // 2026-10-09 实车日志只留下 "有效前缀=0.2611s 需要=0.6s"，无法区分
    // "当前速度太大、制动覆盖不足" 与 "末端没有静止、不能按静止延拓"。
    detail << " | 当前速度=" << (_request.state.valid ? _request.state.velocity.norm() : 0.0)
           << "m/s 制动需覆盖=" << report.required_stop_time << "s"
           << " 轨迹总时长=" << total << "s"
           << " 末端速度=" << trajectory.endVelocity().norm()
           << " 末端加速度=" << trajectory.endAcceleration().norm()
           << " 末端静止=" << (report.ends_at_rest ? "true" : "false");
    result.reason = detail.str();
    result.total_time_ms = (steadyNow() - begin) * 1.0e3;
    return result;
  }

  // 5) 记录净空采样与窄通道区间，供朝向策略与可视化使用。
  const double sample_dt = 0.05;
  for (double t = 0.0; t <= trajectory.totalDuration(); t += sample_dt) {
    const Eigen::Vector2d position = trajectory.positionAt(t);
    const srm27_map_core::EsdfQueryResult query = _request.esdf->query(position.x(), position.y());
    srm27_minco_core::ClearanceSample sample;
    sample.time = t;
    sample.position = position;
    sample.clearance = query.valid ? query.distance : -std::numeric_limits<double>::infinity();
    trajectory.clearance_samples.push_back(sample);
  }

  result.success = true;
  result.status = "success";
  result.trajectory = std::move(trajectory);
  result.total_time_ms = (steadyNow() - begin) * 1.0e3;
  // 端到端时延：从请求提交到结果产出（含队列等待）。
  result.latency_ms = (_request.request_steady > 0.0)
                        ? std::max(0.0, (steadyNow() - _request.request_steady) * 1.0e3)
                        : result.total_time_ms;
  return result;
}

}  // namespace srm27_minco_pipeline
