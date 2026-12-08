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

#include "srm27_minco_core/recovery_decider.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace srm27_minco_core
{

namespace
{

/// \brief 参考实现在梯度平台分支打的黄字日志。
///
/// 刻意保留成 stderr 而不是引入 ROS 日志：本类在 core 包内**不依赖 rclcpp**，
/// 控制器与行为树插件都要能用。调用方在自己的日志里会同时记录脱困事件。
void logCircularSearch(const double _best_clearance, const double _best_angle_deg)
{
  std::fprintf(
    stderr,
    "\033[33m[MincoRecovery] Searching collision-checked escape directions. "
    "Max ESDF: %.4f at angle %.1f deg\033[0m\n",
    _best_clearance, _best_angle_deg);
  std::fflush(stderr);
}

}  // namespace

void RecoveryDecider::configure(const RecoveryConfig & _config)
{
  // 与参考实现一致：非法输入夹到安全值，不抛异常。参数来自 yaml，抛异常会让
  // 整个控制器 configure 失败，代价远大于"用一个保守默认值继续跑"。
  config_.fail_threshold = (_config.fail_threshold > 0) ? _config.fail_threshold : 1;
  config_.cooldown_sec = (std::isfinite(_config.cooldown_sec) && _config.cooldown_sec >= 0.0)
                           ? _config.cooldown_sec
                           : 0.0;
  config_.window_sec =
    (std::isfinite(_config.window_sec) && _config.window_sec > 0.0) ? _config.window_sec : 0.5;
  config_.escape_speed = (std::isfinite(_config.escape_speed) && _config.escape_speed > 0.0)
                           ? _config.escape_speed
                           : 0.4;
  config_.stuck_clearance =
    (std::isfinite(_config.stuck_clearance) && _config.stuck_clearance > 0.0)
      ? _config.stuck_clearance
      : 0.25;
  config_.escaped_clearance =
    (std::isfinite(_config.escaped_clearance) && _config.escaped_clearance > 0.0)
      ? _config.escaped_clearance
      : 0.40;
  // 成功阈值必须严格大于卡死阈值，否则"进入脱困"与"脱困成功"会在同一个净空上
  // 同时成立，脱困状态一进一出形成高频振荡。这里强制拉开一个栅格量级的间隔。
  if (config_.escaped_clearance <= config_.stuck_clearance) {
    config_.escaped_clearance = config_.stuck_clearance + 0.15;
  }
  config_.search_radius = (std::isfinite(_config.search_radius) && _config.search_radius > 0.0)
                            ? _config.search_radius
                            : 0.4;
  config_.search_samples = (_config.search_samples > 0) ? _config.search_samples : 36;
  config_.gradient_epsilon =
    (std::isfinite(_config.gradient_epsilon) && _config.gradient_epsilon >= 0.0)
      ? _config.gradient_epsilon
      : 1e-3;
  config_.minimum_clearance =
    (std::isfinite(_config.minimum_clearance) && _config.minimum_clearance >= 0.0)
      ? _config.minimum_clearance
      : 0.0;
  config_.repeat_guard_radius =
    (std::isfinite(_config.repeat_guard_radius) && _config.repeat_guard_radius >= 0.0)
      ? _config.repeat_guard_radius
      : 0.35;
  config_.repeat_guard_angle_deg =
    (std::isfinite(_config.repeat_guard_angle_deg) && _config.repeat_guard_angle_deg >= 0.0)
      ? _config.repeat_guard_angle_deg
      : 120.0;
}

void RecoveryDecider::reset()
{
  consecutive_failures_ = 0;
  last_failure_sec_ = -1.0;
  last_recovery_start_sec_ = -1.0;
  last_recovery_end_sec_ = -1.0;
  recovery_active_ = false;
  escape_velocity_.setZero();
  preferred_direction_.setZero();
  last_escape_direction_.setZero();
  entry_clearance_ = -1.0;
  last_trigger_ = "none";
  last_exit_ = "none";
  used_circular_search_ = false;
  circular_best_clearance_ = -1.0;
  // 重复抑制的基准一起清掉：`reset()` 的语义是"换目标/取消/定位重置"，
  // 那时"上次在哪儿逃过"已经不代表同一个处境了。
  last_end_position_.setZero();
  last_end_direction_.setZero();
  has_last_session_ = false;
}

void RecoveryDecider::rememberSessionAnchor(const Eigen::Vector2d & _position)
{
  if (!_position.allFinite() || last_escape_direction_.norm() < 1e-9) {
    // 没有方向就没有可比对的基准；清掉旧基准，避免拿两段无关的会话做比较。
    has_last_session_ = false;
    return;
  }
  last_end_position_ = _position;
  last_end_direction_ = last_escape_direction_.normalized();
  has_last_session_ = true;
}

bool RecoveryDecider::shouldSuppressRepeat(
  const Eigen::Vector2d & _position, const Eigen::Vector2d & _direction) const
{
  if (!has_last_session_) {
    return false;
  }
  if (!(config_.repeat_guard_radius > 0.0)) {
    return false;  // 判据被显式关掉
  }
  if (
    !_position.allFinite() || !_direction.allFinite() || _direction.norm() < 1e-9 ||
    last_end_direction_.norm() < 1e-9) {
    return false;
  }
  // 车已经离开上一处：这可能是新的处境，交给正常脱困。
  if ((_position - last_end_position_).norm() >= config_.repeat_guard_radius) {
    return false;
  }
  if (!(config_.repeat_guard_angle_deg > 0.0)) {
    return true;  // 角度门限关闭 = 只要还在同一处就不再脱困
  }
  const Eigen::Vector2d now_direction = _direction.normalized();
  const double cosine = std::clamp(now_direction.dot(last_end_direction_), -1.0, 1.0);
  const double angle_deg = std::acos(cosine) * 180.0 / M_PI;
  return angle_deg >= config_.repeat_guard_angle_deg;
}

// -----------------------------------------------------------------------------
// 1) 脱困判定
// -----------------------------------------------------------------------------

bool RecoveryDecider::onPlanningFailure(double _now_sec)
{
  if (!isTimeValid(_now_sec)) {
    return false;
  }

  ++consecutive_failures_;
  last_failure_sec_ = _now_sec;

  return shouldStartRecovery(_now_sec);
}

void RecoveryDecider::onPlanningSuccess()
{
  consecutive_failures_ = 0;
  last_failure_sec_ = -1.0;
}

bool RecoveryDecider::shouldStartRecovery(double _now_sec) const
{
  if (!isTimeValid(_now_sec) || recovery_active_) {
    return false;
  }
  if (consecutive_failures_ < config_.fail_threshold) {
    return false;
  }
  // 从未脱困过（-1）时冷却不适用；这与参考实现 `last_recovery_end_time_ < 0.0` 的分支等价，
  // 同时天然覆盖了"时间基准倒流"的异常（结束时刻大于当前时刻 => 冷却不满足）。
  if (last_recovery_end_sec_ < 0.0) {
    return true;
  }
  return (_now_sec - last_recovery_end_sec_) >= config_.cooldown_sec;
}

RecoveryDecision RecoveryDecider::decide(
  double _now_sec, const Eigen::Vector2d & _position, const Esdf2D & _esdf,
  Eigen::Vector2d * _escape_velocity)
{
  if (_escape_velocity != nullptr) {
    _escape_velocity->setZero();
  }
  if (!isTimeValid(_now_sec) || !_position.allFinite()) {
    return RecoveryDecision::kNone;
  }
  if (!onPlanningFailure(_now_sec)) {
    // 门限未到，或已经在一次脱困会话里（此时应由 updateRecovery 推进，而不是重新进入）。
    return RecoveryDecision::kNone;
  }

  // 门限已跨过。**先算方向、再决定要不要开会话**。
  //
  // 与参考实现"先开会话再算方向"的顺序不同，原因是新增的重复进入抑制需要方向才能
  // 判断，而"算不出方向"这个分支本来就不开会话（见下），所以调整顺序不改变原有语义：
  //  * 算不出方向 -> 不开会话、不动失败计数、打一个冷却参考点（冷却一过就能再试）；
  //  * 判定为"原地来回荡" -> 同样不开会话，只是把处置交给重规划 / 行为树。
  const EsdfQueryResult here = _esdf.query(_position.x(), _position.y());
  entry_clearance_ = here.valid ? here.distance : std::numeric_limits<double>::quiet_NaN();

  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  double best_clearance = -1.0;
  used_circular_search_ = false;
  circular_best_clearance_ = -1.0;
  if (!planEscapeDirection(
        _esdf, _position, config_, &direction, &best_clearance, true, preferred_direction_)) {
    // 没有方向的脱困等于停车。这里必须让状态"可自愈"：
    //  * 不开会话（否则 shouldStartRecovery 恒为 false，参考实现在这一分支返回
    //    ENTER_EMER_STOP 且把 recovery_active_ 永久锁死，是同一个坑）；
    //  * **不动失败计数**，让它保持在门限之上，于是冷却一过就能立刻再试一次，
    //    而不是从头再累计 fail_threshold 次失败。
    last_recovery_end_sec_ = _now_sec;
    last_trigger_ = "no_escape_direction";
    return RecoveryDecision::kNoEscapeDirection;
  }

  // 重复进入抑制：上一次会话就在附近结束，而这次要往几乎相反的方向逃 ——
  // 说明车夹在"推得动一点、但推不出困境"的窄带里，继续盲推只会左右来回荡。
  if (shouldSuppressRepeat(_position, direction)) {
    last_recovery_end_sec_ = _now_sec;
    last_trigger_ = "repeat_suppressed";
    // 记下**候选**方向：会话并没有开启，但控制器/诊断需要知道"本来打算往哪逃"，
    // 否则日志里只能打出一个零向量。`shouldSuppressRepeat` 比较的是
    // `last_end_direction_`（只在会话真正结束时更新），不受这里影响。
    last_escape_direction_ = direction;
    ++repeat_suppressed_count_;
    return RecoveryDecision::kRepeatSuppressed;
  }

  used_circular_search_ =
    !(here.gradient_valid && here.gradient.allFinite() && here.gradient.norm() > 1e-9 &&
      here.gradient.norm() >= config_.gradient_epsilon &&
      direction.isApprox(here.gradient.normalized(), 1e-6));
  circular_best_clearance_ = used_circular_search_ ? best_clearance : -1.0;
  last_exit_ = "none";
  // 真正进入脱困会话。
  recovery_active_ = true;
  last_recovery_start_sec_ = _now_sec;
  escape_velocity_ = direction * config_.escape_speed;
  last_escape_direction_ = direction;
  const bool path_aligned =
    preferred_direction_.squaredNorm() > .5 && direction.dot(preferred_direction_) > 1.0 - 1e-6;
  last_trigger_ =
    path_aligned ? "path_aligned" : (used_circular_search_ ? "circular_search" : "gradient");
  if (_escape_velocity != nullptr) {
    *_escape_velocity = escape_velocity_;
  }
  return RecoveryDecision::kEscape;
}

// -----------------------------------------------------------------------------
// 2) 脱困方向规划
// -----------------------------------------------------------------------------

void RecoveryDecider::setPreferredDirection(const Eigen::Vector2d & _direction)
{
  preferred_direction_.setZero();
  if (_direction.allFinite() && _direction.norm() > 1e-6) {
    preferred_direction_ = _direction.normalized();
  }
}

bool RecoveryDecider::isEscapeSegmentSafe(
  const Esdf2D & _esdf, const Eigen::Vector2d & _start, const Eigen::Vector2d & _end,
  double _minimum_clearance)
{
  if (
    !_esdf.valid() || !_start.allFinite() || !_end.allFinite() ||
    !std::isfinite(_minimum_clearance) || _minimum_clearance < 0.0) {
    return false;
  }
  const auto start = _esdf.query(_start.x(), _start.y());
  if (!start.valid || !std::isfinite(start.distance) || start.cell_state == CellState::kUnknown) {
    return false;
  }
  const double length = (_end - _start).norm();
  if (!std::isfinite(length)) {
    return false;
  }
  const int steps = std::max(1, static_cast<int>(std::ceil(length / (0.5 * _esdf.resolution()))));
  double previous = start.distance;
  bool left_obstacle = !start.insideObstacle();
  for (int i = 1; i <= steps; ++i) {
    const Eigen::Vector2d p = _start + (_end - _start) * (static_cast<double>(i) / steps);
    const auto sample = _esdf.query(p.x(), p.y());
    if (
      !sample.valid || !std::isfinite(sample.distance) ||
      (left_obstacle && sample.insideObstacle()) ||
      sample.distance + 1e-6 < std::min(previous, _minimum_clearance)) {
      return false;
    }
    left_obstacle = left_obstacle || !sample.insideObstacle();
    previous = sample.distance;
  }
  return true;
}

bool RecoveryDecider::planEscapeDirection(
  const Esdf2D & _esdf, const Eigen::Vector2d & _position, const RecoveryConfig & _config,
  Eigen::Vector2d * _direction, double * _best_clearance, bool _log_transitions,
  const Eigen::Vector2d & _preferred_direction)
{
  if (_direction == nullptr) {
    return false;
  }
  _direction->setZero();
  if (_best_clearance != nullptr) {
    *_best_clearance = -1.0;
  }
  if (!_position.allFinite() || !_esdf.valid()) {
    return false;
  }
  const auto here = _esdf.query(_position.x(), _position.y());
  if (!here.valid || !std::isfinite(here.distance)) {
    return false;
  }

  const double radius = (std::isfinite(_config.search_radius) && _config.search_radius > 0.0)
                          ? _config.search_radius
                          : 0.4;
  const auto usable = [&](const Eigen::Vector2d & direction, double * clearance) {
    const Eigen::Vector2d end = _position + radius * direction;
    const auto sample = _esdf.query(end.x(), end.y());
    if (
      !sample.valid || !std::isfinite(sample.distance) || sample.insideObstacle() ||
      (here.distance < _config.escaped_clearance && sample.distance <= here.distance + 1e-6) ||
      !isEscapeSegmentSafe(_esdf, _position, end, _config.minimum_clearance)) {
      return false;
    }
    *clearance = sample.distance;
    return true;
  };
  // Prefer the route only if the complete escape corridor continuously improves
  // the current clearance, with no occupied/unknown cell or map edge in
  // between.
  if (
    !here.insideObstacle() && here.distance > 0 && _preferred_direction.allFinite() &&
    _preferred_direction.norm() > 1e-6 && std::isfinite(_config.search_radius) &&
    _config.search_radius > 0) {
    const Eigen::Vector2d preferred = _preferred_direction.normalized();
    const double step = std::max(1e-4, std::min(.025, .5 * _esdf.resolution()));
    const double lookahead = std::min(_config.search_radius, 2.0);
    const int count = std::max(1, static_cast<int>(std::ceil(lookahead / step)));
    double previous = here.distance;
    bool increasing = true;
    for (int i = 1; i <= count; ++i) {
      const Eigen::Vector2d point = _position + preferred * (lookahead * i / count);
      const auto sample = _esdf.query(point.x(), point.y());
      const double extent = _config.stuck_clearance;
      const bool covered = _esdf.query(point.x() - extent, point.y()).valid &&
                           _esdf.query(point.x() + extent, point.y()).valid &&
                           _esdf.query(point.x(), point.y() - extent).valid &&
                           _esdf.query(point.x(), point.y() + extent).valid;
      if (
        !sample.valid || sample.insideObstacle() || !std::isfinite(sample.distance) || !covered ||
        sample.distance + 1e-6 < previous) {
        increasing = false;
        break;
      }
      previous = sample.distance;
    }
    if (increasing && previous >= here.distance + .01) {
      *_direction = preferred;
      if (_best_clearance) {
        *_best_clearance = previous;
      }
      return true;
    }
  }

  if (here.gradient_valid && here.gradient.allFinite()) {
    const double norm = here.gradient.norm();
    if (std::isfinite(norm) && norm > 1e-9 && norm >= _config.gradient_epsilon) {
      const Eigen::Vector2d direction = here.gradient / norm;
      double clearance;
      if (usable(direction, &clearance)) {
        *_direction = direction;
        if (_best_clearance != nullptr) {
          *_best_clearance = here.distance;
        }
        return true;
      }
    }
  }
  const int samples = (_config.search_samples > 0) ? _config.search_samples : 36;
  double best = -std::numeric_limits<double>::infinity();
  for (int i = 0; i < samples; ++i) {
    const double angle = 2.0 * M_PI * i / samples;
    const Eigen::Vector2d direction(std::cos(angle), std::sin(angle));
    double clearance;
    if (usable(direction, &clearance) && clearance > best) {
      best = clearance;
      *_direction = direction;
    }
  }
  if (!std::isfinite(best)) {
    return false;
  }
  if (_best_clearance != nullptr) {
    *_best_clearance = best;
  }
  if (_log_transitions) {
    logCircularSearch(best, std::atan2(_direction->y(), _direction->x()) * 180.0 / M_PI);
  }
  return true;
}

// -----------------------------------------------------------------------------
// 2b) 脱困路径（沿方向场前推，供可视化）
// -----------------------------------------------------------------------------

bool RecoveryDecider::traceEscapePath(
  const Esdf2D & _esdf, const Eigen::Vector2d & _start, const RecoveryConfig & _config,
  double _step, int _max_steps, std::vector<Eigen::Vector2d> * _path,
  const Eigen::Vector2d & _preferred_direction)
{
  if (_path == nullptr) {
    return false;
  }
  _path->clear();
  if (!_start.allFinite() || !_esdf.valid()) {
    return false;
  }
  _path->push_back(_start);

  const double step = (std::isfinite(_step) && _step > 0.0) ? _step : 0.1;
  const int max_steps = (_max_steps > 0) ? _max_steps : 64;

  Eigen::Vector2d current = _start;
  for (int i = 0; i < max_steps; ++i) {
    // 每步都重算方向：这正是"路径可能不是直线"的来源，也是它比一根箭头更有信息量的原因。
    // `_log_transitions = false`：这是可视化用的预演，不该在每个控制周期刷环形搜索日志。
    Eigen::Vector2d direction = Eigen::Vector2d::Zero();
    double best_clearance = -1.0;
    if (!planEscapeDirection(
          _esdf, current, _config, &direction, &best_clearance, false, _preferred_direction)) {
      // 走到方向场给不出方向的区域（地图外 / 全方向采样无效）：路径就到这里。
      return _path->size() > 1;
    }

    const Eigen::Vector2d next = current + direction * step;
    if (!isEscapeSegmentSafe(_esdf, current, next, _config.minimum_clearance)) {
      return _path->size() > 1;
    }
    current = next;
    _path->push_back(current);

    // 已经走出卡死区就收尾：再往前是正常导航该走的路，不属于"脱困路径"。
    const EsdfQueryResult here = _esdf.query(current.x(), current.y());
    if (!here.valid) {
      return true;
    }
    if (std::isfinite(here.distance) && here.distance > _config.escaped_clearance) {
      return true;
    }
  }
  return _path->size() > 1;
}

// -----------------------------------------------------------------------------
// 3) 脱困成功判定
// -----------------------------------------------------------------------------

bool RecoveryDecider::inRecovery(double _now_sec) const
{
  if (!recovery_active_ || !isTimeValid(_now_sec) || last_recovery_start_sec_ < 0.0) {
    return false;
  }
  return _now_sec >= last_recovery_start_sec_ &&
         (_now_sec - last_recovery_start_sec_) <= config_.window_sec;
}

void RecoveryDecider::finishRecovery(bool _success, double _now_sec)
{
  recovery_active_ = false;
  if (_success) {
    consecutive_failures_ = 0;
    last_failure_sec_ = -1.0;
  }
  if (isTimeValid(_now_sec)) {
    last_recovery_end_sec_ = _now_sec;
  }
}

RecoveryExit RecoveryDecider::updateRecovery(
  double _now_sec, const Eigen::Vector2d & _position, const Esdf2D & _esdf, double _clearance,
  Eigen::Vector2d * _escape_velocity, bool _log_transitions)
{
  if (_escape_velocity != nullptr) {
    _escape_velocity->setZero();
  }
  if (!recovery_active_) {
    return RecoveryExit::kNone;
  }
  // 期限不依赖位姿、地图或净空；超时后不能再被一帧净空虚高判为成功。
  if (!isTimeValid(_now_sec) || !inRecovery(_now_sec)) {
    last_exit_ = "timeout";
    finishRecovery(false, _now_sec);
    rememberSessionAnchor(_position);
    return RecoveryExit::kTimeout;
  }

  // 有效窗口内才允许按净空判成功。
  //
  // 判据是**单帧、单点**的位置判据（与参考实现一致）：只看自身净空，不校验速度、
  // 也不校验"新轨迹是否可解"。超时后回到重规划，由重规划自己证明是否真的脱困。
  if (std::isfinite(_clearance) && _clearance > config_.escaped_clearance) {
    last_exit_ = "escaped";
    finishRecovery(true, _now_sec);
    rememberSessionAnchor(_position);
    if (_escape_velocity != nullptr) {
      _escape_velocity->setZero();
    }
    return RecoveryExit::kEscaped;
  }

  // 按**当前位置**重算方向（见头文件说明：不能沿用进入脱困时那一个）。
  // 刻意放在成功/超时判定**之后**：已经该退出的周期没必要再花一次
  // ESDF 环形搜索（最多 36 次查询）——这一点在 20~50 Hz 的控制周期里是有意义的。
  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  double best_clearance = -1.0;
  if (planEscapeDirection(
        _esdf, _position, config_, &direction, &best_clearance, _log_transitions,
        preferred_direction_)) {
    escape_velocity_ = direction * config_.escape_speed;
    last_escape_direction_ = direction;
    const EsdfQueryResult here = _esdf.query(_position.x(), _position.y());
    used_circular_search_ =
      !(here.gradient_valid && here.gradient.allFinite() && here.gradient.norm() > 1e-9 &&
        here.gradient.norm() >= config_.gradient_epsilon &&
        direction.isApprox(here.gradient.normalized(), 1e-6));
    circular_best_clearance_ = used_circular_search_ ? best_clearance : -1.0;
  } else {
    escape_velocity_.setZero();
    last_exit_ = "no_direction";
    finishRecovery(false, _now_sec);
    rememberSessionAnchor(_position);
    return RecoveryExit::kNoDirection;
  }

  if (_escape_velocity != nullptr) {
    *_escape_velocity = escape_velocity_;
  }
  return RecoveryExit::kNone;
}

// -----------------------------------------------------------------------------
// Helpers
// -----------------------------------------------------------------------------

bool RecoveryDecider::isTimeValid(double _now_sec)
{
  return std::isfinite(_now_sec) && _now_sec >= 0.0;
}

const char * toString(RecoveryDecision _decision)
{
  switch (_decision) {
    case RecoveryDecision::kNone:
      return "none";
    case RecoveryDecision::kEscape:
      return "escape";
    case RecoveryDecision::kNoEscapeDirection:
      return "no_escape_direction";
    case RecoveryDecision::kRepeatSuppressed:
      return "repeat_suppressed";
  }
  return "unknown";
}

const char * toString(RecoveryExit _exit)
{
  switch (_exit) {
    case RecoveryExit::kNone:
      return "none";
    case RecoveryExit::kEscaped:
      return "escaped";
    case RecoveryExit::kNoDirection:
      return "no_direction";
    case RecoveryExit::kTimeout:
      return "timeout";
  }
  return "unknown";
}

}  // namespace srm27_minco_core
