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

#include "srm27_minco_controller/command_frame.hpp"

#include "srm27_map_core/esdf_2d.hpp"

namespace srm27_minco_controller
{

bool resolveCommandFrame(
  const std::string & _command_frame, const std::string & _base_frame,
  const std::string & _fake_base_frame, CommandFrameMode & _mode, std::string * _reason)
{
  const auto fail = [&_reason](const std::string & _message) {
    if (_reason != nullptr) {
      *_reason = _message;
    }
    return false;
  };

  if (_command_frame.empty()) {
    return fail("command_frame must not be empty");
  }
  if (_command_frame == _base_frame) {
    _mode = CommandFrameMode::kRobotBase;
    return true;
  }
  if (_command_frame == _fake_base_frame) {
    _mode = CommandFrameMode::kOdomAlignedFake;
    return true;
  }
  // 关键：不允许"第三个名字"。命名与实际是否旋转必须一一对应，否则"到底转了几次"
  // 就成了隐含约定，而重复旋转的表现（psi≈pi/2 时前进变侧移）极难现场定位。
  return fail(
    "command_frame='" + _command_frame + "' 既不是 base_frame='" + _base_frame +
    "' 也不是 fake_base_frame='" + _fake_base_frame + "'");
}

Eigen::Vector2d brakingPathLimitedVelocity(
  const srm27_map_core::Esdf2D & _esdf, const Eigen::Vector2d & _position,
  const Eigen::Vector2d & _velocity, double _required_clearance, double _braking_deceleration,
  double _reaction_latency)
{
  const auto here = _esdf.query(_position.x(), _position.y());
  if (
    !here.valid || !_velocity.allFinite() || !std::isfinite(_required_clearance) ||
    _required_clearance < 0.0 || !std::isfinite(_braking_deceleration) ||
    _braking_deceleration <= 0.0 || !std::isfinite(_reaction_latency) || _reaction_latency < 0.0) {
    return Eigen::Vector2d::Zero();
  }
  const Eigen::Vector2d velocity = clearanceLimitedVelocity(
    _velocity, here.gradient, here.distance, _required_clearance, _braking_deceleration,
    _reaction_latency);
  const double speed = velocity.norm();
  if (speed < 1.0e-6) {
    return velocity;
  }

  const Eigen::Vector2d direction = velocity / speed;
  const double stopping_distance =
    speed * _reaction_latency + speed * speed / (2.0 * _braking_deceleration);
  const double step = 0.5 * _esdf.resolution();
  // If already inside the margin, allow an escape that does not reduce clearance.
  const double clearance = std::min(here.distance, _required_clearance);
  const auto clearAt = [&](double distance) {
    const Eigen::Vector2d point = _position + direction * distance;
    const auto query = _esdf.query(point.x(), point.y());
    return query.valid && query.distance + 1.0e-6 >= clearance;
  };

  double safe_distance = 0.0;
  while (safe_distance < stopping_distance) {
    double next = std::min(stopping_distance, safe_distance + step);
    if (clearAt(next)) {
      safe_distance = next;
      continue;
    }
    for (int i = 0; i < 5; ++i) {
      const double midpoint = (safe_distance + next) * 0.5;
      if (clearAt(midpoint)) {
        safe_distance = midpoint;
      } else {
        next = midpoint;
      }
    }
    const double denominator = _reaction_latency + std::sqrt(
                                                     _reaction_latency * _reaction_latency +
                                                     2.0 * safe_distance / _braking_deceleration);
    const double safe_speed = denominator > 0.0 ? 2.0 * safe_distance / denominator : 0.0;
    return direction * safe_speed;
  }
  return velocity;
}

Eigen::Vector2d limitExecutionVelocity(
  const srm27_map_core::Esdf2D & _esdf, const Eigen::Vector2d & _position,
  const Eigen::Vector2d & _requested, const Eigen::Vector2d & _measured, double _required_clearance,
  double _braking_deceleration, double _reaction_latency)
{
  if (!_measured.allFinite() || !_requested.allFinite()) {
    return Eigen::Vector2d::Zero();
  }
  const Eigen::Vector2d measured_limit = brakingPathLimitedVelocity(
    _esdf, _position, _measured, _required_clearance, _braking_deceleration, _reaction_latency);
  Eigen::Vector2d command = _requested;
  if ((_measured - measured_limit).norm() > 1.0e-6) {
    // The serial/smoother ramps cannot immediately redirect the measured
    // velocity. Keep its approach component within the available braking room.
    const Eigen::Vector2d approach = _measured.normalized();
    const double safe_approach = std::max(0.0, measured_limit.dot(approach));
    command -= std::max(0.0, command.dot(approach) - safe_approach) * approach;
  }
  return brakingPathLimitedVelocity(
    _esdf, _position, command, _required_clearance, _braking_deceleration, _reaction_latency);
}

Eigen::Vector2d projectBrakingVelocity(
  const srm27_map_core::Esdf2D & esdf, const Eigen::Vector2d & position,
  const Eigen::Vector2d & requested, const Eigen::Vector2d & measured, double clearance,
  double deceleration, double latency)
{
  using Vector = Eigen::Vector2d;
  if (
    !position.allFinite() || !requested.allFinite() || !measured.allFinite() ||
    !std::isfinite(clearance) || clearance < 0.0 || !std::isfinite(deceleration) ||
    deceleration <= 0.0 || !std::isfinite(latency) || latency < 0.0) {
    return Vector::Zero();
  }
  const auto start = esdf.query(position.x(), position.y());
  if (!start.valid) {
    return Vector::Zero();
  }
  if (start.distance < clearance) {
    return limitExecutionVelocity(
      esdf, position, requested, measured, clearance, deceleration, latency);
  }
  const double speed = requested.norm();
  if (speed < 1.0e-6 || !std::isfinite(speed) || !std::isfinite(measured.norm())) {
    return Vector::Zero();
  }

  // Find the first obstacle along a complete reaction + braking ray. The
  // surface normal there may differ from that of the nearest obstacle here.
  const double step = 0.5 * esdf.resolution();
  struct Ray
  {
    double length;
    Vector normal;
    bool blocked;
  };
  const auto trace = [&](const Vector & dir, double v) -> Ray {
    const double length = v * (latency + v / (2.0 * deceleration));
    for (double s = 0.0; s < length;) {
      const double next = std::min(length, s + step);
      const Vector point = position + dir * next;
      const auto q = esdf.query(point.x(), point.y());
      if (!q.valid || q.distance < clearance) {
        Vector normal = dir;
        if (
          q.valid && q.gradient_valid && q.gradient.allFinite() && q.gradient.norm() > 1.0e-6 &&
          q.gradient.normalized().dot(dir) < -0.05) {
          normal = -q.gradient.normalized();
        }
        return {s, normal, true};
      }
      s = next;
    }
    return {length, Vector::Zero(), false};
  };

  // Limit approach to the obstacle in the measured direction, preserving
  // tangential motion. Apply this bound to every subsequent candidate.
  Vector closing = Vector::Zero();
  double closing_room = 0.0;
  const double current_speed = measured.norm();
  if (current_speed > 1.0e-6) {
    const Vector direction = measured / current_speed;
    const auto hit = trace(direction, current_speed);
    if (hit.blocked) {
      closing = hit.normal;
      closing_room = closing.dot(direction) * hit.length;
    }
  }
  // Solve v * (latency + v / (2a)) = distance for the speed actually
  // emitted. The unconstrained MPC speed need not be attainable in a bend.
  const auto speedForRoom = [&](double distance) {
    return distance > 0.0
             ? 2.0 * distance /
                 (latency + std::sqrt(latency * latency + 2.0 * distance / deceleration))
             : 0.0;
  };
  const double bound = closing_room / (latency + speed / (2.0 * deceleration));
  Vector command = requested - std::max(0.0, requested.dot(closing) - bound) * closing;
  const Vector forward = requested / speed;
  const Vector side(-forward.y(), forward.x());
  // Reject any candidate that points backwards or exceeds the measured
  // approach bound. Do not impose a speed floor if no safe command exists.
  Vector best = Vector::Zero();
  double best_score = 0.0;
  const auto consider = [&](const Vector & candidate) {
    const double v = candidate.norm();
    if (
      v < 1.0e-6 ||
      candidate.dot(closing) * (latency + v / (2.0 * deceleration)) > closing_room + 1.0e-8) {
      return;
    }
    double score = candidate.dot(forward) - 0.35 * std::abs(candidate.dot(side));
    if (score <= best_score) {
      return;
    }
    // Prefer room on the approach, not just a collision-free stopping point.
    const double length = v * (latency + v / (2.0 * deceleration));
    const Vector middle = position + (0.50 * length / v) * candidate;
    const auto q = esdf.query(middle.x(), middle.y());
    if (!q.valid || q.distance < clearance) {
      return;
    }
    // A sharp approach leaves too little room to turn once the drive
    // responds. Compare the near part of each checked braking ray as well.
    const Vector approach = position + (std::min(0.14, 0.35 * length) / v) * candidate;
    const auto entry = esdf.query(approach.x(), approach.y());
    if (!entry.valid || entry.distance < clearance) {
      return;
    }
    const double margin = 0.65 * entry.distance + 0.35 * q.distance - clearance;
    score *= 1.0 - 9.0 * std::max(0.0, 0.045 - margin);
    if (score > best_score) {
      best_score = score;
      best = candidate;
    }
  };
  for (int i = 0; i < 3 && command.norm() > 1.0e-6; ++i) {
    const double v = command.norm();
    const Vector dir = command / v;
    const auto hit = trace(dir, v);
    if (!hit.blocked) {
      consider(command);
      if (best_score >= speed - 1.0e-8) {
        return best;
      }
      break;
    }
    const double limit = hit.normal.dot(dir) * hit.length / (latency + v / (2.0 * deceleration));
    command -= std::max(0.0, command.dot(hit.normal) - limit) * hit.normal;
  }
  // In a narrow bend two opposing planes can alternate. Select a checked
  // direction within 20 degrees of the MPC command, in half-degree steps.
  constexpr double half_degree = 0.008726646259971648;
  for (int i = 0; i <= 80; ++i) {
    const double angle = (i % 2 ? -1 : 1) * ((i + 1) / 2) * half_degree;
    const Vector dir = std::cos(angle) * forward + std::sin(angle) * side;
    double cap = speed;
    if (dir.dot(closing) > 0.0) {
      cap = std::min(cap, speedForRoom(closing_room / dir.dot(closing)));
    }
    if (cap * (std::cos(angle) - 0.35 * std::abs(std::sin(angle))) <= best_score) {
      continue;
    }
    const auto hit = trace(dir, cap);
    if (hit.blocked) {
      cap = speedForRoom(hit.length);
    }
    consider(cap * dir);
  }
  return best;
}

}  // namespace srm27_minco_controller
