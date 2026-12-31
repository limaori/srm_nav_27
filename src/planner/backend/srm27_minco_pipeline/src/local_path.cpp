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

#include "srm27_minco_pipeline/local_path.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace srm27_minco_pipeline
{
namespace
{
constexpr double kEpsilon = 1.0e-6;

LocalPathEnd pointFailure(
  const Eigen::Vector2d & _point, const srm27_map_core::Esdf2D & _esdf, double _clearance)
{
  const auto query = _esdf.query(_point.x(), _point.y());
  // The entire circular footprint must remain in the observed map rectangle.
  if (
    !query.valid || !_esdf.query(_point.x() - _clearance, _point.y()).valid ||
    !_esdf.query(_point.x() + _clearance, _point.y()).valid ||
    !_esdf.query(_point.x(), _point.y() - _clearance).valid ||
    !_esdf.query(_point.x(), _point.y() + _clearance).valid) {
    return LocalPathEnd::kMapBoundary;
  }
  if (query.insideObstacle() || query.distance < _clearance) {
    return LocalPathEnd::kBlocked;
  }
  return LocalPathEnd::kInvalid;
}

void appendPoint(std::vector<Eigen::Vector2d> & _points, const Eigen::Vector2d & _point)
{
  if (_points.empty() || (_points.back() - _point).norm() > kEpsilon) {
    _points.push_back(_point);
  }
}

bool clearSegment(
  const Eigen::Vector2d & _from, const Eigen::Vector2d & _to,
  const srm27_map_core::Esdf2D & _esdf, double _clearance, double _step)
{
  const int count = std::max(1, static_cast<int>(std::ceil((_to - _from).norm() / _step)));
  for (int i = 0; i <= count; ++i) {
    const Eigen::Vector2d point = _from + (_to - _from) * (static_cast<double>(i) / count);
    if (pointFailure(point, _esdf, _clearance) != LocalPathEnd::kInvalid) {
      return false;
    }
  }
  return true;
}
}  // namespace

std::uint64_t pathGeometryId(const std::vector<Eigen::Vector2d> & path)
{
  std::uint64_t result = path.size();
  for (const auto & point : path) {
    for (int axis = 0; axis < 2; ++axis) {
      result ^= std::hash<double>{}(point[axis]) + 0x9e3779b97f4a7c15ULL +
        (result << 6) + (result >> 2);
    }
  }
  return result;
}

void PathProgressTracker::reset()
{
  initialized_ = false;
  progress_ = 0.0;
}

std::vector<Eigen::Vector2d> PathProgressTracker::update(
  const std::vector<Eigen::Vector2d> & path, const Eigen::Vector2d & position,
  std::uint64_t path_id, std::uint64_t goal_id)
{
  if (path.size() < 2 || !position.allFinite() ||
    !std::all_of(path.begin(), path.end(), [](const auto & p) {return p.allFinite();}))
  {
    return {};
  }
  const bool new_route = !initialized_ || path_id != path_id_ || goal_id != goal_id_;
  double total = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double length = (path[i] - path[i - 1]).norm();
    if (length > kEpsilon) {total += length;}
  }
  // A rigid map-to-odom update may change the final arc by round-off.
  const double low = new_route ? 0.0 : std::min(progress_, total);
  const double high = new_route ? (position - path.front()).norm() + 0.5 :
    low + std::max(0.5, 1.5 * (position - previous_position_).norm() + 0.1);
  double arc = 0.0;
  double best = std::numeric_limits<double>::infinity();
  double selected_arc = low;
  std::size_t selected_segment = 0;
  Eigen::Vector2d projection = path.front();
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const Eigen::Vector2d delta = path[i + 1] - path[i];
    const double length = delta.norm();
    if (length <= kEpsilon) {
      continue;
    }
    if (arc > high) {
      break;
    }
    if (arc + length >= low) {
      const double from = std::max(0.0, (low - arc) / length);
      const double to = std::min(1.0, (high - arc) / length);
      const double alpha = std::clamp((position - path[i]).dot(delta) /
          delta.squaredNorm(), from, to);
      const Eigen::Vector2d candidate = path[i] + alpha * delta;
      const double distance = (candidate - position).squaredNorm();
      if (distance < best) {
        best = distance;
        selected_arc = arc + alpha * length;
        selected_segment = i;
        projection = candidate;
      }
    }
    arc += length;
  }
  if (!std::isfinite(best)) {
    return {};
  }
  // After a lateral yield inside a bend, the perpendicular foot can get
  // stuck before the turn. A short forward window then misses the outgoing
  // leg, sending the controller back towards the approach. Consider only
  // one nearby bend, and only while moving along a closer outgoing leg.
  const Eigen::Vector2d motion = position - previous_position_;
  if (!new_route && best > 0.25 * 0.25 && motion.norm() > 0.005 &&
    selected_segment + 2 < path.size())
  {
    const double lateral = std::sqrt(best);
    // On the inside of a right angle, two legs of roughly the lateral
    // offset separate the two projections. A rounded corner adds a small
    // arc. Keep this bounded and require forward motion on the exit.
    const double limit = std::min(low + 3.6, selected_arc + 2.5 * lateral);
    double station = selected_arc + (path[selected_segment + 1] - projection).norm();
    Eigen::Vector2d tangent = (path[selected_segment + 1] - path[selected_segment]).normalized();
    double turning = 0.0;
    double nearest = lateral - 0.05;
    for (std::size_t i = selected_segment + 1; i + 1 < path.size() && station < limit; ++i) {
      const Eigen::Vector2d leg = path[i + 1] - path[i];
      const double length = leg.norm();
      if (length <= kEpsilon) {
        continue;
      }
      const Eigen::Vector2d direction = leg / length;
      turning += std::acos(std::clamp(tangent.dot(direction), -1.0, 1.0));
      if (turning > 1.95) {
        break;  // Never search around a hairpin or across an entire loop.
      }
      tangent = direction;
      const double along = (position - path[i]).dot(direction);
      if (turning > 0.35 && motion.dot(direction) > 0.5 * motion.norm() &&
        along >= 0.0 && along <= length && station + along <= limit)
      {
        const Eigen::Vector2d candidate = path[i] + along * direction;
        const double distance = (candidate - position).norm();
        if (distance < nearest) {
          nearest = distance;
          projection = candidate;
          selected_segment = i;
          selected_arc = station + along;
        }
      }
      station += length;
    }
  }
  initialized_ = true;
  path_id_ = path_id;
  goal_id_ = goal_id;
  progress_ = selected_arc;
  previous_position_ = position;
  std::vector<Eigen::Vector2d> remaining{projection};
  for (std::size_t i = selected_segment + 1; i < path.size(); ++i) {
    appendPoint(remaining, path[i]);
  }
  return remaining;
}

static bool cropSnapshot(
  const srm27_map_core::GridSnapshot & map, const std::vector<Eigen::Vector2d> & path,
  const Eigen::Vector2d & position, double horizon, double margin,
  srm27_map_core::GridSnapshot & result, bool from_start)
{
  if (!map.valid() || path.empty() || (!from_start && path.size() < 2) || !position.allFinite() ||
    !std::isfinite(horizon) || horizon <= 0.0 || !std::isfinite(margin) || margin <= 0.0)
  {
    return false;
  }
  std::size_t nearest = 0;
  Eigen::Vector2d projection = path.front();
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (!path[i - 1].allFinite() || !path[i].allFinite()) {
      return false;
    }
    const Eigen::Vector2d delta = path[i] - path[i - 1];
    if (delta.squaredNorm() < kEpsilon * kEpsilon) {
      continue;
    }
    const double alpha = std::clamp(
      (position - path[i - 1]).dot(delta) / delta.squaredNorm(), 0.0, 1.0);
    const Eigen::Vector2d point = path[i - 1] + alpha * delta;
    if (!from_start && (point - position).squaredNorm() < best) {
      best = (point - position).squaredNorm();
      projection = point;
      nearest = i;
    }
  }
  if ((!from_start && !std::isfinite(best)) || !projection.allFinite()) {
    return false;
  }
  Eigen::Vector2d lower = position.cwiseMin(projection);
  Eigen::Vector2d upper = position.cwiseMax(projection);
  Eigen::Vector2d from = projection;
  double remaining = horizon;
  for (std::size_t i = nearest; i < path.size() && remaining > 0.0; ++i) {
    const Eigen::Vector2d delta = path[i] - from;
    const double length = delta.norm();
    const Eigen::Vector2d point = length > remaining
      ? Eigen::Vector2d(from + delta * (remaining / length)) : path[i];
    lower = lower.cwiseMin(point);
    upper = upper.cwiseMax(point);
    remaining -= length;
    from = path[i];
  }
  const auto index = [](double value, double origin, double resolution, int size) {
    return static_cast<int>(std::clamp(std::floor((value - origin) / resolution),
             0.0, static_cast<double>(size - 1)));
  };
  const int x0 = index(lower.x() - margin, map.originX(), map.resolution(), map.sizeX());
  const int y0 = index(lower.y() - margin, map.originY(), map.resolution(), map.sizeY());
  const int x1 = index(upper.x() + margin, map.originX(), map.resolution(), map.sizeX());
  const int y1 = index(upper.y() + margin, map.originY(), map.resolution(), map.sizeY());
  std::vector<srm27_map_core::CellState> cells;
  cells.reserve(static_cast<std::size_t>(x1 - x0 + 1) * (y1 - y0 + 1));
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      cells.push_back(map.cell(x, y));
    }
  }
  return result.reset(
    map.originX() + x0 * map.resolution(), map.originY() + y0 * map.resolution(),
    map.resolution(), x1 - x0 + 1, y1 - y0 + 1, std::move(cells),
    map.mapVersion(), map.stamp());
}

bool cropPlanningSnapshot(
  const srm27_map_core::GridSnapshot & map, const std::vector<Eigen::Vector2d> & path,
  const Eigen::Vector2d & position, double horizon, double margin,
  srm27_map_core::GridSnapshot & result)
{
  return cropSnapshot(map, path, position, horizon, margin, result, false);
}

bool cropUpcomingPlanningSnapshot(
  const srm27_map_core::GridSnapshot & map, const std::vector<Eigen::Vector2d> & path,
  const Eigen::Vector2d & position, double horizon, double margin,
  srm27_map_core::GridSnapshot & result)
{
  return cropSnapshot(map, path, position, horizon, margin, result, true);
}

std::vector<Eigen::Vector2d> improvePathClearance(
  const std::vector<Eigen::Vector2d> & _path, const srm27_map_core::Esdf2D & _esdf,
  double _target_clearance, double _max_displacement)
{
  auto result = _path;
  if (!std::isfinite(_target_clearance) || !std::isfinite(_max_displacement) ||
    _target_clearance <= 0.0 || _max_displacement <= 0.0)
  {
    return result;
  }
  // 12 步 × 0.05 m 覆盖默认 path_centering_max_displacement = 0.30 m。
  constexpr int kMaxSteps = 12;
  constexpr double kMaxStepLength = 0.05;
  // 单步净空增益低于 1 mm 视为已到 ESDF 脊线（通道中心），继续推只会横向抖动。
  constexpr double kMinGain = 1.0e-3;
  for (std::size_t i = 1; i + 1 < result.size(); ++i) {
    double travelled = 0.0;
    for (int step = 0; step < kMaxSteps; ++step) {
      const auto query = _esdf.query(result[i].x(), result[i].y());
      if (!query.valid || !query.gradient_valid || !query.gradient.allFinite() ||
        query.gradient.norm() < kEpsilon)
      {
        break;
      }
      const double remaining = _max_displacement - travelled;
      if (remaining <= kEpsilon) {
        break;
      }
      // 净空满足跟踪余量后保留原路线，避免把开阔侧的弯道推到位移上限。
      const double deficit = _target_clearance - query.distance;
      if (deficit <= kMinGain) {
        break;
      }
      double length = std::min({kMaxStepLength, remaining, deficit});
      bool improved = false;
      for (int trial = 0; trial < 6 && length > kEpsilon; ++trial) {
        const Eigen::Vector2d next = result[i] + length * query.gradient.normalized();
        const auto candidate = _esdf.query(next.x(), next.y());
        if (candidate.valid && candidate.distance > query.distance + kMinGain) {
          result[i] = next;
          travelled += length;
          improved = true;
          break;
        }
        length *= 0.5;
      }
      if (!improved) {
        break;
      }
    }
  }
  return result;
}

const char * toString(LocalPathEnd _end)
{
  switch (_end) {
    case LocalPathEnd::kGlobalGoal:
      return "global_goal";
    case LocalPathEnd::kHorizon:
      return "planning_horizon";
    case LocalPathEnd::kMapBoundary:
      return "map_boundary";
    case LocalPathEnd::kBlocked:
      return "blocked";
    case LocalPathEnd::kPathEnd:
      return "path_end";
    default:
      return "invalid";
  }
}

Eigen::Vector2d forwardPathDirection(
  const std::vector<Eigen::Vector2d> & _path, const Eigen::Vector2d & _position)
{
  if (!_position.allFinite()) {
    return Eigen::Vector2d::Zero();
  }
  double nearest = std::numeric_limits<double>::infinity();
  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  for (std::size_t i = 1; i < _path.size(); ++i) {
    if (!_path[i - 1].allFinite() || !_path[i].allFinite()) {
      return Eigen::Vector2d::Zero();
    }
    const Eigen::Vector2d delta = _path[i] - _path[i - 1];
    if (delta.squaredNorm() < kEpsilon * kEpsilon) {
      continue;
    }
    const double alpha =
      std::clamp((_position - _path[i - 1]).dot(delta) / delta.squaredNorm(), 0.0, 1.0);
    const double distance = (_path[i - 1] + alpha * delta - _position).squaredNorm();
    const Eigen::Vector2d candidate = _path[i] - _position;
    if (distance < nearest ||
      (distance <= nearest + kEpsilon * kEpsilon && direction.isZero() &&
      candidate.norm() > kEpsilon))
    {
      nearest = distance;
      direction.setZero();
      if (candidate.norm() > kEpsilon) {
        direction = candidate.normalized();
      }
    }
  }
  return direction;
}

Eigen::Vector2d upcomingPathDirection(
  const std::vector<Eigen::Vector2d> & path, const Eigen::Vector2d & position)
{
  if (!position.allFinite() || path.empty() || !path.front().allFinite()) {
    return Eigen::Vector2d::Zero();
  }
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (!path[i].allFinite()) {
      return Eigen::Vector2d::Zero();
    }
    if ((path[i] - path.front()).norm() <= kEpsilon) {
      continue;
    }
    const Eigen::Vector2d direction = path[i] - position;
    if (direction.norm() > kEpsilon) {
      return direction.normalized();
    }
  }
  return Eigen::Vector2d::Zero();
}

static LocalPathResult clipRoute(
  const std::vector<Eigen::Vector2d> & _path, const Eigen::Vector2d & _position,
  const srm27_map_core::Esdf2D & _esdf, const LocalPathConfig & _config, bool _path_ends_at_goal,
  bool allow_rejoin)
{
  LocalPathResult result;
  if (
    _path.empty() || (!_config.path_starts_at_progress && _path.size() < 2) ||
    !_position.allFinite() || !_esdf.valid() ||
    !std::isfinite(_config.horizon) || _config.horizon <= 0.0 ||
    !std::isfinite(_config.required_clearance) || _config.required_clearance < 0.0 ||
    !std::isfinite(_config.terminal_speed) || _config.terminal_speed < 0.0 ||
    !std::isfinite(_config.max_speed) || _config.max_speed <= 0.0 ||
    !std::isfinite(_config.braking_deceleration) || _config.braking_deceleration <= 0.0 ||
    !std::isfinite(_config.reaction_latency) || _config.reaction_latency < 0.0) {
    return result;
  }
  for (const auto & point : _path) {
    if (!point.allFinite()) {
      return result;
    }
  }

  // Nearest waypoint + 1 skips a corner when the robot has not reached that waypoint yet.
  // Project onto segments instead, then retain that segment's forward endpoint.
  std::size_t segment_index = 0;
  double best_distance = _config.path_starts_at_progress ? 0.0 :
    std::numeric_limits<double>::infinity();
  Eigen::Vector2d projection = _path.front();
  for (std::size_t i = 0; !_config.path_starts_at_progress && i + 1 < _path.size(); ++i) {
    const Eigen::Vector2d delta = _path[i + 1] - _path[i];
    if (delta.squaredNorm() < kEpsilon * kEpsilon) {
      continue;
    }
    const double alpha =
      std::clamp((_position - _path[i]).dot(delta) / delta.squaredNorm(), 0.0, 1.0);
    const Eigen::Vector2d candidate = _path[i] + alpha * delta;
    const double distance = (candidate - _position).squaredNorm();
    if (distance < best_distance) {
      best_distance = distance;
      segment_index = i;
      projection = candidate;
    }
  }
  if (!std::isfinite(best_distance)) {
    return result;
  }

  std::vector<Eigen::Vector2d> route{_position};
  appendPoint(route, projection);
  for (std::size_t i = segment_index + 1; i < _path.size(); ++i) {
    appendPoint(route, _path[i]);
  }
  result.points.push_back(_position);
  const auto start_failure = pointFailure(_position, _esdf, _config.required_clearance);
  if (start_failure != LocalPathEnd::kInvalid) {
    result.end = start_failure;
    return result;
  }

  const double horizon = std::min(_config.horizon, 20.0);
  const double step = std::max(1.0e-4, std::min(0.05, 0.5 * _esdf.resolution()));
  double accumulated = 0.0;
  std::size_t next_index = route.size();
  for (std::size_t i = 1; i < route.size(); ++i) {
    const Eigen::Vector2d from = route[i - 1];
    const Eigen::Vector2d delta = route[i] - from;
    const double length = delta.norm();
    const double take = std::min(length, std::max(0.0, horizon - accumulated));
    const Eigen::Vector2d direction = delta / length;
    const int count = std::max(1, static_cast<int>(std::ceil(take / step)));
    Eigen::Vector2d last_safe = from;
    for (int j = 1; j <= count; ++j) {
      const Eigen::Vector2d point = from + direction * (take * j / count);
      const auto failure = pointFailure(point, _esdf, _config.required_clearance);
      if (failure != LocalPathEnd::kInvalid) {
        // Try to reconnect before a short blocked prefix forces a full stop.
        // Only consider the same nearby branch and check the entire shortcut.
        const double prefix = accumulated + (last_safe - from).norm();
        if (failure == LocalPathEnd::kBlocked && prefix < 0.35)
        {
          result.end = failure;
          if (allow_rejoin) {
            double arc = accumulated;
            for (std::size_t k = i; k < route.size(); ++k) {
              arc += (route[k] - route[k - 1]).norm();
              if (arc > std::min(0.60, horizon)) {
                break;
              }
              if ((route[k] - _position).norm() < prefix + 0.10 ||
                !clearSegment(_position, route[k], _esdf, _config.required_clearance, step))
              {
                continue;
              }
              std::vector<Eigen::Vector2d> retry{_position};
              retry.insert(retry.end(), route.begin() + k, route.end());
              return clipRoute(retry, _position, _esdf, _config, _path_ends_at_goal, false);
            }
          }
          // A blocked millimetre prefix must not reset the planner failure counter.
          if (prefix < 0.02) {
            result.points.resize(1);
            return result;
          }
        }
        appendPoint(result.points, last_safe);
        result.end = failure;
        return result;
      }
      last_safe = point;
    }
    appendPoint(result.points, last_safe);
    accumulated += take;
    const bool route_finished = i + 1 == route.size() && take >= length - kEpsilon;
    if (route_finished) {
      result.end = _path_ends_at_goal ? LocalPathEnd::kGlobalGoal : LocalPathEnd::kPathEnd;
      return result;
    }
    if (accumulated >= horizon - kEpsilon) {
      result.end = LocalPathEnd::kHorizon;
      next_index = i;
      break;
    }
  }
  if (result.end != LocalPathEnd::kHorizon || result.points.size() < 2) {
    result.end = _path_ends_at_goal ? LocalPathEnd::kGlobalGoal : LocalPathEnd::kPathEnd;
    return result;
  }

  const double speed = std::min(_config.terminal_speed, _config.max_speed);
  if (speed <= kEpsilon) {
    return result;
  }
  // Check both the route continuation and a straight braking corridor aligned with the
  // terminal velocity. A corner or unknown/map edge must not turn into a cruise endpoint.
  const double stopping_distance = speed * _config.reaction_latency +
                                   speed * speed / (2.0 * _config.braking_deceleration) +
                                   _esdf.resolution();
  const Eigen::Vector2d end = result.points.back();
  const Eigen::Vector2d tangent = (end - result.points[result.points.size() - 2]).normalized();
  if (!clearSegment(
        end, end + stopping_distance * tangent, _esdf, _config.required_clearance, step)) {
    return result;
  }
  double remaining = stopping_distance;
  Eigen::Vector2d from = end;
  for (std::size_t i = next_index; i < route.size() && remaining > kEpsilon; ++i) {
    const Eigen::Vector2d delta = route[i] - from;
    const double length = delta.norm();
    if (length <= kEpsilon) {
      from = route[i];
      continue;
    }
    const double take = std::min(length, remaining);
    const Eigen::Vector2d to = from + delta * (take / length);
    if (!clearSegment(from, to, _esdf, _config.required_clearance, step)) {
      return result;
    }
    remaining -= take;
    from = route[i];
  }
  if (remaining <= kEpsilon) {
    result.terminal_speed = speed;
  }
  return result;
}

LocalPathResult extractLocalPath(
  const std::vector<Eigen::Vector2d> & _path, const Eigen::Vector2d & _position,
  const srm27_map_core::Esdf2D & _esdf, const LocalPathConfig & _config, bool _path_ends_at_goal)
{
  return clipRoute(_path, _position, _esdf, _config, _path_ends_at_goal, true);
}

}  // namespace srm27_minco_pipeline
