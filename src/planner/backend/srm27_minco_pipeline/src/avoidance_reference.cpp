// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include "srm27_minco_pipeline/avoidance_reference.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace srm27_minco_pipeline
{
namespace
{
using Point = Eigen::Vector2d;
using Path = std::vector<Point>;
constexpr double kStep = 0.20;
// Resolve openings narrower than one decimetre after footprint inflation.
constexpr double kOffset = 0.06;
constexpr int kSide = 24;
constexpr int kWidth = 2 * kSide + 1;
constexpr double kInf = std::numeric_limits<double>::infinity();

struct Section
{
  Point center;
  Point normal;
  double arc;
  double eta;
  double conflict{0.0};
};

double ramp(double x)
{
  x = std::clamp(x, 0.0, 1.0);
  return x * x * (3.0 - 2.0 * x);
}

// Earliest cruise arrival given the along-track speed. Used only to seed the
// optimizer. Its integrated obstacle cost uses the actual polynomial times.
double arrival(double distance, double initial, double limit, double accel)
{
  const double v = std::clamp(initial, 0.0, limit);
  const double gain = (limit * limit - v * v) / (2.0 * accel);
  if (distance <= gain) {
    return (std::sqrt(v * v + 2.0 * accel * distance) - v) / accel;
  }
  return (limit - v) / accel + (distance - gain) / limit;
}

double movingRisk(
  const PlanningRequest & r, const Point & p, const Section & row, double radius,
  std::size_t target = std::numeric_limits<std::size_t>::max(),
  const std::vector<double> & turnaround = {})
{
  const auto & field = r.velocity_field;
  const double t = row.eta;
  if (field.targets.empty()) {
    return 0.0;
  }
  double risk = 0.0;
  const double fade = ramp((1.2 - t) / 0.35);
  const bool single = target < field.targets.size();
  const auto end = single ? target + 1 : field.targets.size();
  for (std::size_t i = single ? target : 0; i < end; ++i) {
    const auto & car = field.targets[i];
    const Point delta = p - car.center;
    const double speed_sq = car.velocity.squaredNorm();
    // Allow for timing error at a crossing, especially if the vehicle
    // slows down while occluded. Neither branch is a hard occupancy.
    const double age = std::max(0.0, car.observation_age);
    const double projected = delta.dot(car.velocity) / std::max(speed_sq, 1.0e-6);
    const double forward = std::clamp(projected, 0.75 * t, 1.35 * t + 0.08);
    const double outer = radius + car.radius + 0.30 + 0.12 * t;
    double gap = outer - (delta - forward * car.velocity).norm();
    if (car.observation_age >= 0.0) {
      const double longitudinal = std::abs(car.velocity.dot(row.normal));
      const double parallel = ramp((0.80 - longitudinal / std::sqrt(speed_sq + 1.0e-6)) / 0.40);
      const double backtrack = turnaround.empty() ? t : std::max(0., t - turnaround[i]);
      const double reverse = parallel * std::min(0.85, backtrack);
      const double shift = std::clamp(projected, -age - reverse, t);
      const double coast = radius + car.radius + 0.26 - (delta - shift * car.velocity).norm();
      gap = std::max(gap, std::min(1.0, 0.48 + age + 0.42 * parallel) * coast);
    }
    risk = std::max(risk, fade * std::sqrt(car.confidence) * gap);
  }
  // The recent sweep is relevant when both vehicles share a lane. For
  // crossings use the time-aligned forecast above, so a departing vehicle
  // never leaves a virtual wall across the road.
  for (const auto & span : r.observed_motion) {
    if (single && span.target_index != target) {
      continue;
    }
    const double alignment = std::abs(span.axis.dot(row.normal));
    const double parallel = ramp((0.88 - alignment) / 0.42);
    if (parallel == 0.0) {
      continue;
    }
    const Point d = p - span.point;
    // The search seed accounts for the time it takes to brake and
    // reverse direction. The independent measured occupancy is unchanged.
    const double delay = span.target_index < turnaround.size() ? turnaround[span.target_index] : 0.;
    const double reach = std::min(span.length, span.speed * std::max(0., t + 0.24 - delay));
    const double along = std::clamp(d.dot(span.axis), -0.2, reach);
    const double distance = (d - along * span.axis).norm();
    const double gap = radius + span.radius + 0.32 - distance;
    const double coverage = ramp((1.52 - t) / 0.46);
    const double weight = (0.6 + 0.4 * span.confidence) * coverage * parallel;
    risk = std::max(risk, weight * gap);
  }
  return risk;
}

// A vehicle can pass behind us and turn back into the stopping area.
// A *measured* sweep along the final leg warrants delaying the lateral
// return. Do not extrapolate a crossing or turn a past hit into a wall.
double sweptApproach(const PlanningRequest & r, const Section & end, const LocalPathConfig & cfg)
{
  double offset = 0.0;
  // Include a short forecast for an approaching target. Only real, fresh
  // returns can start or extend the preference during a subsequent dropout.
  const auto consider =
    [&](const Point & start, const Point & axis, double length, double speed, double radius) {
      if (speed < 1.4 || std::abs(axis.dot(end.normal)) > 0.55) {
        return;
      }
      const Point delta = end.center - start;
      const double along = std::clamp(delta.dot(axis), 0.0, length);
      const Point gap = delta - along * axis;
      const double safe = cfg.required_clearance + radius;
      if (gap.norm() > safe + 0.15 || delta.norm() > speed * 1.15 + safe) {
        return;
      }
      double side = gap.dot(end.normal);
      if (std::abs(side) < 0.15) {
        side = (r.state.position() - end.center).dot(end.normal);
        if (std::abs(side) < 0.20) {
          return;
        }
      }
      const double width = std::clamp(safe + 0.44 - std::abs(gap.dot(end.normal)), 0.54, 0.80);
      if (width > std::abs(offset)) {
        offset = std::copysign(width, side);
      }
    };
  const auto fresh = [](const auto & car) {
    return car.observation_age >= 0.0 && car.observation_age <= 0.20 && car.confidence >= 0.45;
  };
  for (const auto & car : r.velocity_field.targets) {
    const double speed = car.velocity.norm();
    if (fresh(car) && speed >= 1.4) {
      consider(car.center, car.velocity / speed, speed * 0.60, speed, car.radius);
    }
  }
  for (const auto & span : r.observed_motion) {
    if (
      span.target_index < r.velocity_field.targets.size() && span.length > 0.45 &&
      fresh(r.velocity_field.targets[span.target_index])) {
      consider(span.point, span.axis, span.length, span.speed, span.radius);
    }
  }
  return offset;
}

// Sample an ordered suffix. Never find a new projection on a different leg.
std::vector<Section> sections(
  const PlanningRequest & r, const LocalPathConfig & cfg, const Path & path)
{
  std::vector<Section> rows;
  const double length = std::min(20.0, cfg.horizon) + 1.0;
  double arc = 0.0;
  // The route owner keeps progress monotone. After braking or being
  // pushed back, fill the missing approach without reprojecting onto an
  // older route branch. This prefix is local and is validated as usual.
  const auto next = std::find_if(path.begin() + 1, path.end(), [&](const Point & p) {
    return (p - path.front()).squaredNorm() > 1e-6;
  });
  if (next != path.end()) {
    const Point tangent = (*next - path.front()).normalized();
    const double behind = tangent.dot(path.front() - r.state.position());
    if (behind > kStep && behind < 2.5) {
      for (double s = 0.0; s < behind; s += kStep) {
        rows.push_back({path.front() + tangent * (s - behind), Point::Zero(), s, 0.0});
      }
      arc = behind;
    }
  }
  for (std::size_t i = 1; i < path.size() && arc < length; ++i) {
    const Point delta = path[i] - path[i - 1];
    const double size = delta.norm();
    if (!std::isfinite(size)) {
      return {};
    }
    if (size <= 1e-6) {
      continue;
    }
    while (rows.size() * kStep < std::min(arc + size, length) - 1e-6) {
      const double s = rows.size() * kStep;
      rows.push_back({path[i - 1] + delta * ((s - arc) / size), Point::Zero(), s, 0.0});
    }
    arc += size;
  }
  if (rows.empty()) {
    return {};
  }
  if (arc <= length + 1e-6) {
    if (rows.size() > 1 && arc - rows.back().arc < 0.08) {
      rows.pop_back();
    }
    rows.push_back({path.back(), Point::Zero(), arc, 0.0});
  }
  double initial = 0.0;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    auto & row = rows[i];
    const Point chord =
      rows[std::min(i + 2, rows.size() - 1)].center - rows[i > 2 ? i - 2 : 0].center;
    const double dist = chord.norm();
    if (dist < 0.45 * kStep) {
      return {};
    }
    row.normal = Point(-chord.y(), chord.x()) / dist;
    if (i == 0) {
      initial = r.state.velocity.dot(chord) / dist;
    }
    row.eta = arrival(row.arc, initial, cfg.max_speed, r.limits.max_linear_accel);
    if (row.arc > cfg.horizon + 0.05) {
      continue;
    }
    const auto cell = r.esdf->query(row.center.x(), row.center.y());
    if (!cell.valid) {
      continue;
    }
    const double blocked = ramp((cfg.required_clearance + 0.015 - cell.distance) / 0.10);
    const double encounter = movingRisk(r, row.center, row, cfg.required_clearance);
    row.conflict = std::max(blocked, ramp(encounter / 0.22));
  }
  return rows;
}

struct Node
{
  Point p{Point::Zero()};
  double cost{kInf};
  int parent{-1};
};

double distanceToPrevious(const Path & path, const Point & p)
{
  double d2 = 0.5 * 0.5;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Point delta = path[i] - path[i - 1];
    const Point diff = p - path[i - 1];
    const double t = std::clamp(diff.dot(delta) / std::max(1e-8, delta.squaredNorm()), 0.0, 1.0);
    d2 = std::min(d2, (diff - t * delta).squaredNorm());
  }
  return d2;
}

// Estimate the available car-centre separation on each side of an
// encounter, including the current vehicle footprint and both road walls.
// Prefer the wider opening before a pass. While alongside, disallow
// switching across the target. The live ESDF still governs feasibility.
struct Opening
{
  Point center;
  Point side;
  double arc;
  double reach;
  double separation;
  double weight;
  double committed{0.0};
  double stop_before{kInf};
};

// Width of the *connected* opening. Other vehicles can mask a wide
// shoulder in a live scan. Use the surveyed, footprint-inflated road for
// this preference when available. The lattice still checks the live ESDF.
double openingWidth(
  const PlanningRequest & r, const Point & center, const Point & side, double clearance)
{
  const Point axis(side.y(), -side.x());
  const auto free = [&](const Point & p) {
    if (r.road_space) {
      return r.road_space->cellAt(p.x(), p.y()) == srm27_map_core::CellState::kFree;
    }
    const auto cell = r.esdf->query(p.x(), p.y());
    return cell.valid && !cell.insideObstacle() && cell.distance >= clearance + 0.01;
  };
  double width = 0.0;
  // With only a live grid, the target itself can occlude the inner cells.
  for (int i = r.road_space ? 1 : 16; i <= 30; ++i) {
    const Point p = center + (0.04 * i) * side;
    if (free(p) && free(p - 0.30 * axis) && free(p + 0.30 * axis)) {
      width = 0.04 * i;
    } else if (r.road_space || width > 0.0) {
      break;
    }
  }
  return width;
}

// If a slower vehicle is weaving in a road too narrow for independent
// lanes, following with a reserve is safer than racing successive
// gaps on opposite walls. Only use confirmed motion in the present road
// section. A clear shoulder alongside an oncoming vehicle stays available.
struct Follow
{
  double distance{kInf};
  Point end{Point::Zero()};
};

void followIfNarrow(
  Follow & follow, const PlanningRequest & r, const LocalPathConfig & cfg, const Point & seen,
  const Point & n, const Point & travel, double required, double speed, const Point & sweep,
  const Point & recent)
{
  const Point axis(n.y(), -n.x());
  const Point delta = seen - r.state.position();
  const double gap = delta.dot(axis);
  if (
    gap < required + 0.12 || gap > 2.55 || std::abs(delta.dot(n)) > 1.0 || speed < 0.26 ||
    speed > 1.68) {
    return;
  }
  const double left = openingWidth(r, seen, n, cfg.required_clearance);
  const double right = openingWidth(r, seen, -n, cfg.required_clearance);
  const double width = left + right;
  if (width < 1.0 || width > 2. * (required + 0.13)) {
    return;
  }
  const double forward = travel.dot(axis);
  const double drift = travel.dot(n);
  const double larger = std::max(left, right);
  const double margin = required + 0.20;
  // Use a measured direction only while it agrees with the current
  // velocity. A reversal, missing return or a narrow gap stays a follow.
  const bool coherent =
    recent.norm() > 0.12 && recent.dot(travel) > 0.86 * recent.norm() * travel.norm();
  const double drift_distance = coherent ? std::clamp(0.40 * drift, -0.32, 0.32) : 0.0;
  const double open_left = left - std::max(0., drift_distance);
  const double open_right = right + std::min(0., drift_distance);
  const double room = std::max(open_left, open_right);
  if (forward < -0.16) {
    if (larger >= margin || std::abs(delta.dot(n)) > 0.44) {
      return;
    }
  } else {
    // Project the most recent measured lane occupancy onto this section.
    // Do not race a shoulder which was covered at the start of a turn.
    const double lateral = sweep.dot(n);
    const double lane = std::max(left - std::max(0., lateral), right + std::min(0., lateral));
    // Both the recent displacement and the earlier measured sweep must
    // leave the same side wide enough. A brief change of heading at the
    // end of a weave is not evidence that the whole opening is free.
    // A leader moving out of the way need not stop a full-length
    // plan. Check both the measured mouth and the forecast, and never
    // overtake across the leader's current footprint.
    const bool clear_side =
      coherent && forward > 0.35 && room >= margin &&
      ((open_left >= margin && left - std::max(lateral, -recent.dot(n)) >= required + 0.12 &&
        delta.dot(n) < 0.20) ||
       (open_right >= margin && right + std::min(lateral, -recent.dot(n)) >= required + 0.12 &&
        delta.dot(n) > -0.20));
    if (clear_side || (lane >= margin && std::abs(drift) < 0.23 && forward > 0.38)) {
      return;
    }
  }
  // Use the reachable braking distance, preserving lateral room for
  // either direction. Never command a reverse or move the global poses.
  const double v = std::max(0., r.state.velocity.dot(axis));
  const double braking = v * (cfg.reaction_latency + 0.5 * v / cfg.braking_deceleration);
  const double distance =
    std::max({0.065, std::min(0.85, braking), gap - margin - 0.18 - 0.55 * std::max(0., -forward)});
  if (distance < follow.distance) {
    double lateral = std::clamp(delta.dot(n) + 0.5 * (left - right), -0.32, 0.32);
    // When an oncoming vehicle leaves too little time to stop between
    // us, use the wider shoulder while braking instead of creeping
    // straight ahead. The ordinary clipper and validator check the shift.
    if (
      forward < -0.45 &&
      ((coherent && room > required + 0.04) || (gap < margin + 0.58 && larger > required + 0.04))) {
      const double sign = open_left >= open_right ? 1. : -1.;
      const double width = sign > 0. ? left : right;
      lateral = std::clamp(delta.dot(n) + sign * (width - 0.06), -0.56, 0.56);
    } else if (coherent && std::abs(delta.dot(n)) > 0.44 && forward > 0.2) {
      // While alongside a weaving leader, brake on the current side.
      // A return towards the centre of the road would close the gap.
      const double centre = delta.dot(n);
      if (centre * lateral > 0.) {
        lateral = 0.;
      }
    }
    follow = {distance, r.state.position() + distance * axis + lateral * n};
  }
}

// A fast departing vehicle can briefly free only the lateral space
// behind it. Advancing diagonally across the last measured footprint
// then triggers a full brake in the guard. Use the omni drive to move
// across first, retaining a stopping boundary. Do not cut through the
// current grid or an unobserved shoulder to get there.
void lateralEntry(
  Follow & turn, const PlanningRequest & r, const LocalPathConfig & cfg, const Section & row,
  const Point & seen, const Point & normal, double clearance)
{
  const Point axis(row.normal.y(), -row.normal.x());
  const double sign = std::copysign(1., normal.dot(row.normal));
  const Point direction = sign * row.normal;
  const Point delta = seen - r.state.position();
  const double ahead = delta.dot(axis);
  const double across = delta.dot(direction);
  const double offset = (row.center - r.state.position()).dot(direction);
  if (
    ahead < clearance + 0.24 || ahead > 2.25 || across < 0.08 || offset < 0.38 ||
    axis.dot(r.state.velocity) < -0.15) {
    return;
  }
  const double advance = std::clamp(ahead - clearance - 0.48, 0.04, 0.24);
  const double distance = std::min(across + clearance + 0.20, offset + 0.84);
  const double step = std::max(0.01, std::min(0.04, 0.5 * r.esdf->resolution()));
  const int count = static_cast<int>(std::ceil(distance / step));
  Point last = r.state.position();
  for (int j = 1; j <= count; ++j) {
    const double u = static_cast<double>(j) / count;
    const Point p = r.state.position() + u * (advance * axis + distance * direction);
    const auto cell = r.esdf->query(p.x(), p.y());
    if (
      !cell.valid || cell.insideObstacle() || cell.distance < cfg.required_clearance + 0.02 ||
      (p - seen).norm() < clearance + 0.28) {
      break;
    }
    last = p;
  }
  const double crossed = (last - r.state.position()).dot(direction);
  if (crossed >= std::max(0.68, across + 0.20) && ahead < turn.distance) {
    turn = {ahead, last};
  }
}

std::vector<Opening> passingSpace(
  const std::vector<Section> & rows, const PlanningRequest & r, const LocalPathConfig & cfg,
  Follow & follow, Follow & turn, std::vector<double> & turnaround)
{
  std::vector<Opening> openings;
  for (std::size_t id = 0; id < r.velocity_field.targets.size(); ++id) {
    const auto & car = r.velocity_field.targets[id];
    const Point seen = car.center - std::max(0.0, car.observation_age) * car.velocity;
    const auto nearest =
      std::min_element(rows.begin(), rows.end(), [&](const Section & a, const Section & b) {
        return (a.center - seen).squaredNorm() < (b.center - seen).squaredNorm();
      });
    const Point tangent(nearest->normal.y(), -nearest->normal.x());
    const double arc = nearest->arc + (seen - nearest->center).dot(tangent);
    if (
      arc < -0.15 || arc > cfg.horizon + 0.65 ||
      std::abs(nearest->normal.dot(seen - nearest->center)) > 1.18) {
      continue;
    }
    Point sweep = Point::Zero();
    Point recent = Point::Zero();
    double speed = car.velocity.norm();
    double alignment = speed > 0.55 ? std::abs(car.velocity.dot(tangent)) / speed : 1.0;
    for (const auto & span : r.observed_motion) {
      if (span.target_index == id) {
        recent = span.recent;
        sweep = span.axis * std::min(span.length, 0.55);
        if (span.length <= 0.50) {
          break;
        }
        alignment = std::max(alignment, std::abs(span.axis.dot(tangent)));
        speed = std::max(speed, span.speed);
        break;
      }
    }
    if (alignment < 0.38) {
      continue;
    }
    // A conflict with one target never assigns passing sides to unrelated
    // vehicles on another bend or to a departing crossing.
    const bool conflict = std::any_of(rows.begin(), rows.end(), [&](const Section & row) {
      return row.conflict > 0.025 &&
             movingRisk(r, row.center, row, cfg.required_clearance, id) > 0.04;
    });
    const Point n = nearest->normal;
    const double required = cfg.required_clearance + car.radius;
    // Retain a briefly hidden leader only if its measured sweep still
    // covers the relevant part of this lane. A true crossing can clear.
    const double previous = (seen + sweep - nearest->center).dot(n);
    const bool shared = std::abs(previous) < required && std::abs(sweep.dot(tangent)) > 0.13;
    if (
      (conflict || shared) && r.road_space && n.dot(rows.front().normal) > 0.85 &&
      car.observation_age >= 0.0 && car.observation_age < 0.36 && car.confidence >= 0.33) {
      followIfNarrow(
        follow, r, cfg, seen, n, car.velocity, required,
        std::max({car.velocity.norm(), sweep.norm(), speed * 0.60}), sweep,
        car.observation_age <= 0.16 && car.confidence >= 0.58 ? recent : Point::Zero());
    }
    if (alignment < 0.60) {
      continue;
    }
    // Crossing the wake is possible only before drawing alongside.
    // Require real recent displacement in the measured heading, as the
    // longest observed sweep can point the other way after a reversal.
    const double forward = car.velocity.dot(tangent);
    const double drift = car.velocity.dot(n);
    const double separation = n.dot(r.state.position() - seen);
    const double ahead = (seen - r.state.position()).dot(tangent);
    const bool leaving = r.road_space && car.observation_age >= 0.0 && car.observation_age < 0.20 &&
                         car.confidence >= 0.58 && forward > 1.65 &&
                         forward > 0.78 * car.velocity.norm() && recent.dot(tangent) > 0.23 &&
                         recent.dot(car.velocity) > 0.85 * recent.norm() * car.velocity.norm() &&
                         n.dot(rows.front().normal) > 0.80 && ahead > required + 0.12 &&
                         ahead < 2.70;
    if (!conflict && !leaving) {
      continue;
    }
    Point opening = seen;
    bool closing_side = false;
    if (leaving) {
      turnaround[id] = std::min(0.80, 2. * forward / r.limits.max_linear_accel);
      if (separation * drift > 0.055 && recent.dot(n) * drift > 0.016) {
        const Point forecast = seen + 0.30 * car.velocity;
        const Point side = std::copysign(1., separation) * n;
        if (
          openingWidth(r, forecast, side, cfg.required_clearance) < required + 0.15 &&
          openingWidth(r, forecast, -side, cfg.required_clearance) > required + 0.14) {
          closing_side = true;
          opening = forecast;
          lateralEntry(turn, r, cfg, rows.front(), seen, -side, required);
        }
      }
    }
    if (!conflict && !closing_side) {
      continue;
    }
    // Project lateral commitment at the encounter, not at the start of
    // an unrelated incoming bend.
    const double projected = (r.state.position() - rows.front().center).dot(rows.front().normal) +
                             (nearest->center - seen).dot(n) +
                             0.22 * r.state.velocity.dot(rows.front().normal);
    // After clearing the centre of an oncoming footprint, crossing its
    // motion axis to gain a few centimetres on the other side is unsafe.
    // Preserve the near part of that choice through a reversal. A narrowing
    // can still shorten the local horizon to a validated stop.
    const bool committed = !closing_side && std::abs(separation) > 0.42 && arc <= 1.65 &&
                           n.dot(rows.front().normal) > 0.84 && car.observation_age >= 0.0;
    // A diagonal oncoming vehicle can occupy the initially wider
    // shoulder before we reach it. Rank the measured openings by the
    // space left during approach. A forecast may take space away but
    // cannot make a presently blocked shoulder passable.
    const bool closing_laterally =
      r.road_space && !committed && forward < -.25 && car.observation_age >= 0. &&
      car.observation_age < .20 && car.confidence >= .58 && recent.norm() > .12 &&
      recent.dot(car.velocity) > .86 * recent.norm() * car.velocity.norm() &&
      drift * recent.dot(n) > 0. && n.dot(rows.front().normal) > .84;
    const double motion =
      closing_laterally ? drift * std::clamp(nearest->eta + car.observation_age, 0., .65) : 0.;
    double best = -kInf;
    double selected = 0.0;
    double space = 0.0;
    for (double sign : {-1.0, 1.0}) {
      if ((committed && separation * sign < 0.0) || (closing_side && separation * sign > 0.)) {
        continue;
      }
      const double width = openingWidth(r, opening, sign * n, cfg.required_clearance);
      const double offset = sign * std::min(1.0, width);
      const double previous =
        r.previous_detour.empty() ? 0.0 : distanceToPrevious(r.previous_detour, seen + offset * n);
      const double available = width - std::max(0., sign * motion);
      const double score = available + (available >= required + 0.03 ? 1.0 : 0.0) -
                           0.15 * std::abs(offset - projected) - 1.60 * previous;
      if (score > best) {
        best = score;
        selected = sign;
        space = width;
      }
    }
    // Meeting a vehicle in a taper is possible only if the swept
    // opening, not just the gap at the time of the last return, is
    // wide enough. Stage alongside the wall before reaching the
    // narrowing. Re-evaluate on every scan and leave the waypoints intact.
    double limit = kInf;
    const double closing = -car.velocity.dot(tangent);
    const double drift_loss =
      std::clamp(selected * drift * (nearest->eta + car.observation_age), -.12, .24);
    // A newly opening lane can still be occupied by a braking or
    // reversing vehicle. Use the observed sweep when reserving space
    // for the stop. A receding forecast never grants permission to pass.
    const double used =
      closing_laterally ? std::max({0., selected * motion, -selected * recent.dot(n)}) : drift_loss;
    const double usable = space - used;
    const double reserve = required + 0.21;
    if (
      r.road_space && arc > 0.65 && arc < 2.5 && car.observation_age >= 0.0 &&
      car.observation_age < 0.25 && closing > 0.1 && alignment > 0.75 && usable < reserve &&
      n.dot(rows.front().normal) > 0.88) {
      const double gap = std::sqrt(reserve * reserve - std::pow(std::max(0., usable), 2));
      limit = std::max(0.40, arc - gap - 0.42 * closing);
    }
    if (space >= required || committed || (std::isfinite(limit) && space > 0.45)) {
      openings.push_back(
        {opening, selected * n, arc + (opening - seen).dot(tangent), std::min(1.35, speed * 0.65),
         std::clamp(space, required, required + 0.30), std::sqrt(car.confidence),
         committed ? std::min(std::abs(separation), required) : 0.0, limit});
    }
  }
  return openings;
}

double openingCost(const std::vector<Opening> & openings, const Section & row, const Point & p)
{
  double cost = 0.0;
  for (const auto & chosen : openings) {
    if (std::abs(chosen.side.dot(row.normal)) < 0.60) {
      continue;
    }
    const double keep = chosen.committed * ramp((0.82 - row.eta) / 0.40);
    if (keep > 0.0 && chosen.side.dot(p - chosen.center) < keep - 0.12) {
      return kInf;
    }
    const double d = std::abs(chosen.arc - row.arc);
    const double weight = chosen.weight * ramp((chosen.reach + 1.35 - d) / 0.94);
    const double deficit =
      std::clamp(chosen.separation - chosen.side.dot(p - chosen.center), 0.0, 1.2);
    cost += 34.0 * weight * deficit * deficit;
  }
  return cost;
}

// When entering a bend the ego loses speed along the incoming road.
// A following vehicle can reach our stopping corridor even if a constant
// speed prediction put it behind every point on the straight. Prefer a
// wider arc on the current side until the crossing is clear.
struct Follower
{
  Point center;
  Point axis;
  Point away;
  double speed;
  double clearance;
  double confidence;
};

std::vector<Follower> bendFollowers(
  const PlanningRequest & r, const LocalPathConfig & cfg, const std::vector<Section> & rows)
{
  std::vector<Follower> result;
  const Point n = rows.front().normal;
  const Point direction(n.y(), -n.x());
  if (
    r.state.velocity.dot(direction) < 0.45 ||
    std::none_of(rows.begin(), rows.end(), [&](const Section & row) {
      return row.arc < cfg.horizon && row.normal.dot(n) < 0.80;
    })) {
    return result;
  }
  for (const auto & car : r.velocity_field.targets) {
    const double speed = car.velocity.norm();
    if (
      car.observation_age < 0. || car.observation_age > 0.20 || car.confidence < 0.55 ||
      speed < 1.50 || car.velocity.dot(direction) < 0.82 * speed) {
      continue;
    }
    const Point axis = car.velocity / speed;
    const Point normal(-axis.y(), axis.x());
    const Point gap = r.state.position() - car.center;
    const double behind = gap.dot(axis);
    const double separation = gap.dot(normal);
    const double radius = cfg.required_clearance + car.radius + 0.24;
    if (
      behind <= 0. || behind > radius + 0.48 * speed || std::abs(separation) > radius ||
      std::abs(separation) < 0.10 || gap.dot(direction) <= 0.) {
      continue;
    }
    result.push_back(
      {car.center, axis, std::copysign(1., separation) * normal, speed, radius, car.confidence});
  }
  return result;
}

double bendCost(
  const std::vector<Follower> & cars, const Point & p, double time, const LocalPathConfig & cfg)
{
  if (cars.empty() || time >= 1.1) {
    return 0.;
  }
  double cost = 0.;
  // Account for the loss of forward travel under braking, capped at
  // the time to stop. The independent guard simulates the actual command.
  const double dt =
    std::min(std::max(0., time - cfg.reaction_latency), cfg.max_speed / cfg.braking_deceleration);
  const double reserve = 0.5 * cfg.braking_deceleration * dt * dt;
  for (const auto & car : cars) {
    const Point delta = p - car.center;
    const double lead =
      std::max(0., delta.dot(car.axis) - car.speed * (time + cfg.reaction_latency) - reserve);
    const double lateral = std::max(0., delta.dot(car.away));
    const double deficit = std::max(0., car.clearance - std::hypot(lead, lateral));
    cost += car.confidence * deficit * deficit;
  }
  return 125. * ramp((1.10 - time) / 0.52) * cost;
}

// A small lateral lattice disambiguates left/right at a head-on encounter.
// It is only built on conflict. Costs and memory here are preferences, never
// permission to drive through a blocked cell or an unknown map boundary.
Path detour(
  const std::vector<Section> & rows, const PlanningRequest & r, const LocalPathConfig & cfg,
  bool at_end, double approach_offset, bool & following)
{
  Follow follow;
  std::vector<double> turnaround(r.velocity_field.targets.size());
  Follow turn;
  const auto openings = passingSpace(rows, r, cfg, follow, turn, turnaround);
  if (turn.distance < follow.distance && rows.size() > 3 && turn.distance < rows.back().arc) {
    following = true;
    return {r.state.position(), 0.5 * (r.state.position() + turn.end), turn.end};
  }
  if (follow.distance + 0.50 < rows.back().arc && rows.size() > 3) {
    following = true;
    return {r.state.position(), 0.5 * (r.state.position() + follow.end), follow.end};
  }
  const auto followers = bendFollowers(r, cfg, rows);
  const bool committed = std::any_of(
    openings.begin(), openings.end(), [](const Opening & gap) { return gap.committed > 0.0; });
  const bool swept_stop = at_end && r.terminal_is_global_goal && std::abs(approach_offset) > 0.10;
  const bool approach =
    swept_stop ||
    (at_end && r.terminal_is_global_goal && !r.velocity_field.targets.empty() &&
     rows.back().arc > 0.70 && std::any_of(rows.begin(), rows.end(), [&](const Section & row) {
       return rows.back().arc - row.arc < 0.85 && row.conflict > 0.25;
     }));
  double staging = kInf;
  for (const auto & opening : openings) {
    staging = std::min(staging, opening.stop_before);
  }
  using Layer = std::array<Node, kWidth>;
  std::vector<Layer> layers(rows.size());
  auto & start = layers[0][kSide];
  start.p = r.state.position();
  start.cost = 0.0;
  const double initial = r.state.velocity.dot(rows.front().normal);
  const double reserve = cfg.required_clearance + 0.10;
  std::size_t reached = 0;
  int terminal = -1;
  for (std::size_t i = 1; i < rows.size(); ++i) {
    const auto & row = rows[i];
    double best = kInf;
    int last = -1;
    for (int j = 0; j < kWidth; ++j) {
      if (i + 1 == rows.size() && at_end && j != kSide) {
        continue;
      }
      const double offset = (j - kSide) * kOffset;
      auto & node = layers[i][j];
      node.p = row.center + offset * row.normal;
      const auto cell = r.esdf->query(node.p.x(), node.p.y());
      if (!cell.valid || cell.insideObstacle() || cell.distance < cfg.required_clearance) {
        continue;
      }
      const double risk = movingRisk(
        r, node.p, row, cfg.required_clearance, std::numeric_limits<std::size_t>::max(),
        turnaround);
      const double tight = std::max(0.0, reserve - cell.distance);
      double penalty = 86.0 * risk * risk + 46.0 * tight * tight + 0.065 * offset * offset;
      penalty += openingCost(openings, row, node.p) + bendCost(followers, node.p, row.eta, cfg);
      if (approach_offset != 0.0) {
        const double remaining = rows.back().arc - row.arc;
        const double envelope = ramp((1.85 - remaining) / 0.90) * ramp(remaining / 0.085);
        const double lateral = (node.p - row.center).dot(rows.back().normal);
        const double deficit = std::max(
          0.0,
          std::abs(approach_offset) * envelope - std::copysign(1.0, approach_offset) * lateral);
        penalty += 54.0 * envelope * deficit * deficit;
      }
      if (!r.previous_detour.empty()) {
        penalty += 6.0 * distanceToPrevious(r.previous_detour, node.p);
      }
      const int low = i == 1 ? kSide : std::max(0, j - 6);
      const int high = i == 1 ? kSide : std::min(kWidth - 1, j + 6);
      for (int k = low; k <= high; ++k) {
        const auto & prev = layers[i - 1][k];
        if (!std::isfinite(prev.cost)) {
          continue;
        }
        const Point step = node.p - prev.p;
        if (
          step.squaredNorm() > 0.50 * 0.50 || step.squaredNorm() < 0.025 * 0.025 ||
          step.x() * row.normal.y() - step.y() * row.normal.x() < -0.02) {
          continue;
        }
        double change = step.dot(row.normal) - initial * std::min(row.eta, 0.12);
        if (i > 1) {
          const Point before = prev.p - layers[i - 2][prev.parent].p;
          change = (step - before).norm();
        }
        const double cost = prev.cost + penalty + 2.9 * step.squaredNorm() + 5.0 * change * change;
        if (cost >= node.cost) {
          continue;
        }
        const Point mid = (node.p + prev.p) * 0.5;
        const auto q = r.esdf->query(mid.x(), mid.y());
        if (!q.valid || q.insideObstacle() || q.distance < cfg.required_clearance) {
          continue;
        }
        node.cost = cost;
        node.parent = k;
      }
      if (node.cost < best) {
        best = node.cost;
        last = j;
      }
    }
    if (last < 0 || row.arc > staging + 1.e-6) {
      break;
    }
    reached = i;
    terminal = last;
  }
  if (reached + 1 < rows.size() && rows[reached].arc < cfg.horizon + 0.3) {
    // A moving obstacle may cover the goal itself. Keep the safe lateral
    // approach as a local stopping trajectory. Never declare a new goal or
    // fall back to a straight line through the obstacle to get closer.
    if (
      !std::isfinite(staging) && !committed &&
      (!approach || rows.back().arc - rows[reached].arc > 0.95)) {
      return {};
    }
    // The last passing-side point can be close in *road arc* but still
    // well clear laterally. Trimming it here forces the short-path
    // fallback to drive directly into the vehicle covering the goal.
    while (reached > 0 && rows.back().arc - rows[reached].arc < 0.30 &&
           !(swept_stop && (layers[reached][terminal].p - rows.back().center).norm() >= 0.34)) {
      terminal = layers[reached][terminal].parent;
      --reached;
    }
  }
  if (reached < 2) {
    return {};
  }
  Path seed(reached + 1);
  for (std::size_t i = reached; i > 0; --i) {
    const auto & node = layers[i][terminal];
    seed[i] = node.p;
    terminal = node.parent;
  }
  seed.front() = start.p;
  // Smooth quantized offsets. Retain endpoints and keep the original lane
  // at any knot where averaging would remove the minimum clearance.
  for (int pass = 0; pass < 2; ++pass) {
    const auto old = seed;
    for (std::size_t i = 1; i + 1 < seed.size(); ++i) {
      // Do not cut across the last pass-side knots. MINCO smooths
      // the actual motion with its acceleration and terminal constraints.
      if (approach_offset != 0.0 && rows.back().arc - rows[i].arc < 0.16) {
        continue;
      }
      const Point p = 0.25 * (old[i - 1] + 2.0 * old[i] + old[i + 1]);
      const auto cell = r.esdf->query(p.x(), p.y());
      if (cell.valid && !cell.insideObstacle() && cell.distance >= cfg.required_clearance + 0.02) {
        seed[i] = p;
      }
    }
  }
  // The goal checker brakes on entry, before a polynomial ending at
  // the exact goal has completed its lateral return. When a recent sweep
  // threatens that stop, finish the along-road part of the pass first.
  // Keep the original route, and use only free lattice
  // points for this short braking prefix. Recheck on the next solve.
  if (
    swept_stop && seed.size() == rows.size() &&
    std::abs(r.terminal_direction.squaredNorm() - 1.) < 1.e-6) {
    const Point tangent = r.terminal_direction;
    const Point normal = std::copysign(1., approach_offset) * Point(-tangent.y(), tangent.x());
    const Point end = rows.back().center;
    const Point delta = r.state.position() - end;
    const double remain = -delta.dot(tangent);
    const double lateral = normal.dot(delta);
    const double closing = std::max(0., -r.state.velocity.dot(normal));
    const double projected =
      lateral - closing * (cfg.reaction_latency + 0.5 * closing / cfg.braking_deceleration);
    if (
      remain > kStep && remain < 1.10 && lateral > 0.22 &&
      projected < std::abs(approach_offset) + 0.10) {
      for (std::size_t i = seed.size() - 1; i > 0; --i) {
        const Point approach = seed[i] - end;
        const double left = -approach.dot(tangent);
        if (left > 0.13) {
          break;
        }
        if (approach.dot(normal) > cfg.required_clearance + 0.035 && remain - left > 0.095) {
          seed.resize(i + 1);
          break;
        }
      }
    }
  }
  return seed;
}
}  // namespace

AvoidanceReference adaptReference(
  const PlanningRequest & r, const LocalPathConfig & cfg, LocalPathResult & clipped)
{
  AvoidanceReference out;
  if (
    !r.adaptive_avoidance || !cfg.path_starts_at_progress || r.path.empty() || !r.esdf ||
    !r.esdf->valid() || !r.state.valid || !r.state.position().allFinite() ||
    !r.state.velocity.allFinite() || !r.limits.valid() || !(cfg.horizon > 0.0) ||
    !(cfg.max_speed > 0.0) || !(cfg.required_clearance > 0.0) ||
    !(r.avoidance_reference_ratio >= 0.0 && r.avoidance_reference_ratio <= 1.0)) {
    return out;
  }
  // The independent clipper and validator check the measured start
  // before any motion. A different seed cannot repair an occupied start.
  const auto start = r.esdf->query(r.state.x, r.state.y);
  if (!start.valid || start.insideObstacle() || start.distance < cfg.required_clearance) {
    out.conflict = start.valid;
    return out;
  }
  // Monotone progress can project to the end of the curve while the
  // vehicle is still a full footprint away laterally. Check its remaining
  // connection to the same goal; a one-pose suffix has no road tangent.
  // A short loop must not be replaced just because its endpoints meet.
  Path connection;
  if (
    r.terminal_is_global_goal && (r.path.back() - r.path.front()).norm() < kStep &&
    (r.state.position() - r.path.back()).norm() > 0.21) {
    double remaining = 0.;
    for (std::size_t i = 1; i < r.path.size() && remaining < kStep; ++i) {
      remaining += (r.path[i] - r.path[i - 1]).norm();
    }
    if (remaining < kStep) {
      connection = {r.state.position(), r.path.back()};
    }
  }
  if (connection.empty() && r.path.size() < 2) {
    return out;
  }
  auto rows = sections(r, cfg, connection.empty() ? r.path : connection);
  if (!rows.empty() && (rows.front().center - r.state.position()).norm() > 1.6) {
    // A large retreat can put the projection beyond the lateral search.
    // Check the same connector as the local clipper. Never search for a
    // different branch or change the stored progress or any route pose.
    Path approach{r.state.position()};
    approach.insert(approach.end(), r.path.begin(), r.path.end());
    rows = sections(r, cfg, approach);
  }
  if (rows.size() < 2) {
    out.conflict = clipped.end == LocalPathEnd::kBlocked;
    return out;
  }
  // The clipper samples the actual connection and the reference at half
  // a grid cell. Don't miss a blockage between two coarser sections.
  if (
    clipped.end == LocalPathEnd::kBlocked && !clipped.points.empty() &&
    std::none_of(
      rows.begin(), rows.end(), [](const Section & row) { return row.conflict > 0.025; })) {
    const Point & last = clipped.points.back();
    auto hit =
      std::min_element(rows.begin(), rows.end(), [&](const Section & a, const Section & b) {
        return (a.center - last).squaredNorm() < (b.center - last).squaredNorm();
      });
    hit->conflict = 1.;
  }
  const bool end = (rows.back().center - r.path.back()).norm() < 1e-6;
  const bool lateral_finish =
    !connection.empty() && std::abs(r.terminal_direction.squaredNorm() - 1.) < 1.e-6;
  if (end && r.terminal_is_global_goal && (connection.empty() || lateral_finish)) {
    auto terminal = rows.back();
    if (lateral_finish) {
      terminal.normal = Point(-r.terminal_direction.y(), r.terminal_direction.x());
    }
    out.observed_approach_offset = sweptApproach(r, terminal, cfg);
    out.approach_offset = out.observed_approach_offset != 0.0 ? out.observed_approach_offset
                                                              : r.previous_approach_offset;
  }
  out.conflict =
    out.observed_approach_offset != 0.0 ||
    std::any_of(rows.begin(), rows.end(), [](const Section & row) { return row.conflict > 0.025; });
  if (
    !out.conflict && out.approach_offset == 0.0 &&
    !(r.avoidance_release > 0.0 && !r.previous_detour.empty())) {
    return out;
  }
  if (std::abs(out.approach_offset) > 0.10 || (!connection.empty() && out.conflict)) {
    // Keep two short intervals for the turn into the original stop.
    // With a single interval the lateral step limit forces a diagonal
    // return into the sweep before we have drawn alongside the goal.
    for (const double remaining : {0.12, 0.045}) {
      const auto & prev = rows[rows.size() - 2];
      const auto & last = rows.back();
      const double step = last.arc - prev.arc;
      if (step < remaining + 0.035 && rows.size() > 2) {
        continue;
      }
      const double u = std::max(0.5, 1.0 - remaining / step);
      const Section inner = {
        prev.center + u * (last.center - prev.center), last.normal, prev.arc + u * step,
        prev.eta + u * (last.eta - prev.eta), std::max(prev.conflict, last.conflict)};
      rows.insert(rows.end() - 1, inner);
    }
  }
  if (rows.size() < 3) {
    return out;
  }
  if (lateral_finish && std::abs(out.approach_offset) > 0.10) {
    // At the last pose a lateral connector is almost perpendicular to
    // the road. Using its normal to select a passing side would swap
    // forward and lateral clearance, sending the car past the goal.
    // Keep the connector's timing and collision evidence. Express each
    // lateral search on the original final cross-section, stopping the
    // longitudinal projection at the requested goal.
    const Point goal = r.path.back();
    const Point tangent = r.terminal_direction;
    out.terminal_normal = Point(-tangent.y(), tangent.x());
    for (auto & row : rows) {
      const double back = std::max(0., (goal - row.center).dot(tangent));
      row.center = goal - back * tangent;
      row.normal = out.terminal_normal;
    }
  }
  bool following = false;
  auto seed = detour(rows, r, cfg, end, out.approach_offset, following);
  if (!seed.empty()) {
    const bool reached = end && seed.size() == rows.size();
    auto candidate = extractLocalPath(
      seed, r.state.position(), *r.esdf, cfg, reached && r.terminal_is_global_goal);
    if (
      candidate.points.size() > 1 &&
      (candidate.end == LocalPathEnd::kGlobalGoal ||
       (!reached && candidate.end == LocalPathEnd::kPathEnd &&
        (candidate.points.back() - r.state.position()).norm() >
          (following ? 0.04 : (std::abs(out.approach_offset) > 0.10 ? 0.10 : 0.30))) ||
       // A full-length detour may have to brake at a bend beyond the
       // horizon. A faster centreline endpoint does not clear a conflict.
       (candidate.end == LocalPathEnd::kHorizon &&
        (out.conflict || candidate.terminal_speed > 0.0 || clipped.terminal_speed <= 0.0)))) {
      clipped = std::move(candidate);
      out.detour = true;
    }
  }
  const std::size_t count = out.detour ? seed.size() : rows.size();
  out.stations.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    const auto & row = rows[i];
    double release = ramp(std::abs(out.approach_offset) / 0.32) *
                     ramp((2.05 - (rows.back().arc - row.arc)) / 0.95);
    // A smooth spatial envelope gives the optimizer room to start the turn
    // before a conflict and rejoin the unchanged centreline after passing it.
    for (const auto & other : rows) {
      const double distance = std::abs(other.arc - row.arc);
      release = std::max(release, other.conflict * ramp((1.35 - distance) / 1.0));
    }
    if (!r.previous_detour.empty()) {
      const double hold = ramp((1.85 - row.arc) / 1.4);
      release = std::max(release, hold * std::clamp(r.avoidance_release, 0.0, 1.0));
    }
    if (out.detour && out.conflict) {
      // Entering and leaving a turn can require a lateral displacement
      // outside the peak-risk section. Do not pull across the passing lane
      // merely because the predicted encounter moved to the next section.
      const double lateral = std::abs((seed[i] - row.center).dot(row.normal));
      // Away from the conflict ignore small residual displacements of
      // the seed while rejoining. A full-width pass always gets the full
      // release, including when the encounter time shifts by a section.
      const double fraction = (lateral - 0.10) / cfg.required_clearance;
      const double threshold = 0.5 * (1.0 - release);
      release = std::max(release, ramp((fraction - threshold) / (1. - threshold)));
    }
    out.stations.push_back({row.center, out.detour ? seed[i] : row.center, release});
  }
  return out;
}

std::vector<srm27_minco_core::MincoOptimizer::ReferenceKnot> AvoidanceReference::profile(
  const srm27_minco_core::TrajectoryInitialGuess & guess, double min_ratio) const
{
  std::vector<srm27_minco_core::MincoOptimizer::ReferenceKnot> refs;
  if (stations.size() < 2 || guess.waypoints.size() < 3) {
    return refs;
  }
  std::size_t begin = 1;
  for (std::size_t k = 1; k + 1 < guess.waypoints.size(); ++k) {
    const auto & point = guess.waypoints[k];
    double nearest = kInf;
    std::size_t match = begin;
    double alpha = 0.0;
    for (std::size_t i = begin; i < stations.size(); ++i) {
      const Point delta = stations[i].seed - stations[i - 1].seed;
      const Point diff = point - stations[i - 1].seed;
      const double u = std::clamp(diff.dot(delta) / std::max(delta.squaredNorm(), 1e-8), 0.0, 1.0);
      const double d = (diff - u * delta).squaredNorm();
      if (d < nearest) {
        nearest = d;
        match = i;
        alpha = u;
      }
    }
    begin = match;
    const auto & a = stations[match - 1];
    const auto & b = stations[match];
    const double release = (1.0 - alpha) * a.release + alpha * b.release;
    const Point p = (1.0 - alpha) * a.reference + alpha * b.reference;
    Point offset = Point::Zero();
    const Point direction = b.reference - a.reference;
    if (detour && (direction.squaredNorm() > 1e-8 || terminal_normal.squaredNorm() > 0.)) {
      // Protect lateral clearance only. Timing and progress stay free to
      // optimize, including when the best way to pass is behind a crossing.
      const Point normal = terminal_normal.squaredNorm() > 0.
                             ? terminal_normal
                             : Point(-direction.y(), direction.x()).normalized();
      const Point seed = (1.0 - alpha) * a.seed + alpha * b.seed;
      offset = normal * (seed - p).dot(normal);
    }
    refs.push_back({p, 1.0 - release * (1.0 - min_ratio), offset});
  }
  return refs;
}
}  // namespace srm27_minco_pipeline
