// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <random>
#include <string>
#include <ignition/math/Vector2.hh>
#include <ignition/math/Quaternion.hh>

namespace srm27::gazebo::systems
{
// Each car uses its own pose, RNG and simulation time only. The rectangle is
// convex so every sampled segment stays on the same piece of carpet.
class ObstacleMotion
{
  using Vec = ignition::math::Vector2d;

public:
  static bool supported(const std::string & mode)
  {
    return mode == "classic" || mode == "patrol" || mode == "wander" || mode == "stop_go";
  }

  ObstacleMotion(const std::string & mode, unsigned seed, const Vec & lo, const Vec & hi,
    double speed)
  : mode_(mode), rng_(seed), lo_(lo), hi_(hi), speed_(speed) {}

  // Reapplying the full cruise command after a collision can drive a car up
  // another chassis. Limit the velocity correction relative to actual motion.
  // Preserve downward motion normal to the carpet so gravity can accumulate.
  ignition::math::Vector3d driveVelocity(
    const Vec & requested, const ignition::math::Vector3d & measured,
    double slope_y, double dt) const
  {
    if (mode_ == "classic") {
      return {requested.X(), requested.Y(), requested.Y() * slope_y};
    }
    const Vec current(measured.X(), measured.Y());
    Vec change = requested - current;
    // Allow 12 m/s² of commanded acceleration plus wheel friction and slope.
    const double limit = 15. * dt;
    if (change.Length() > limit) {change *= limit / change.Length();}
    const auto xy = current + change;
    const double falling = std::min(0., measured.Z() - measured.Y() * slope_y);
    return {xy.X(), xy.Y(), xy.Y() * slope_y + falling};
  }

  // A zero angular velocity leaves the residual roll of each wheel impact
  // locked in. Align the body Z axis with the local carpet normal instead.
  // Both the error and Gazebo's angular command are in the link frame.
  ignition::math::Vector3d levelingRate(
    const ignition::math::Quaterniond & attitude, double slope_y) const
  {
    using Vec3 = ignition::math::Vector3d;
    if (mode_ == "classic") {return Vec3::Zero;}
    const auto up = attitude.RotateVectorReverse(Vec3(0., -slope_y, 1.).Normalized());
    const auto error = Vec3::UnitZ.Cross(up);
    // Bound recovery from large disturbances. No rotation about the body Z axis.
    return error * (12. / std::max(1., 8. * error.Length()));
  }

  Vec step(const Vec & pos, double dt)
  {
    if (dt <= 0.) {return velocity_;}
    if (!started_) {
      if (mode_ == "stop_go") {legs_left_ = legCount();}
      if (mode_ == "patrol") {
        const auto mid = (lo_ + hi_) * .5;
        corner_ = pos.Y() < mid.Y() ? (pos.X() < mid.X() ? 0 : 1) : (pos.X() < mid.X() ? 3 : 2);
        stride_ = std::bernoulli_distribution(.5)(rng_) ? 1 : 3;
      }
      chooseTarget(pos);
      started_ = true;
    } else if (pause_ > 0.) {
      pause_ -= dt;
      if (pause_ <= 0.) {chooseTarget(pos);}
    } else if (pos.Distance(target_) < (mode_ == "classic" ? .045 : .01)) {
      if (mode_ == "stop_go" && --legs_left_ == 0) {
        pause_ = uniform(.6, 1.8);
        legs_left_ = legCount();
      } else {
        chooseTarget(pos);
      }
    } else if (mode_ != "classic") {
      // Abandon an unreachable waypoint instead of pinning another car to a
      // wall. Only progress toward our own waypoint counts, not wheel motion,
      // contact flags or jitter. A planned stop never enters this branch.
      const auto remaining = pos.Distance(target_);
      stalled_ += dt;
      if (remaining <= progress_distance_ - .10) {
        progress_distance_ = remaining;
        stalled_ = 0.;
      } else if (stalled_ >= 1.) {
        chooseTarget(pos);
      }
    }

    constexpr double accel = 12.0;
    const auto delta = target_ - pos;
    const auto distance = delta.Length();
    // Account for the last integration step when braking into a turn.
    const double brake = std::sqrt(2 * accel * distance + std::pow(.5 * accel * dt, 2)) -
      .5 * accel * dt;
    const double limit = mode_ == "classic" ? std::sqrt(2 * accel * distance) : brake;
    const auto desired = pause_ > 0. ? Vec(0, 0) :
      delta * (std::min(speed_, limit) / std::max(distance, 1e-6));
    auto change = desired - velocity_;
    if (change.Length() > accel * dt) {change *= accel * dt / change.Length();}
    velocity_ += change;
    return velocity_;
  }

private:
  double uniform(double low, double high)
  {
    return std::uniform_real_distribution<double>(low, high)(rng_);
  }

  int legCount() {return std::uniform_int_distribution<int>(2, 4)(rng_);}

  double cornerInset(double span)
  {
    // A 3 m/s car can coast over 4 cm sideways as the next leg starts.
    // Leave at least 5 cm on narrow lanes, up to 10% for very small spans.
    return uniform(std::clamp(.05 / span, .05, .10), .19);
  }

  void chooseTarget(const Vec & pos)
  {
    if (mode_ == "classic") {
      // Preserve the original sampling and RNG call order for old scenarios.
      const double min_leg = (hi_ - lo_).Length() * .43;
      for (int attempt = 0; attempt < 32; ++attempt) {
        target_.Set(uniform(lo_.X(), hi_.X()), uniform(lo_.Y(), hi_.Y()));
        if (pos.Distance(target_) >= min_leg) {break;}
      }
    } else if (mode_ == "patrol") {
      // Keep the circulation direction but jitter each corner on every lap.
      corner_ = (corner_ + stride_) % 4;
      const auto span = hi_ - lo_;
      const double x = cornerInset(span.X()), y = cornerInset(span.Y());
      target_.Set(lo_.X() + span.X() * (corner_ == 1 || corner_ == 2 ? 1 - x : x),
        lo_.Y() + span.Y() * (corner_ >= 2 ? 1 - y : y));
    } else {
      // Prefer a new heading within 120 degrees and enough room to cruise.
      // At a dead end, favour a short lateral turn over retracing the last leg.
      const double margin = std::min(.05, (hi_ - lo_).Min() * .1);
      double best = -10.;
      for (int attempt = 0; attempt < 64; ++attempt) {
        const double x = uniform(lo_.X() + margin, hi_.X() - margin);
        const Vec candidate(x, uniform(lo_.Y() + margin, hi_.Y() - margin));
        const auto leg = candidate - pos;
        const double length = leg.Length();
        const double alignment = heading_.Dot(leg) / std::max(length, 1e-6);
        const double score = std::min(0., alignment + .5) + std::min(0., length - .8);
        if (score > best) {
          best = score;
          target_ = candidate;
          if (score == 0.) {break;}
        }
      }
      heading_ = (target_ - pos).Normalized();
    }
    progress_distance_ = pos.Distance(target_);
    stalled_ = 0.;
  }

  std::string mode_;
  std::mt19937 rng_;
  Vec lo_, hi_, target_, heading_{0, 0}, velocity_{0, 0};
  double speed_, pause_{0.}, progress_distance_{0.}, stalled_{0.};
  int corner_{0}, stride_{1}, legs_left_{0};
  bool started_{false};
};
}
