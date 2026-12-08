// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace srm27_minco_controller
{

// 比较两次定位更新的有符号轴向位移与独立轮速。重复的 TF 帧不能提前解除等待。
class PassageMotionCheck
{
public:
  bool observe(double along, double stamp, double wheel_speed, double accel)
  {
    const double dt = stamp - stamp_;
    if (dt == 0.0) {
      return stamp >= resume_at_;
    }
    if (stamp_ >= 0.0 && dt > 0.0 && dt <= 0.15) {
      const double expected = 0.5 * (wheel_speed + wheel_speed_) * dt;
      const double margin = 0.06 + 0.25 * std::abs(expected) + 0.5 * accel * dt * dt;
      if (std::abs(along - along_ - expected) > margin) {
        resume_at_ = stamp + 0.10;
      }
    } else {
      resume_at_ = stamp;
    }
    stamp_ = stamp;
    along_ = along;
    wheel_speed_ = wheel_speed;
    return stamp >= resume_at_;
  }

private:
  double stamp_{-1.0};
  double along_{0.0};
  double wheel_speed_{0.0};
  double resume_at_{-1.0};
};

enum class PassagePhase { align, traverse, reverse, clear, blocked };

class PassageProgress
{
public:
  void begin(double position, double now)
  {
    phase_ = PassagePhase::align;
    best_alignment_ = std::numeric_limits<double>::infinity();
    blocked_since_ = -1.0;
    remember(position, now);
  }

  PassagePhase step(
    double position, double commit_at, double entry, double exit, bool aligned, bool forward_clear,
    double now, bool isolated_live_obstacle = false,
    double alignment_error = std::numeric_limits<double>::infinity())
  {
    switch (phase_) {
      case PassagePhase::align:
        if (alignment_error + 0.015 < best_alignment_) {
          best_alignment_ = alignment_error;
          progress_time_ = now;
        }
        if (aligned && forward_clear && position >= commit_at) {
          phase_ = PassagePhase::traverse;
          remember(position, now);
        } else if (position > best_ + 0.025) {
          remember(position, now);
        } else if (now - progress_time_ >= 4.0) {
          phase_ = position >= entry ? PassagePhase::reverse : PassagePhase::blocked;
          remember(position, now);
        }
        break;
      case PassagePhase::traverse:
        if (forward_clear) {
          blocked_since_ = -1.0;
        } else if (blocked_since_ < 0.0) {
          blocked_since_ = now;
        }
        if (position >= exit) {
          phase_ = PassagePhase::clear;
        } else if (position > best_ + 0.025) {
          remember(position, now);
        } else if (
          (forward_clear && now - progress_time_ >= 2.8) ||
          (!forward_clear && now - std::max(progress_time_, blocked_since_) >=
                               (isolated_live_obstacle ? 4.2 : 1.2))) {
          // 单个实时占用团可能是地形和体素两级残影。等待期间仍由扫掠体制动。
          phase_ = PassagePhase::reverse;
          remember(position, now);
        }
        break;
      case PassagePhase::reverse:
        if (position < entry - 0.12) {
          phase_ = PassagePhase::blocked;
        } else if (position < best_ - 0.025) {
          remember(position, now);
        } else if (now - progress_time_ >= 5.0) {
          // 倒退持续无进展时交出通道锁存，由上层绕行或脱困处理，避免无限锁死。
          phase_ = PassagePhase::blocked;
        }
        // 后方没有净空时保持制动，直到净空恢复。旋转许可继续由占用范围约束。
        break;
      case PassagePhase::clear:
      case PassagePhase::blocked:
        break;
    }
    return phase_;
  }

  PassagePhase phase() const { return phase_; }

private:
  void remember(double position, double now)
  {
    best_ = position;
    progress_time_ = now;
  }

  PassagePhase phase_{PassagePhase::align};
  double best_{0.0};
  double best_alignment_{std::numeric_limits<double>::infinity()};
  double progress_time_{0.0};
  double blocked_since_{-1.0};
};

}  // namespace srm27_minco_controller
