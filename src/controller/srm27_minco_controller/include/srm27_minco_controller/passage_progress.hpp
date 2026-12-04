// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

namespace srm27_minco_controller
{

enum class PassagePhase { align, traverse, reverse, clear, blocked };

class PassageProgress
{
public:
  void begin(double position, double now)
  {
    phase_ = PassagePhase::align;
    remember(position, now);
  }

  PassagePhase step(
    double position, double commit_at, double entry, double exit, bool aligned, bool forward_clear,
    double now, bool isolated_live_obstacle = false)
  {
    switch (phase_) {
      case PassagePhase::align:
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
        if (position >= exit) {
          phase_ = PassagePhase::clear;
        } else if (position > best_ + 0.025) {
          remember(position, now);
        } else if (
          now - progress_time_ >= (forward_clear ? 2.8 : (isolated_live_obstacle ? 4.2 : 1.2))) {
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
  double progress_time_{0.0};
};

}  // namespace srm27_minco_controller
