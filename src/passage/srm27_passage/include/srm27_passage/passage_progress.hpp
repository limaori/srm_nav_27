// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace srm27_passage
{

enum class PassagePhase { align, traverse, reverse, clear, blocked };

class PassageProgress
{
public:
  void begin(double position, double now)
  {
    phase_ = PassagePhase::align;
    best_alignment_ = std::numeric_limits<double>::infinity();
    blocked_since_ = -1.0;
    decision_reverse_ = false;
    remember(position, now);
  }

  // 允许决策层或反方向新目标在洞内触发受控轴向退回（保持保向与压云台直到退至入口外）。
  void requestReverse(double position, double now)
  {
    if (phase_ == PassagePhase::align || phase_ == PassagePhase::traverse) {
      phase_ = PassagePhase::reverse;
      decision_reverse_ = true;
      remember(position, now);
    }
  }

  bool isDecisionReverse() const {return decision_reverse_;}

  // 定位失信停车不表示通道受阻。恢复后按新观测重新计算等待时间，
  // 保留当前阶段、行进方向和已接受的决策退回请求。
  void holdForLocalization(double now)
  {
    progress_time_ = now;
    blocked_since_ = -1.0;
  }

  PassagePhase step(
    double position, double commit_at, double entry, double exit, bool aligned, bool forward_clear,
    double now, bool isolated_live_obstacle = false,
    double alignment_error = std::numeric_limits<double>::infinity(),
    bool registration_pending = false)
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
        } else if (now - progress_time_ >= (registration_pending ? 10.0 : 4.0)) {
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
          // 决策主动撤回退到入口外后直接交还常规导航，不拉黑通道；遇障退回则标记阻塞促绕行。
          phase_ = decision_reverse_ ? PassagePhase::clear : PassagePhase::blocked;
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

  PassagePhase phase() const {return phase_;}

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
  bool decision_reverse_{false};
};

}  // namespace srm27_passage
