// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>

#include "PassageAlignment.hh"

namespace srm27::gazebo::systems
{
// 反向双转和过洞对齐共用对地角速度状态，防止切换瞬间把底盘自转叠加给雷达。
class GimbalWorldRate
{
public:
  double spin(double desired, double chassis_rate, double dt)
  {
    const double change = 32.0 * std::clamp(dt, 0.0, 0.05);
    rate_ += std::clamp(desired - rate_, -change, change);
    const double joint = std::clamp(rate_ - chassis_rate, -12.0, 12.0);
    rate_ = joint + chassis_rate;
    return joint;
  }

  double align(double joint_error, double chassis_error, double chassis_rate, double dt)
  {
    // 瞄准底盘完成对齐时的云台方位，底盘刹停期间两轴可同时转向。
    // 底盘进入到位容差后取消前馈，让关节收敛到折叠角本身。
    const double lead = std::clamp((std::abs(chassis_error) - kPassageYawTolerance) / 0.10, 0.0, 1.0);
    const double error = std::remainder(joint_error + lead * chassis_error, 2.0 * M_PI);
    constexpr double limit = 150.0 * M_PI / 180.0;
    const double braking = std::min(limit, std::sqrt(2.0 * 24.0 * std::abs(error)));
    return spin(std::clamp(24.0 * error, -braking, braking), chassis_rate, dt);
  }

private:
  double rate_{0.0};
};
}  // namespace srm27::gazebo::systems
