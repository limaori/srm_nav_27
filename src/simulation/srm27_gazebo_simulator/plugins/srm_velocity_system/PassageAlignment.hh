// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cmath>
#include <srm27_minco_interfaces/msg/passage_heading.hpp>

namespace srm27::gazebo::systems
{
constexpr double kPassageYawTolerance =
  srm27_minco_interfaces::msg::PassageHeading::YAW_TOLERANCE_RAD;

// 首次到位需完成减旋。保持阶段同时验证当前和 100 ms 后的角差，避免坡上抖动反复刹停。
inline bool passageHeadingAligned(double error, double yaw_rate, bool previously_aligned)
{
  return std::abs(error) <= kPassageYawTolerance &&
         (std::abs(yaw_rate) < 0.16 ||
         (previously_aligned && std::abs(error - yaw_rate * 0.1) <= kPassageYawTolerance));
}
}  // namespace srm27::gazebo::systems
