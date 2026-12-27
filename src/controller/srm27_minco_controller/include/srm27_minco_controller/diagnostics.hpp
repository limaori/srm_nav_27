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

#ifndef SRM27_MINCO_CONTROLLER__DIAGNOSTICS_HPP_
#define SRM27_MINCO_CONTROLLER__DIAGNOSTICS_HPP_

#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <string>

namespace srm27_minco_controller
{

/// \brief 控制器诊断字段（方案 §11.3 要求输出的指标）。
///
/// 所有数值都来自实际执行分支，不根据“有没有抛异常”判断成功；请求命令与最终
/// 经过限幅的命令分别记录。
struct ControllerDiagnostics
{
  // 规划阶段
  std::string planning_result{"idle"};
  std::string external_validation_result{"none"};
  std::string trajectory_invalidation_reason{"none"};
  std::string terminal_reason{"none"};
  double terminal_speed{0.0};
  double esdf_time_ms{0.0};
  double costmap_snapshot_ms{0.0};
  double esdf_build_ms{0.0};
  bool esdf_reused{false};
  double frontend_time_ms{0.0};
  double pre_time_ms{0.0};
  double finely_time_ms{0.0};
  double validation_time_ms{0.0};
  double planning_time_ms{0.0};

  // 版本与时效
  std::uint64_t trajectory_id{0};
  std::uint64_t goal_epoch{0};
  std::uint64_t execution_epoch{0};
  std::string localization_gate{};
  std::uint64_t map_version{0};
  std::uint64_t path_version{0};
  std::uint64_t limits_version{0};
  double state_age{0.0};
  double map_age{0.0};
  double trajectory_age{0.0};

  // 重规划
  std::string replan_type{"none"};
  std::uint64_t switched_trajectory_count{0};
  std::uint64_t rejected_stale_result_count{0};
  std::uint64_t missed_deadline_count{0};

  // 转角降速（对齐 navi_minco_bit 的 turn_angle_* 后新增）：角度与逐段上限，
  // 现场用它回答“转角降速到底有没有生效、为什么没生效”。
  double corner_angle_max_deg{0.0};
  double corner_speed_limit_min{0.0};
  int corner_limited_pieces{0};

  // 轨迹质量
  double minimum_clearance{0.0};
  double maximum_speed{0.0};
  double maximum_acceleration{0.0};

  // 跟踪误差
  double cross_track_error{0.0};
  double along_track_error{0.0};
  double projection_progress{0.0};

  // MPC
  double mpc_solve_time_pass1_ms{0.0};
  double mpc_solve_time_pass2_ms{0.0};
  double total_control_time_ms{0.0};
  int qp_status{0};
  int qp_iterations{0};
  double max_constraint_violation{0.0};

  // 命令归属与停止
  std::string yaw_mode{"xy_only"};
  std::string command_owner{"navigation"};
  /// \brief 速度命令所在的坐标系（`command_frame` 参数，方案 §4.1.3）。
  std::string command_frame{"base_link"};
  double command_age{0.0};
  double applied_speed_scale{1.0};
  std::string stop_reason{"none"};
  double stop_request_time{0.0};
  double output_zero_time{0.0};
  double actual_stop_time{0.0};

  // 航向控制（2026 wz 控制迁移，方案 §4.1.2）
  /// \brief 本周期 yaw 参考（rad，odom 系），来自路径切线（`se2` 模式）。
  double yaw_reference{0.0};
  /// \brief MPC 求解器未经限幅给出的角速度请求（rad/s）。
  double mpc_requested_wz{0.0};
  /// \brief 实际写入命令的角速度（rad/s）；停止时恒为 0。
  double applied_wz{0.0};
  /// \brief `wz` 被限幅的原因：none / angular_speed_limit / yaw_policy_zero_angular_limit。
  std::string wz_clamp_reason{"none"};
  /// \brief 被拒绝的独立自转请求次数（非 SPIN 模式下传入 `setSpinRequest` 的次数）。
  ///
  /// 非零即说明"有独立自转想混进 yaw 参考"，迁移链上必须为 0（方案 §4.1.2）。
  std::uint64_t rejected_spin_request_count{0};

  /// \brief 当前自转请求（rad/s）；仅 SPIN 模式进线（阶段二小陀螺），其余模式恒为 0。
  double spin_request{0.0};
  /// \brief 自转请求是否新鲜（超时未更新按撤回处理；SPIN 模式下 false 即停转）。
  bool spin_request_fresh{false};

  // 终点收敛（2026-10-09 实车终点振荡诊断）
  /// \brief 当前位姿到路径末点的距离（m）。
  double terminal_distance{0.0};
  /// \brief 是否处于终点急停（已进入成功区域，正在输出零速等待目标检查器判定停稳）。
  bool terminal_active{false};
  /// \brief 本次生效的终点急停进入阈值（m）。
  double terminal_tolerance{0.0};

  /// \brief 请求命令（车体系，m/s 与 rad/s）。
  double requested_vx{0.0};
  double requested_vy{0.0};
  double requested_wz{0.0};

  // 脱困（迁移自 navi_minco_bit 的 RecoverServer 诊断面）
  /// \brief 是否正处于脱困状态。
  bool recovery_active{false};
  /// \brief 连续规划失败计数（只在"自身被卡死"时累加）。
  int recovery_failures{0};
  /// \brief 累计进入脱困的次数。
  std::uint64_t recovery_enter_count{0};
  /// \brief 本次脱困已输出的控制周期数。
  std::uint64_t recovery_command_count{0};
  /// \brief 进入脱困的原因：`gradient` / `circular_search` / `no_escape_direction`；
  /// 因"原地来回荡"被抑制时为 `repeat_suppressed`（此时并未真正进入脱困）。
  std::string recovery_trigger{"none"};
  /// \brief 退出脱困的原因：`escaped` / `timeout` / `stale_gap` / `new_goal` / `none`。
  std::string recovery_exit{"none"};
  /// \brief 因"两帧控制间隔异常大（中间目标被取消过）"而作废脱困会话的累计次数。
  std::uint64_t recovery_stale_abort_count{0};
  /// \brief 因"同处反向重复进入（原地来回荡）"而被抑制掉的脱困次数。
  ///
  /// 该值增长而 `recovery_enter_count` 不增长，说明车被夹在窄带里、脱困对它没用 ——
  /// 那时该查的是路径 / 通道宽度（`robot_radius`、膨胀层），而不是继续调脱困参数。
  std::uint64_t recovery_repeat_suppressed_count{0};
  /// \brief 进入脱困时自身净空（m）。
  double recovery_entry_clearance{-1.0};
  /// \brief 进入脱困时的自身净空（m）；与 entry 同源，便于现场直接看阈值关系。
  double recovery_clearance{0.0};
  /// \brief 逃逸方向（规划坐标系）。
  double recovery_direction_x{0.0};
  double recovery_direction_y{0.0};
  /// \brief 逃逸速度（规划坐标系，m/s）。
  double recovery_escape_vx{0.0};
  double recovery_escape_vy{0.0};
};

/// \brief 把诊断字段填成 `DiagnosticArray`。
diagnostic_msgs::msg::DiagnosticArray toDiagnosticArray(
  const ControllerDiagnostics & _diagnostics, const std::string & _frame_id, int _level_ok);

}  // namespace srm27_minco_controller

#endif  // SRM27_MINCO_CONTROLLER__DIAGNOSTICS_HPP_
