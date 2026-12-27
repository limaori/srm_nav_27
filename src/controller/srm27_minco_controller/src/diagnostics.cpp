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

#include "srm27_minco_controller/diagnostics.hpp"

#include <sstream>
#include <vector>

namespace srm27_minco_controller
{

namespace
{

/// \brief 追加一个字符串型键值对。
void addString(
  std::vector<diagnostic_msgs::msg::KeyValue> & _values, const std::string & _key,
  const std::string & _value)
{
  diagnostic_msgs::msg::KeyValue entry;
  entry.key = _key;
  entry.value = _value;
  _values.push_back(entry);
}

/// \brief 追加一个数值型键值对（固定 6 位有效数字，避免日志噪声）。
void addNumber(
  std::vector<diagnostic_msgs::msg::KeyValue> & _values, const std::string & _key,
  const double _value)
{
  std::ostringstream stream;
  stream.precision(6);
  stream << _value;
  addString(_values, _key, stream.str());
}

/// \brief 追加一个无符号整数型键值对。
void addCount(
  std::vector<diagnostic_msgs::msg::KeyValue> & _values, const std::string & _key,
  const std::uint64_t _value)
{
  addString(_values, _key, std::to_string(_value));
}

/// \brief 追加一个整型键值对。
void addInteger(
  std::vector<diagnostic_msgs::msg::KeyValue> & _values, const std::string & _key, const int _value)
{
  addString(_values, _key, std::to_string(_value));
}

}  // namespace

diagnostic_msgs::msg::DiagnosticArray toDiagnosticArray(
  const ControllerDiagnostics & _diagnostics, const std::string & _frame_id, int _level_ok)
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.frame_id = _frame_id;

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "srm27_minco_controller: MincoMpcController";
  status.hardware_id = "srm27_navigation";
  status.level = static_cast<std::uint8_t>(_level_ok);
  status.message = _diagnostics.planning_result;

  std::vector<diagnostic_msgs::msg::KeyValue> & values = status.values;
  addString(values, "planning_result", _diagnostics.planning_result);
  addString(values, "external_validation_result", _diagnostics.external_validation_result);
  addString(values, "trajectory_invalidation_reason", _diagnostics.trajectory_invalidation_reason);
  addString(values, "terminal_reason", _diagnostics.terminal_reason);
  addNumber(values, "terminal_speed", _diagnostics.terminal_speed);
  addNumber(values, "esdf_time_ms", _diagnostics.esdf_time_ms);
  addNumber(values, "costmap_snapshot_ms", _diagnostics.costmap_snapshot_ms);
  addNumber(values, "esdf_build_ms", _diagnostics.esdf_build_ms);
  addString(values, "esdf_reused", _diagnostics.esdf_reused ? "true" : "false");
  addNumber(values, "frontend_time_ms", _diagnostics.frontend_time_ms);
  addNumber(values, "pre_time_ms", _diagnostics.pre_time_ms);
  addNumber(values, "finely_time_ms", _diagnostics.finely_time_ms);
  addNumber(values, "validation_time_ms", _diagnostics.validation_time_ms);
  addNumber(values, "planning_time_ms", _diagnostics.planning_time_ms);

  addCount(values, "trajectory_id", _diagnostics.trajectory_id);
  addCount(values, "goal_epoch", _diagnostics.goal_epoch);
  if (_diagnostics.execution_epoch != 0) {
    addCount(values, "execution_epoch", _diagnostics.execution_epoch);
    addString(values, "localization_gate", _diagnostics.localization_gate);
  }
  addCount(values, "map_version", _diagnostics.map_version);
  addCount(values, "path_version", _diagnostics.path_version);
  addCount(values, "limits_version", _diagnostics.limits_version);
  addNumber(values, "state_age", _diagnostics.state_age);
  addNumber(values, "map_age", _diagnostics.map_age);
  addNumber(values, "trajectory_age", _diagnostics.trajectory_age);

  addString(values, "replan_type", _diagnostics.replan_type);
  addCount(values, "switched_trajectory_count", _diagnostics.switched_trajectory_count);
  addCount(values, "rejected_stale_result_count", _diagnostics.rejected_stale_result_count);
  addCount(values, "missed_deadline_count", _diagnostics.missed_deadline_count);

  addNumber(values, "corner_angle_max_deg", _diagnostics.corner_angle_max_deg);
  addNumber(values, "corner_speed_limit_min", _diagnostics.corner_speed_limit_min);
  addInteger(values, "corner_limited_pieces", _diagnostics.corner_limited_pieces);

  addNumber(values, "minimum_clearance", _diagnostics.minimum_clearance);
  addNumber(values, "maximum_speed", _diagnostics.maximum_speed);
  addNumber(values, "maximum_acceleration", _diagnostics.maximum_acceleration);
  addNumber(values, "cross_track_error", _diagnostics.cross_track_error);
  addNumber(values, "along_track_error", _diagnostics.along_track_error);
  addNumber(values, "projection_progress", _diagnostics.projection_progress);

  addNumber(values, "mpc_solve_time_pass1_ms", _diagnostics.mpc_solve_time_pass1_ms);
  addNumber(values, "mpc_solve_time_pass2_ms", _diagnostics.mpc_solve_time_pass2_ms);
  addNumber(values, "total_control_time_ms", _diagnostics.total_control_time_ms);
  addInteger(values, "qp_status", _diagnostics.qp_status);
  addInteger(values, "qp_iterations", _diagnostics.qp_iterations);
  addNumber(values, "max_constraint_violation", _diagnostics.max_constraint_violation);

  addString(values, "yaw_mode", _diagnostics.yaw_mode);
  addString(values, "command_owner", _diagnostics.command_owner);
  addString(values, "command_frame", _diagnostics.command_frame);
  addNumber(values, "command_age", _diagnostics.command_age);
  addNumber(values, "applied_speed_scale", _diagnostics.applied_speed_scale);
  addString(values, "stop_reason", _diagnostics.stop_reason);
  addNumber(values, "stop_request_time", _diagnostics.stop_request_time);
  addNumber(values, "output_zero_time", _diagnostics.output_zero_time);
  addNumber(values, "actual_stop_time", _diagnostics.actual_stop_time);

  // 角速度的"请求 / 应用 / 限幅原因"三件套：迁移后导航拥有 wz，
  // 现场必须能区分"导航没请求 wz""请求了但被限幅""真的下发了"（方案 §4.1.2）。
  addNumber(values, "yaw_reference", _diagnostics.yaw_reference);
  addNumber(values, "mpc_requested_wz", _diagnostics.mpc_requested_wz);
  addNumber(values, "applied_wz", _diagnostics.applied_wz);
  addString(values, "wz_clamp_reason", _diagnostics.wz_clamp_reason);
  addCount(values, "rejected_spin_request_count", _diagnostics.rejected_spin_request_count);
  // 自转请求进线（阶段二小陀螺）：现场用这两个键确认"请求有没有到 MINCO、新不新鲜"。
  addNumber(values, "spin_request", _diagnostics.spin_request);
  addString(values, "spin_request_fresh", _diagnostics.spin_request_fresh ? "true" : "false");

  addNumber(values, "requested_vx", _diagnostics.requested_vx);
  addNumber(values, "requested_vy", _diagnostics.requested_vy);
  addNumber(values, "requested_wz", _diagnostics.requested_wz);

  addNumber(values, "terminal_distance", _diagnostics.terminal_distance);
  addString(values, "terminal_active", _diagnostics.terminal_active ? "true" : "false");
  addNumber(values, "terminal_tolerance", _diagnostics.terminal_tolerance);

  // 脱困：现场最需要的是"到底进没进脱困、为什么进、为什么出、往哪个方向推"。
  addString(values, "recovery_active", _diagnostics.recovery_active ? "true" : "false");
  addString(values, "recovery_trigger", _diagnostics.recovery_trigger);
  addString(values, "recovery_exit", _diagnostics.recovery_exit);
  addInteger(values, "recovery_failures", _diagnostics.recovery_failures);
  addCount(values, "recovery_enter_count", _diagnostics.recovery_enter_count);
  addCount(values, "recovery_command_count", _diagnostics.recovery_command_count);
  addCount(values, "recovery_stale_abort_count", _diagnostics.recovery_stale_abort_count);
  addCount(
    values, "recovery_repeat_suppressed_count", _diagnostics.recovery_repeat_suppressed_count);
  addNumber(values, "recovery_entry_clearance", _diagnostics.recovery_entry_clearance);
  addNumber(values, "recovery_clearance", _diagnostics.recovery_clearance);
  addNumber(values, "recovery_direction_x", _diagnostics.recovery_direction_x);
  addNumber(values, "recovery_direction_y", _diagnostics.recovery_direction_y);
  addNumber(values, "recovery_escape_vx", _diagnostics.recovery_escape_vx);
  addNumber(values, "recovery_escape_vy", _diagnostics.recovery_escape_vy);

  array.status.push_back(status);
  return array;
}

}  // namespace srm27_minco_controller
