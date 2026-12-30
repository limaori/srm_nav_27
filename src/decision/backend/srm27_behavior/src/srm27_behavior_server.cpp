// Copyright 2025 Lihan Chen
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

#include "srm27_behavior/srm27_behavior_server.hpp"
#include "srm27_behavior_core/sentry_posture_state.hpp"
#include "srm27_behavior_core/waypoint_utils.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <fstream>
#include <limits>
#include <tuple>
#include <type_traits>

#include "behaviortree_cpp/xml_parsing.h"

#include "action_msgs/msg/goal_status.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rm_decision_interfaces/msg/ally_robot_hp.hpp"
#include "rm_decision_interfaces/msg/buff.hpp"
#include "rm_decision_interfaces/msg/event_data.hpp"
#include "rm_decision_interfaces/msg/game_status.hpp"
#include "rm_decision_interfaces/msg/ground_robot_position.hpp"
#include "rm_decision_interfaces/msg/projectile_allowance.hpp"
#include "rm_decision_interfaces/msg/rfid_status.hpp"
#include "rm_decision_interfaces/msg/robot_status.hpp"
#include "rm_decision_interfaces/msg/switch_position.hpp"
#include "srm27_minco_interfaces/msg/passage_state.hpp"
namespace srm27_behavior
{

void SentryBehaviorServer::initBlackboardDefaults()
{
  auto bb = globalBlackboard();
  bb->set("motion_allowed", false);
  bb->set("guard_ready", false);
  bb->set("decision_mode", std::string("wait"));
  bb->set("decision_reason", std::string("initializing"));
  bb->set("nav_fault", std::string(""));
  bb->set("robot_id", 0);
  bb->set("chassis_enabled", false);
  bb->set("inputs_ready", false);
  bb->set("referee_ready", false);
  bb->set("ul_spin_mode", std::string("MATCH_STOP"));
  bb->set("ul_spin_wz", 0.0);
  bb->set("needs_supply", false);
  bb->set("supply_exit_allowed", false);
  bb->set("supply_cooling", false);
  bb->set("match_epoch", 0);
  bb->set<BT::TreeNode *>("navigation_owner", nullptr);
  bb->set("sentry_posture_state", std::make_shared<SentryPostureState>());
  bb->set("current_posture", 0);
  bb->set("ul_returning", false);
  bb->set("ul_heading_home", false);
  bb->set("ul_home_goal", false);
  bb->set("ul_outbound", std::string("rmul_center"));
  bb->set("ul_inbound", std::string("rmul_supply"));
  bb->set("ul_bypass_sector", 0);
  bb->set("ul_sortie", 1);
  bb->set("ul_outbound_passage", false);
  bb->set("ul_contest_neutral", true);
  bb->set("ul_contest_hp_min", 250);

  // Flat referee scalar defaults so XML ScriptCondition never fails on unset keys
  bb->set("game_valid", false);
  bb->set("game_type", 0);
  bb->set("game_progress", 0);
  bb->set("remain_time", 0);

  bb->set("status_valid", false);
  bb->set("heat_valid", false);
  bb->set("ammo_valid", false);
  bb->set("hp", 0);
  bb->set("max_hp", 400);
  bb->set("heat", 0);
  bb->set("ammo", 0);
  bb->set("gold", 0);

  bb->set("ally_hp_valid", false);
  bb->set("ally_outpost_hp", 0);
  bb->set("ally_base_hp", 0);
  bb->set("ally_sentry_hp", 0);

  bb->set("arena_valid", false);
  bb->set("score_valid", false);
  bb->set("control_lead", 0);
  for (const auto key : {"own_outpost_control", "enemy_outpost_control", "own_base_control",
      "enemy_base_control", "own_highland_activation", "own_outpost_activation",
      "own_fortress_activation", "own_base_activation"}) { bb->set(key, -1); }
  bb->set("event_valid", false);
  bb->set("center_status", -1);
  bb->set("ul_center_valid", false);
  bb->set("ul_center_control", -1);
  bb->set("ul_center_activation", -1);
  bb->set("fortress_status", -1);
  bb->set("central_highland_status", -1);
  bb->set("big_energy_status", -1);

  bb->set("switch_valid", false);
  bb->set("switch_position", -1);

  bb->set("rfid_supply", false);
  bb->set("rfid_center", false);
  bb->set("rfid_fortress", false);

  bb->set("passage_active", false);
  bb->set("passage_phase", 0);
  bb->set("passage_lane", -1);
  bb->set("passage_under_beam", false);
  bb->set("passage_committed", false);
  bb->set("passage_lower_gimbal", false);
  bb->set("passage_chassis_ready", false);
  bb->set("passage_blocked", false);
  bb->set("passage_blocked_lane", 0);

  bb->set("nav_spin_tracker", spin_tracker_);
  spin_tracker_->syncToBlackboard();
}

void SentryBehaviorServer::initDynamicParameters()
{
  node()->declare_parameter("spin.moving_speed", spin_tracker_->moving_speed);
  node()->declare_parameter("spin.arrived_speed", spin_tracker_->arrived_speed);
  node()->declare_parameter("spin.supply_speed", spin_tracker_->supply_speed);
  node()->declare_parameter("spin.return_home_speed", spin_tracker_->return_home_speed);
  node()->declare_parameter("spin.evasion_speed", spin_tracker_->evasion_speed);
  node()->declare_parameter("spin.evasion_min_speed", spin_tracker_->evasion_min_speed);
  const auto duration_ms = node()->declare_parameter(
    "spin.evasion_duration_ms", int64_t{5000});

  node()->declare_parameter("spin.arrive_tolerance", spin_tracker_->arrive_tolerance);
  node()->declare_parameter("spin.leave_tolerance", spin_tracker_->leave_tolerance);

  {
    std::lock_guard<std::mutex> lock(spin_tracker_->mutex);
    node()->get_parameter("spin.moving_speed", spin_tracker_->moving_speed);
    node()->get_parameter("spin.arrived_speed", spin_tracker_->arrived_speed);
    node()->get_parameter("spin.supply_speed", spin_tracker_->supply_speed);
    node()->get_parameter("spin.return_home_speed", spin_tracker_->return_home_speed);
    node()->get_parameter("spin.evasion_speed", spin_tracker_->evasion_speed);
    node()->get_parameter("spin.evasion_min_speed", spin_tracker_->evasion_min_speed);
    node()->get_parameter("spin.arrive_tolerance", spin_tracker_->arrive_tolerance);
    node()->get_parameter("spin.leave_tolerance", spin_tracker_->leave_tolerance);
    spin_tracker_->evaluateLocked();
    spin_tracker_->syncToBlackboard();
  }

  auto validate = [](double moving, double arrived, double supply, double return_home, double evasion,
                     double enter, double leave, double minimum, int64_t duration) {
    return std::isfinite(moving) && std::isfinite(arrived) && std::isfinite(supply) &&
           std::isfinite(return_home) && std::isfinite(evasion) &&
           std::isfinite(enter) && std::isfinite(leave) &&
           moving > 0.0 && arrived > 0.0 && supply >= 0.0 && return_home > 0.0 && evasion > 0.0 &&
           std::isfinite(minimum) && minimum > 0.0 && minimum <= evasion &&
           duration > 0 && duration <= std::numeric_limits<int>::max() &&
           enter >= 0.05 && leave >= enter;
  };
  if (!validate(spin_tracker_->moving_speed, spin_tracker_->arrived_speed,
                spin_tracker_->supply_speed, spin_tracker_->return_home_speed,
                spin_tracker_->evasion_speed,
                spin_tracker_->arrive_tolerance, spin_tracker_->leave_tolerance,
                spin_tracker_->evasion_min_speed, duration_ms)) {
    throw std::invalid_argument("Invalid spin speeds, duration or arrival tolerances");
  }
  spin_tracker_->evasion_duration_ms = static_cast<int>(duration_ms);
  spin_tracker_->syncToBlackboard();
  rcl_interfaces::msg::ParameterDescriptor fixed;
  fixed.read_only = true;
  spin_tracker_->spin_max_accel = node()->declare_parameter("spin.max_accel", 8.0, fixed);
  spin_tracker_->spin_max_jerk = node()->declare_parameter("spin.max_jerk", 40.0, fixed);
  const int seed = node()->declare_parameter("spin.seed", 2027, fixed);
  if (!std::isfinite(spin_tracker_->spin_max_accel) || spin_tracker_->spin_max_accel <= 0.0 ||
      !std::isfinite(spin_tracker_->spin_max_jerk) || spin_tracker_->spin_max_jerk <= 0.0 || seed < 0) {
    throw std::invalid_argument("Spin acceleration/jerk must be positive; seed must be nonnegative");
  }
  spin_tracker_->spin_seed = static_cast<unsigned>(seed);
  param_cb_handle_ = node()->add_on_set_parameters_callback(
    [this, validate](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      const auto values = node()->get_parameters({"spin.moving_speed", "spin.arrived_speed",
        "spin.supply_speed", "spin.return_home_speed", "spin.evasion_speed",
        "spin.arrive_tolerance", "spin.leave_tolerance", "spin.evasion_min_speed",
        "spin.evasion_duration_ms"});
      double moving = values[0].as_double(), arrived = values[1].as_double();
      double supply = values[2].as_double(), return_home = values[3].as_double();
      double evasion = values[4].as_double();
      double enter = values[5].as_double(), leave = values[6].as_double();
      double minimum = values[7].as_double();
      int64_t duration = values[8].as_int();
      for (const auto & p : params) {
        const auto & n = p.get_name();
        if (n == "spin.moving_speed") { moving = p.as_double(); }
        else if (n == "spin.arrived_speed") { arrived = p.as_double(); }
        else if (n == "spin.supply_speed") { supply = p.as_double(); }
        else if (n == "spin.return_home_speed") { return_home = p.as_double(); }
        else if (n == "spin.evasion_speed") { evasion = p.as_double(); }
        else if (n == "spin.arrive_tolerance") { enter = p.as_double(); }
        else if (n == "spin.leave_tolerance") { leave = p.as_double(); }
        else if (n == "spin.evasion_min_speed") { minimum = p.as_double(); }
        else if (n == "spin.evasion_duration_ms") { duration = p.as_int(); }
      }
      result.successful = validate(
        moving, arrived, supply, return_home, evasion, enter, leave, minimum, duration);
      if (!result.successful) {
        result.reason = "Speeds must be finite and positive (supply may be zero); "
          "evasion_min_speed <= evasion_speed; duration_ms must fit a positive int; "
          "0.05 <= arrive_tolerance <= leave_tolerance";
        return result;
      }
      // Apply only committed parameters in the tick loop; another callback may still reject this batch.
      return result;
    });
}

void SentryBehaviorServer::publishSpinDebugState(bool force)
{
  if (!spin_state_pub_) {
    return;
  }
  std::string mode;
  double wz = 0.0;
  {
    std::lock_guard<std::mutex> lock(spin_tracker_->mutex);
    mode = spin_tracker_->last_spin_mode;
    wz = spin_tracker_->last_cmd_wz;
  }
  const std::string line = spin_tracker_->formatDebugState(mode, wz);
  if (force || line != last_spin_debug_) {
    last_spin_debug_ = line;
    std_msgs::msg::String msg;
    msg.data = line;
    spin_state_pub_->publish(msg);
  }
}

SentryBehaviorServer::SentryBehaviorServer(const rclcpp::NodeOptions & options)
: TreeExecutionServer(options)
{
  node()->declare_parameter("use_cout_logger", false);
  node()->get_parameter("use_cout_logger", use_cout_logger_);
  // 决策许可默认强制。关掉只用于空场/台架测试：不把 mux 的 decision_required 改回 true。
  node()->declare_parameter("enforce_mux_guard", true);
  node()->get_parameter("enforce_mux_guard", enforce_mux_guard_);
  node()->declare_parameter("map_frame", std::string("map"));
  node()->get_parameter("map_frame", map_frame_);
  node()->declare_parameter("robot_base_frame", std::string("base_link"));
  node()->get_parameter("robot_base_frame", robot_base_frame_);

  spin_tracker_ = std::make_shared<NavigationSpinTracker>();
  spin_tracker_->completion_tolerance = node()->declare_parameter("navigation_completion_tolerance", 0.8);
  if (!std::isfinite(spin_tracker_->completion_tolerance) || spin_tracker_->completion_tolerance <= 0) {
    throw std::invalid_argument("navigation_completion_tolerance must be positive and finite");
  }
  spin_tracker_->global_bb = globalBlackboard();
  spin_state_pub_ = node()->create_publisher<std_msgs::msg::String>(
    "behavior/spin_state", rclcpp::QoS(1).transient_local());

  rotation_pub_ = node()->create_publisher<geometry_msgs::msg::Twist>("rotation_cmd", 1);
  hold_spin_pub_ = node()->create_publisher<std_msgs::msg::Float64>("behavior/hold_spin", 1);
  permit_pub_ = node()->create_publisher<std_msgs::msg::Bool>("decision/motion_permit", 1);
  defense_pub_ = node()->create_publisher<std_msgs::msg::Bool>("decision/defense_spin", 1);
  status_pub_ = node()->create_publisher<std_msgs::msg::String>("decision/status", 10);
  tree_pub_ = node()->create_publisher<std_msgs::msg::String>(
    "decision/tree", rclcpp::QoS(1).transient_local());
  guard_client_ = node()->create_client<rcl_interfaces::srv::SetParameters>("srm_cmd_mux/set_parameters");
  initBlackboardDefaults();
  if (!enforce_mux_guard_) {
    // 测试模式：不再向 mux 写 decision_required=true；mux 由启动脚本固定为 false。
    globalBlackboard()->set("guard_ready", true);
    RCLCPP_WARN(
      node()->get_logger(),
      "enforce_mux_guard=false：不强制 srm_cmd_mux 要求决策许可，仅用于空场/台架测试");
  }
  initDynamicParameters();
  input_timeout_sec_ = node()->declare_parameter("input_timeout_sec", 3.0);
  if (!std::isfinite(input_timeout_sec_) || input_timeout_sec_ <= 0.0) {
    throw std::invalid_argument("input_timeout_sec must be positive and finite");
  }
  auto bb = globalBlackboard();
  bb->set("dry_run", node()->declare_parameter("dry_run", true));
  bb->set("waypoints_calibrated", node()->declare_parameter("waypoints_calibrated", false));
  bb->set("waypoints_file", node()->declare_parameter("waypoints_file", std::string("params/waypoints.yaml")));
  bb->set("dev_cruise_waypoint", node()->declare_parameter("dev.cruise_waypoint", std::string{}));
  bb->set("dev_supply_waypoint", node()->declare_parameter("dev.supply_waypoint", std::string{}));

  auto declare_scoped_param = [this, bb](
    const std::string & scoped_name, const std::string & legacy_name, auto default_val) {
    using RawT = std::decay_t<decltype(default_val)>;
    using ValT = std::conditional_t<std::is_same_v<RawT, const char *>, std::string, RawT>;
    const ValT def = default_val;
    const ValT scoped_v = node()->declare_parameter<ValT>(scoped_name, def);
    const ValT legacy_v = node()->declare_parameter<ValT>(legacy_name, scoped_v);
    const ValT chosen = (legacy_v != def && scoped_v == def) ? legacy_v : scoped_v;
    bb->set(legacy_name, chosen);
    bb->set(scoped_name, chosen);
    return chosen;
  };

  declare_scoped_param("uc.resupply_enabled", "uc_resupply_enabled", true);
  declare_scoped_param("uc.enemy_base_enabled", "uc_enemy_base_enabled", false);
  const auto route = node()->declare_parameter("ul.route", std::string("bypass"));
  bb->set("ul_route", route);
  if (route != "passage" && route != "bypass") {
    throw std::invalid_argument("ul.route must be passage or bypass");
  }
  // The mixed strategy needs both routes from the start. Never fall back to
  // an unconstrained direct goal when the first detour is not calibrated.
  const auto file = bb->get<std::string>("waypoints_file");
  has_bypass_approach_ = loadNamedWaypoint(file, "rmul_bypass_approach", bypass_approach_);
  if (route == "passage" || has_bypass_approach_) {
    if (!loadNamedWaypoint(file, "rmul_supply", home_) || home_.header.frame_id != map_frame_) {
      throw std::invalid_argument("Calibrate rmul_supply in the map frame");
    }
    const auto valid_via = [&](const auto & point) {
        return point.header.frame_id == map_frame_ &&
               std::hypot(home_.pose.position.x - point.pose.position.x,
                          home_.pose.position.y - point.pose.position.y) >= 0.5;
      };
    if (has_bypass_approach_ && !valid_via(bypass_approach_)) {
      throw std::invalid_argument("Calibrate rmul_bypass_approach in the map frame");
    }
    if (route == "passage" &&
      (!loadNamedWaypoint(file, "rmul_passage_exit", exit_) || !valid_via(exit_)))
    {
      throw std::invalid_argument("Calibrate rmul_passage_exit in the map frame");
    }
  }
  {
    const bool west = loadNamedWaypoint(file, "rmul_bypass_west", bypass_west_);
    const bool east = loadNamedWaypoint(file, "rmul_bypass_east", bypass_east_);
    geometry_msgs::msg::PoseStamped mid;
    const bool middle = loadNamedWaypoint(file, "rmul_bypass_middle", mid);
    if (middle) { bypass_middle_ = mid; }
    if (route == "passage" || west || east || middle) {
      if (!west || !east || bypass_west_.header.frame_id != map_frame_ ||
        bypass_east_.header.frame_id != map_frame_ ||
        std::hypot(bypass_west_.pose.position.x - bypass_east_.pose.position.x,
                   bypass_west_.pose.position.y - bypass_east_.pose.position.y) < 1.0)
      {
        throw std::invalid_argument("Calibrate both bypass corners at least 1 m apart in the map frame");
      }
      has_bypass_corners_ = true;
      if (middle) {
        const auto & w = bypass_west_.pose.position;
        const auto & e = bypass_east_.pose.position;
        const auto & m = mid.pose.position;
        const double dx = e.x - w.x, dy = e.y - w.y;
        const double length = std::hypot(dx, dy);
        const double along = ((m.x - w.x) * dx + (m.y - w.y) * dy) / length;
        if (mid.header.frame_id != map_frame_ || along <= 0.45 || along >= length - 0.45) {
          throw std::invalid_argument("Calibrate rmul_bypass_middle between both corners");
        }
        bypass_mid_along_ = along;
      }
    }
  }
  declare_scoped_param("ul.contest_neutral", "ul_contest_neutral", true);

  for (const auto & [scoped_name, legacy_name, default_val] : std::vector<std::tuple<std::string, std::string, std::string>>{
      {"ul.fallback_waypoint", "ul_fallback_waypoint", "rmul_center_fallback"},
      {"uc.semantic_map_file", "uc_semantic_map_file", "params/rmuc_semantic_map.yaml"}}) {
    declare_scoped_param(scoped_name, legacy_name, default_val);
  }

  const double hold_radius = declare_scoped_param("ul.hold_radius", "ul_hold_radius", 0.5);
  if (!std::isfinite(hold_radius) || hold_radius < 0.05) {
    throw std::invalid_argument("ul.hold_radius must be finite and >= 0.05m");
  }

  for (const auto & [scoped_name, legacy_name, default_val] : std::vector<std::tuple<std::string, std::string, int>>{
      {"ul.hp_trigger", "ul_hp_trigger", 150},
      {"ul.hp_exit", "ul_hp_exit", 360},
      {"ul.contest_hp_min", "ul_contest_hp_min", 250},
      {"uc.hp_trigger", "uc_hp_trigger", 140},
      {"uc.hp_exit", "uc_hp_exit", 360},
      {"uc.ammo_trigger", "uc_ammo_trigger", 30},
      {"uc.ammo_exit", "uc_ammo_exit", 150},
      {"uc.base_defense_hp", "uc_base_defense_hp", 2000},
      {"uc.early_remain", "uc_early_remain", 240},
      {"uc.attack_hp", "uc_attack_hp", 250},
      {"uc.endgame_remain", "uc_endgame_remain", 60}}) {
    declare_scoped_param(scoped_name, legacy_name, default_val);
  }

  for (const auto & setting : std::vector<std::pair<std::string, double>>{
      {"supply_timeout", 25.0}, {"supply_retry", 15.0}, {"navigation_timeout", 45.0}}) {
    const double value = node()->declare_parameter(setting.first, setting.second);
    if (!std::isfinite(value) || value <= 0) { throw std::invalid_argument(setting.first + " must be positive"); }
    bb->set(setting.first, value);
  }
  initRefereeInputs();
  initNavActionStatus();
  initNavigationFeedback();
  initPassageInputs();
}

void SentryBehaviorServer::initPassageInputs()
{
  subscriptions_.push_back(
    node()->create_subscription<srm27_minco_interfaces::msg::PassageState>(
      "passage/state", 10,
      [this](const srm27_minco_interfaces::msg::PassageState::SharedPtr msg) {
        using Msg = srm27_minco_interfaces::msg::PassageState;
        auto bb = globalBlackboard();
        const bool active = msg->phase != Msg::PHASE_IDLE;
        bb->set("passage_active", active);
        bb->set("passage_phase", static_cast<int>(msg->phase));
        bb->set("passage_lane", static_cast<int>(msg->lane_index));
        bb->set("passage_under_beam", static_cast<bool>(msg->under_beam));
        bb->set("passage_committed", static_cast<bool>(msg->committed));
        bb->set("passage_lower_gimbal", static_cast<bool>(msg->lower_gimbal_requested || msg->under_beam));
        bb->set("passage_chassis_ready", static_cast<bool>(msg->chassis_ready));
        bb->set("passage_blocked", msg->phase == Msg::PHASE_BLOCKED);
        bb->set("passage_blocked_lane", static_cast<int>(msg->blocked_lane));
        last_passage_state_rx_ = std::chrono::steady_clock::now();
        has_passage_state_rx_ = true;
      }));
}

void SentryBehaviorServer::refreshPassageState()
{
  if (!has_passage_state_rx_) {
    return;
  }
  const auto age = std::chrono::steady_clock::now() - last_passage_state_rx_;
  if (age > std::chrono::milliseconds(600)) {
    auto bb = globalBlackboard();
    bb->set("passage_active", false);
    bb->set("passage_phase", 0);
    bb->set("passage_lane", -1);
    bb->set("passage_under_beam", false);
    bb->set("passage_committed", false);
    bb->set("passage_lower_gimbal", false);
    bb->set("passage_chassis_ready", false);
    bb->set("passage_blocked", false);
    has_passage_state_rx_ = false;
  }
}

void SentryBehaviorServer::initNavActionStatus()
{
  const auto action_name =
    node()->declare_parameter<std::string>("nav_action_name", "navigate_to_pose");
  auto bb = globalBlackboard();
  bb->set("nav_action_state", 0);
  bb->set("nav_action_active", false);
  bb->set("nav_action_arrived", false);

  // 外部（RViz / CLI / 其他节点）下发的 Nav2 目标不会经过本树的 NavigateThroughPoses，
  // 因此直接跟踪 action 状态，供 test_chassis_spin 这类“只看导航状态”的测试树使用。
  subscriptions_.push_back(node()->create_subscription<action_msgs::msg::GoalStatusArray>(
    action_name + "/_action/status", rclcpp::QoS(1).transient_local(),
    [this](const action_msgs::msg::GoalStatusArray::SharedPtr status) {
      int state = 0;
      if (!status->status_list.empty()) {
        const auto latest = std::max_element(
          status->status_list.begin(), status->status_list.end(),
          [](const auto & a, const auto & b) {
            return rclcpp::Time(a.goal_info.stamp) < rclcpp::Time(b.goal_info.stamp);
          });
        switch (latest->status) {
          case action_msgs::msg::GoalStatus::STATUS_ACCEPTED:
          case action_msgs::msg::GoalStatus::STATUS_EXECUTING:
          case action_msgs::msg::GoalStatus::STATUS_CANCELING:
            state = 1;
            break;
          case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED:
            state = 2;
            break;
          default:
            state = 0;
            break;
        }
      }
      auto blackboard = globalBlackboard();
      blackboard->set("nav_action_state", state);
      blackboard->set("nav_action_active", state == 1);
      blackboard->set("nav_action_arrived", state == 2);
    }));
}

void SentryBehaviorServer::initNavigationFeedback()
{
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  using Status = action_msgs::msg::GoalStatus;
  // Observe the post-avoidance translation. An accepted Nav2 action alone
  // does not tell us whether the robot is actually being driven.
  subscriptions_.push_back(node()->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_nav_body", 1, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
      const auto speed = std::hypot(msg->linear.x, msg->linear.y);
      if (std::isfinite(speed) && speed > 0.02) {
        last_translation_.store(std::chrono::steady_clock::now());
      }
    }));
  subscriptions_.push_back(node()->create_subscription<Diagnostics>(
    "planning/diagnostics", 1, [this](Diagnostics::ConstSharedPtr msg) {
      for (const auto & status : msg->status) {
        for (const auto & field : status.values) {
          if (field.key == "planning_result") {
            const bool ok = field.value == "success" || field.value == "already_at_goal";
            planner_failed_at_.store(ok ? SteadyTime{} : std::chrono::steady_clock::now());
          }
        }
      }
    }));
  subscriptions_.push_back(node()->create_subscription<Diagnostics>(
    "FollowPath/diagnostics", 1, [this](Diagnostics::ConstSharedPtr msg) {
      for (const auto & status : msg->status) {
        bool escape = false, hold = false, controller = false;
        for (const auto & field : status.values) {
          if (field.key == "recovery_active") {
            controller = true;
            escape |= field.value == "true";
          }
          if (field.key == "command_owner") {
            controller = true;
            escape |= field.value == "recovery";
          }
          if (field.key == "planning_result") { hold = field.value == "localization_hold"; }
        }
        if (!controller && !hold) { continue; }
        const auto now = std::chrono::steady_clock::now();
        recovery_at_.store(escape ? now : SteadyTime{});
        controller_hold_at_.store(hold ? now : SteadyTime{});
      }
    }));
  backup_status_ = node()->create_subscription<action_msgs::msg::GoalStatusArray>(
    "backup/_action/status", rclcpp::QoS(1).transient_local(),
    [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr msg) {
      backup_active_.store(std::any_of(msg->status_list.begin(), msg->status_list.end(),
        [](const auto & s) { return s.status == Status::STATUS_EXECUTING; }));
    });
}

std::string SentryBehaviorServer::ulDefenseReason(bool localization_ready, bool stationary)
{
  auto bb = globalBlackboard();
  const auto now = std::chrono::steady_clock::now();
  if (!localization_ready || !bb->get<bool>("inputs_ready")) { return "localization"; }
  if (stationary) {
    navigation_since_ = {};
    return {};
  }
  if (navigation_since_ == SteadyTime{}) { navigation_since_ = now; }
  // The diagnostics period is 0.5 simulated seconds. Edges are published
  // immediately. Bound a missed edge and ignore samples from a previous leg.
  const auto recent = [this, now](SteadyTime stamp) {
    return stamp >= navigation_since_ && now - stamp < std::chrono::seconds(2);
  };
  // Action status is event driven. A server that exits mid-backup cannot
  // send the terminal status. Don't keep its EXECUTING state forever.
  if (backup_active_.load() && backup_status_->get_publisher_count() == 0) {
    backup_active_.store(false);
  }
  if (backup_active_.load() || recent(recovery_at_.load())) { return "recovery"; }
  if (recent(planner_failed_at_.load())) { return "planning"; }
  if (!bb->get<std::string>("nav_fault").empty()) { return "retry"; }
  // Covers a failed global plan, no FollowPath at all, or an avoidance stop.
  // Ignore the initial request and short pauses between successive commands.
  if (now - std::max(navigation_since_, last_translation_.load()) >
    std::chrono::milliseconds(500))
  {
    return "no_translation";
  }
  return {};
}

void SentryBehaviorServer::stopOutputs()
{
  spin_tracker_->clearGoal();
  {
    std::lock_guard<std::mutex> lock(spin_tracker_->mutex);
    spin_tracker_->spin_reference.reset();
    spin_tracker_->evasion_smoothing = false;
    spin_tracker_->last_cmd_wz = 0.0;
  }
  if (!rclcpp::ok() || globalBlackboard()->get<bool>("dry_run")) { return; }
  rotation_pub_->publish(geometry_msgs::msg::Twist{});
  defense_pub_->publish(std_msgs::msg::Bool{});
  hold_spin_pub_->publish(std_msgs::msg::Float64{});
  if (!globalBlackboard()->get<bool>("dry_run")) {
    permit_pub_->publish(std_msgs::msg::Bool{});
  }
  globalBlackboard()->set("motion_allowed", false);
}

bool SentryBehaviorServer::onGoalReceived(
  const std::string & tree_name, const std::string & payload)
{
  RCLCPP_INFO(
    node()->get_logger(), "onGoalReceived with tree name '%s' with payload '%s'", tree_name.c_str(),
    payload.c_str());
  if (tree_name == "rmul_2027" && !enforce_mux_guard_ && !globalBlackboard()->get<bool>("dry_run")) {
    RCLCPP_ERROR(node()->get_logger(), "UL automatic control requires the mux guard");
    return false;
  }
  return true;
}

// Publish topology once per tree, then one state byte per node per tick. A synchronous
// node may have already been reset to IDLE by its parent when onLoopAfterTick runs.
void SentryBehaviorServer::publishTree(BT::Tree & tree)
{
  trace_subscriptions_.clear();
  trace_nodes_.clear();
  tick_states_.clear();
  tree_id_ = tree.subtrees.front()->tree_ID;
  std::ostringstream json;
  json << R"({"id":)" << std::quoted(tree_id_) << R"(,"nodes":[)";
  auto visit = [&](auto && self, BT::TreeNode * current, int parent) -> void {
    const auto index = trace_nodes_.size();
    if (index) { json << ","; }
    auto label = current->name();
    std::replace_if(label.begin(), label.end(), [](unsigned char c) {return c < 32;}, ' ');
    json << "[" << parent << "," << std::quoted(current->registrationName())
         << "," << std::quoted(label) << "]";
    trace_nodes_.push_back(current);
    tick_states_.push_back('0');
    trace_subscriptions_.push_back(current->subscribeToStatusChange(
      [this, index](auto, const BT::TreeNode &, auto, BT::NodeStatus status) {
        if (status != BT::NodeStatus::IDLE) {
          tick_states_[index] = '0' + static_cast<int>(status);
        }
      }));
    if (auto control = dynamic_cast<BT::ControlNode *>(current)) {
      for (auto child : control->children()) { self(self, child, index); }
    } else if (auto decorator = dynamic_cast<BT::DecoratorNode *>(current)) {
      if (decorator->child()) { self(self, decorator->child(), index); }
    }
  };
  visit(visit, tree.rootNode(), -1);
  std_msgs::msg::String msg;
  msg.data = json.str() + "]}";
  tree_pub_->publish(msg);
}

void SentryBehaviorServer::onTreeCreated(BT::Tree & tree)
{
  armed_match_ = -1;
  navigation_since_ = {};
  globalBlackboard()->set<BT::TreeNode *>("navigation_owner", nullptr);
  if (use_cout_logger_) {
    logger_cout_ = std::make_shared<BT::StdCoutLogger>(tree);
  }
  publishTree(tree);
  tick_count_ = 0;
  publishSpinDebugState(true);
}

std::optional<BT::NodeStatus> SentryBehaviorServer::onLoopAfterTick(BT::NodeStatus /*status*/)
{
  ++tick_count_;
  refreshPassageState();
  auto bb = globalBlackboard();
  const bool dry_run = bb->get<bool>("dry_run");
  // 测试模式（enforce_mux_guard=false）跳过这里，避免把启动脚本设好的
  // decision_required=false 又改回 true（无裁判输入时会把自转/导航全部清零）。
  if (enforce_mux_guard_ && !dry_run && !bb->get<bool>("guard_ready")) {
    const auto now = std::chrono::steady_clock::now();
    if (guard_future_.valid()) {
      if (guard_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        const auto response = guard_future_.get();
        bb->set("guard_ready", response && response->results.size() == 1 && response->results[0].successful);
        guard_future_ = {};
      } else if (now >= guard_retry_at_) {
        // 服务发现阶段可能丢失首次响应；在 mux 确认守卫开启前保持禁行，并清理超时未决请求。
        guard_client_->remove_pending_request(guard_request_id_);
        guard_future_ = {};
      }
    } else if (now >= guard_retry_at_ && guard_client_->service_is_ready()) {
      auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
      request->parameters.push_back(rclcpp::Parameter("decision_required", true).to_parameter_msg());
      auto pending = guard_client_->async_send_request(request);
      guard_request_id_ = pending.request_id;
      guard_future_ = pending.future.share();
      guard_retry_at_ = now + std::chrono::seconds(1);
    }
  }
  {
    const auto values = node()->get_parameters({"spin.moving_speed", "spin.arrived_speed",
      "spin.supply_speed", "spin.return_home_speed", "spin.evasion_speed",
      "spin.arrive_tolerance", "spin.leave_tolerance", "spin.evasion_min_speed",
      "spin.evasion_duration_ms"});
    std::lock_guard<std::mutex> lock(spin_tracker_->mutex);
    spin_tracker_->moving_speed = values[0].as_double();
    spin_tracker_->arrived_speed = values[1].as_double();
    spin_tracker_->supply_speed = values[2].as_double();
    spin_tracker_->return_home_speed = values[3].as_double();
    spin_tracker_->evasion_speed = values[4].as_double();
    spin_tracker_->arrive_tolerance = values[5].as_double();
    spin_tracker_->leave_tolerance = values[6].as_double();
    spin_tracker_->evasion_min_speed = values[7].as_double();
    spin_tracker_->evasion_duration_ms = static_cast<int>(values[8].as_int());
    spin_tracker_->evaluateLocked();
    spin_tracker_->syncToBlackboard();
  }
  std_msgs::msg::Float64 hold;
  bool stationary = false;
  // Gate both the moving command and the stationary spin lease, including on
  // bypass maps without a passage guard. Keep the current crossing goal intact.
  const auto projection = ul_projection_ns_.load();
  const auto ros_now = node()->now().nanoseconds();
  const bool ul = tree_id_ == "rmul_2027";
  const auto controller_hold = controller_hold_at_.load();
  const bool holding = ul && controller_hold != SteadyTime{} &&
    std::chrono::steady_clock::now() - controller_hold < std::chrono::seconds(2);
  const bool localization_ready = !holding && (!require_ul_localization_ ||
    (projection > 0 && projection <= ros_now && ros_now - projection <= 350000000 &&
    std::chrono::steady_clock::now() < ul_projection_until_.load()));
  const bool match = !dry_run && bb->get<bool>("guard_ready") &&
    bb->get<bool>("referee_ready") && bb->get<bool>("status_valid") && bb->get<bool>("chassis_enabled") &&
    bb->get<int>("hp") > 0 && bb->get<int>("game_progress") == 4 && bb->get<int>("remain_time") > 0;
  const bool enabled = match && localization_ready && bb->get<bool>("motion_allowed") &&
    bb->get<bool>("inputs_ready");
  const bool passage = bb->get<bool>("passage_active") || bb->get<bool>("passage_under_beam") ||
    bb->get<bool>("passage_committed") || bb->get<bool>("passage_lower_gimbal");
  std::string defense_reason;
  geometry_msgs::msg::Twist rotation;
  {
    std::lock_guard<std::mutex> lock(spin_tracker_->mutex);
    if (ul) {
      spin_tracker_->last_spin_mode = bb->get<std::string>("ul_spin_mode");
      spin_tracker_->last_cmd_wz = bb->get<double>("ul_spin_wz");
    }
    const bool reached = spin_tracker_->nav_goal_finished && spin_tracker_->nav_arrived;
    const bool supplying = (spin_tracker_->last_spin_mode == "SUPPLY_HOLD" ||
      spin_tracker_->last_spin_mode == "RETURN_HOME") &&
      !spin_tracker_->has_active_goal && bb->get<bool>("rfid_supply");
    stationary = enabled && (reached || supplying) && spin_tracker_->last_spin_mode != "MATCH_STOP";
    if (ul) {
      // A first acquisition is not a loss. Arm only after the match and
      // localization gates have both opened in this match.
      const auto epoch = bb->get<int>("match_epoch");
      const bool safe = match && bb->get<int>("game_type") == 4 &&
        bb->get<int>("remain_time") <= 300 && bb->get<bool>("waypoints_calibrated");
      if (!safe) {
        armed_match_ = -1;
        navigation_since_ = {};
      } else if (enabled) {
        armed_match_ = epoch;
      }
      if (safe && armed_match_ == epoch && !passage) {
        defense_reason = ulDefenseReason(localization_ready, stationary);
      }
      if (!defense_reason.empty()) {
        spin_tracker_->last_spin_mode = "DEFENSE";
        spin_tracker_->last_cmd_wz = 8.0;
      } else if (!safe || !enabled || passage) {
        spin_tracker_->last_spin_mode = safe && passage ? "PASSAGE_ALIGN" : "MATCH_STOP";
        spin_tracker_->last_cmd_wz = 0.0;
      }
      rotation.angular.z = spin_tracker_->last_cmd_wz;
    }
    if (stationary && !ul) {
      hold.data = spin_tracker_->last_cmd_wz;
    }
  }
  // UL publishes rotation_cmd even at rest. Its hold lease must not override
  // a zero from passage/rotation_cmd. A loss never grants translation.
  const bool permit = enabled && (bb->get<bool>("navigation_ready") || stationary);
  if (!dry_run) {
    std_msgs::msg::Bool defense;
    defense.data = !defense_reason.empty();
    defense_pub_->publish(defense);
    std_msgs::msg::Bool allowed;
    allowed.data = permit;
    permit_pub_->publish(allowed);
    hold_spin_pub_->publish(hold);
    if (ul) { rotation_pub_->publish(rotation); }
  }
  for (size_t i = 0; i < trace_nodes_.size(); ++i) {
    if (tick_states_[i] == '0') {
      tick_states_[i] = '0' + static_cast<int>(trace_nodes_[i]->status());
    }
  }
  // Spin arbitration runs before the navigation branch for the next tick. Never
  // treat a finished supply goal as a finished center goal on the release tick.
  const bool heading_home = bb->get<bool>("ul_heading_home");
  bb->set("ul_home_goal", heading_home);
  // The tree keeps its outbound branch until it has cleared the beam.
  const bool using_passage = !heading_home && bb->get<bool>("ul_outbound_passage");
  std::ostringstream json;
  json << std::boolalpha << "{\"mode\":\"" << bb->get<std::string>("decision_mode")
       << "\",\"reason\":\"" << bb->get<std::string>("decision_reason")
       << "\",\"dry_run\":" << dry_run << ",\"motion_permit\":" << permit
       << ",\"defense_reason\":" << std::quoted(defense_reason)
       << ",\"guard_ready\":" << bb->get<bool>("guard_ready")
       << ",\"referee_ready\":" << bb->get<bool>("referee_ready")
       << ",\"localization_ready\":" << localization_ready
       << ",\"localization_required\":" << require_ul_localization_
       << ",\"inputs_ready\":" << bb->get<bool>("inputs_ready")
       << ",\"arrived\":" << bb->get<bool>("nav_arrived")
       << ",\"nav_fault\":\"" << bb->get<std::string>("nav_fault") << "\""
       << ",\"hp\":" << bb->get<int>("hp") << ",\"ammo\":" << bb->get<int>("ammo")
       << ",\"ammo_valid\":" << bb->get<bool>("ammo_valid")
       << ",\"arena_valid\":" << bb->get<bool>("arena_valid")
       << ",\"ul_center_valid\":" << bb->get<bool>("ul_center_valid")
       << ",\"ul_center_control\":" << bb->get<int>("ul_center_control")
       << ",\"ul_center_activation\":" << bb->get<int>("ul_center_activation")
       << ",\"score_valid\":" << bb->get<bool>("score_valid")
       << ",\"control_lead\":" << bb->get<int>("control_lead")
       << ",\"own_outpost_control\":" << bb->get<int>("own_outpost_control")
       << ",\"enemy_outpost_control\":" << bb->get<int>("enemy_outpost_control")
       << ",\"waypoints_calibrated\":" << bb->get<bool>("waypoints_calibrated")
       << ",\"passage_phase\":" << bb->get<int>("passage_phase")
       << ",\"passage_under_beam\":" << bb->get<bool>("passage_under_beam")
       << ",\"passage_lower_gimbal\":" << bb->get<bool>("passage_lower_gimbal")
       << ",\"tree\":" << std::quoted(tree_id_) << ",\"states\":" << std::quoted(tick_states_)
       << ",\"route\":" << std::quoted(bb->get<std::string>("ul_route"))
       << ",\"active_route\":" << std::quoted(using_passage ? "passage" : "bypass")
       << ",\"sortie\":" << bb->get<int>("ul_sortie")
       << ",\"bypass_sector\":" << (using_passage ? 0 : bb->get<int>("ul_bypass_sector"))
       << ",\"returning\":" << bb->get<bool>("ul_returning")
       << ",\"max_hp\":" << bb->get<int>("max_hp")
       << ",\"robot_id\":" << bb->get<int>("robot_id")
       << ",\"chassis_enabled\":" << bb->get<bool>("chassis_enabled")
       << ",\"status_valid\":" << bb->get<bool>("status_valid")
       << ",\"game_type\":" << bb->get<int>("game_type")
       << ",\"game_progress\":" << bb->get<int>("game_progress")
       << ",\"remain_time\":" << bb->get<int>("remain_time")
       << ",\"rfid_supply\":" << bb->get<bool>("rfid_supply")
       << ",\"rfid_center\":" << bb->get<bool>("rfid_center")
       << ",\"passage_committed\":" << bb->get<bool>("passage_committed")
       << ",\"passage_chassis_ready\":" << bb->get<bool>("passage_chassis_ready")
       << ",\"passage_lane\":" << bb->get<int>("passage_lane")
       << ",\"navigation_ready\":" << bb->get<bool>("navigation_ready")
       << ",\"finished\":" << bb->get<bool>("nav_goal_finished")
       << ",\"distance\":" << bb->get<double>("dist_to_goal");
  {
    std::lock_guard<std::mutex> lock(spin_tracker_->mutex);
    json << ",\"spin_mode\":" << std::quoted(spin_tracker_->last_spin_mode)
         << ",\"wz\":" << spin_tracker_->last_cmd_wz;
    if (spin_tracker_->has_active_goal) {
      std::vector<geometry_msgs::msg::PoseStamped> route;
      if (bb->get("nav_route", route) && !route.empty()) {
        json << ",\"waypoints\":[";
        for (size_t i = 0; i < route.size(); ++i) {
          const auto & pos = route[i].pose.position;
          json << (i ? ",[" : "[") << pos.x << "," << pos.y << "]";
        }
        json << "]";
      }
      auto & p = spin_tracker_->active_goal.pose.position;
      json << ",\"goal\":[" << p.x << "," << p.y << "]";
    }
  }
  json << ",\"posture_transport\":\"unavailable\"}";
  std_msgs::msg::String report;
  report.data = json.str();
  status_pub_->publish(report);
  std::fill(tick_states_.begin(), tick_states_.end(), '0');
  publishSpinDebugState(false);
  return std::nullopt;
}

std::optional<std::string> SentryBehaviorServer::onTreeExecutionCompleted(
  BT::NodeStatus status, bool was_cancelled)
{
  RCLCPP_INFO(
    node()->get_logger(), "onTreeExecutionCompleted with status=%d (canceled=%d) after %d ticks",
    static_cast<int>(status), was_cancelled, tick_count_);
  stopOutputs();
  logger_cout_.reset();
  std::string result = treeName() +
                       " tree completed with status=" + std::to_string(static_cast<int>(status)) +
                       " after " + std::to_string(tick_count_) + " ticks";
  return result;
}

}  // namespace srm27_behavior

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  auto action_server = std::make_shared<srm27_behavior::SentryBehaviorServer>(options);

  action_server->node()->declare_parameter<std::string>("models_output_path", "");

  RCLCPP_INFO(action_server->node()->get_logger(), "Starting SentryBehaviorServer");

  rclcpp::executors::MultiThreadedExecutor exec(
    rclcpp::ExecutorOptions(), 2, false, std::chrono::milliseconds(250));
  exec.add_node(action_server->node());
  exec.spin();
  exec.remove_node(action_server->node());

  // Groot2 editor requires a model of your registered Nodes.
  // You don't need to write that by hand, it can be automatically
  // generated using the following command.
  std::string xml_models = BT::writeTreeNodesModelXML(action_server->factory());

  // Model generation is a developer tool. Only write when an explicit output path is supplied;
  // installed robot deployments must never modify the source or install tree.
  const auto models_output = action_server->node()->get_parameter("models_output_path").as_string();
  if (!models_output.empty()) {
    const std::filesystem::path output_path(models_output);
    std::error_code error;
    std::filesystem::create_directories(output_path.parent_path(), error);
    if (error) {
      RCLCPP_ERROR(
        action_server->node()->get_logger(), "Cannot create behavior model directory '%s': %s",
        output_path.parent_path().c_str(), error.message().c_str());
    } else {
      std::ofstream file(output_path);
      if (!file) {
        RCLCPP_ERROR(
          action_server->node()->get_logger(), "Cannot write behavior tree models to '%s'",
          output_path.c_str());
      } else {
        file << xml_models;
      }
    }
  }

  rclcpp::shutdown();
}
