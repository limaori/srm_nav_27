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

#include <charconv>
#include <cmath>
#include <type_traits>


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
#include "rm_decision_interfaces/msg/sefdefined.hpp"
namespace srm27_behavior
{
template <typename T, typename Hook>
void SentryBehaviorServer::subscribe(
  const std::string & topic, const std::string & bb_key, const rclcpp::QoS & qos, Hook && hook)
{
  auto sub = node()->create_subscription<T>(
    topic, qos, [this, bb_key, hook = std::forward<Hook>(hook)](const typename T::SharedPtr msg) {
      if (!bb_key.empty()) {
        globalBlackboard()->set(bb_key, *msg);
        globalBlackboard()->set(bb_key + "_received", std::chrono::steady_clock::now());
      }
      if constexpr (!std::is_same_v<std::decay_t<Hook>, std::nullptr_t>) {
        hook(*msg);
      }
    });
  subscriptions_.push_back(sub);
}

void SentryBehaviorServer::initRefereeInputs()
{
  require_ul_localization_ = node()->declare_parameter("ul.require_localization", false);
  if (require_ul_localization_) {
    // A frozen map transform may still yield a fresh composite pose from odom.
    // Use the backend's own projection stamp and expire on both clocks.
    subscribe<std_msgs::msg::String>(
      "backend_node/localization_state", "", rclcpp::QoS(1).reliable().durability_volatile(),
      [this](const std_msgs::msg::String & m) {
        const auto fields = ";" + m.data + ";";
        if (fields.find(";pose_trusted=true;") != std::string::npos &&
          fields.find(";tf_frozen=false;") != std::string::npos)
        {
          if (fields.find(";tf_published=false;") != std::string::npos) { return; }
          const auto key = fields.find(";stamp_ns=");
          if (key != std::string::npos && fields.find(";tf_published=true;") != std::string::npos) {
            const auto begin = key + sizeof(";stamp_ns=") - 1;
            const auto end = fields.data() + fields.find(';', begin);
            std::int64_t stamp = 0;
            const auto parsed = std::from_chars(fields.data() + begin, end, stamp);
            if (parsed.ec == std::errc{} && parsed.ptr == end && stamp > 0) {
              if (stamp != ul_projection_ns_.exchange(stamp)) {
                ul_projection_until_.store(std::chrono::steady_clock::now() + std::chrono::milliseconds(350));
              }
              return;
            }
          }
        }
        ul_projection_ns_.store(0);
      });
  }
  subscribe<rm_decision_interfaces::msg::EventData>(
    "referee/event_data", "referee_eventData", rclcpp::QoS(10),
    [this](const rm_decision_interfaces::msg::EventData & m) {
      auto bb = globalBlackboard();
      bb->set("event_valid", true);
      bb->set("center_status", static_cast<int>(m.center_gain_point_status));
      bb->set("fortress_status", static_cast<int>(m.fortress_gain_point_status));
      bb->set("central_highland_status", static_cast<int>(m.central_highland_status));
      bb->set("big_energy_status", static_cast<int>(m.big_energy_status));
    });

  subscribe<rm_decision_interfaces::msg::AllyRobotHP>(
    "referee/ally_robot_hp", "referee_allyRobotHP", rclcpp::QoS(10),
    [this](const rm_decision_interfaces::msg::AllyRobotHP & m) {
      auto bb = globalBlackboard();
      bb->set("ally_hp_valid", true);
      bb->set("ally_outpost_hp", static_cast<int>(m.ally_outpost_hp));
      bb->set("ally_base_hp", static_cast<int>(m.ally_base_hp));
      bb->set("ally_sentry_hp", static_cast<int>(m.ally_7_robot_hp));
    });

  subscribe<rm_decision_interfaces::msg::GameStatus>(
    "referee/game_status", "referee_gameStatus", rclcpp::QoS(10),
    [this](const rm_decision_interfaces::msg::GameStatus & m) {
      auto bb = globalBlackboard();
      if (m.game_progress == 4 &&
          (previous_progress_ != 4 || static_cast<int>(m.stage_remain_time) > previous_remain_ + 5)) {
        bb->set("match_epoch", ++match_epoch_);
        bb->get<std::shared_ptr<SentryPostureState>>("sentry_posture_state")->reset();
        bb->set("needs_supply", false);
        const int hp = bb->get<int>("hp");
        // The identity packet can arrive just before the first in-game packet.
        bb->set("ul_returning", bb->get<bool>("status_valid") && hp * 100 < bb->get<int>("max_hp") * 30);
        bb->set("ul_heading_home", false);
        previous_hp_ = -1;
        ul_departed_ = false;
        bb->set("ul_sortie", 1);
        geometry_msgs::msg::PoseStamped pose;
        if (bb->get("nav_mapPose", pose)) { updateCrossing(pose); }
        spin_tracker_->clearGoal();
      }
      previous_progress_ = m.game_progress;
      previous_remain_ = m.stage_remain_time;
      bb->set("game_valid", true);
      bb->set("game_type", static_cast<int>(m.game_type));
      bb->set("game_progress", static_cast<int>(m.game_progress));
      bb->set("remain_time", static_cast<int>(m.stage_remain_time));
    });

  subscribe<rm_decision_interfaces::msg::GroundRobotPosition>(
    "referee/ground_robot_position", "referee_groundRobotPosition");

  subscribe<rm_decision_interfaces::msg::RfidStatus>(
    "referee/rfid_status", "referee_rfidStatus", rclcpp::QoS(10),
    [this](const rm_decision_interfaces::msg::RfidStatus & m) {
      auto bb = globalBlackboard();
      const bool supply =
        (m.friendly_supply_zone_non_overlap == m.DETECTED) ||
        (m.friendly_supply_zone_overlap == m.DETECTED);
      bb->set("rfid_supply", supply);
      int hp = 0, max_hp = 0;
      const bool full_hp = bb->get("hp", hp) && bb->get("max_hp", max_hp) && max_hp > 0 && hp >= max_hp;
      const bool supply_cleared = supply || full_hp;
      bb->set("supply_exit_allowed", supply_cleared);
      if (supply_cleared && previous_hp_ > 0) { bb->set("needs_supply", false); }
      bb->set("rfid_center", m.center_gain_point_rmul == m.DETECTED);
      bb->set("rfid_fortress", m.friendly_fortress_gain == m.DETECTED);
    });

  subscribe<rm_decision_interfaces::msg::Sefdefined>(
    node()->declare_parameter("status_topic", std::string("/srm/sefdefined")),
    "referee_identity", rclcpp::QoS(10),
    [this](const rm_decision_interfaces::msg::Sefdefined & m) {
      auto bb = globalBlackboard();
      const bool valid = (m.robot_id == 7 || m.robot_id == 107) &&
        m.maximum_hp > 0 && m.current_hp <= m.maximum_hp;
      if (valid) {
        if (previous_hp_ == 0 && m.current_hp > 0) { bb->set("needs_supply", true); }
        // Integer cross-products preserve strict entry and inclusive release for any maximum.
        // A revived sentry must also clear weakness at its own supply card.
        if (m.current_hp * 100 < m.maximum_hp * 30 || bb->get<bool>("needs_supply")) {
          bb->set("ul_returning", true);
        } else if (m.current_hp * 100 >= m.maximum_hp * 95) {
          // Count a completed return once, before releasing the latch. Rebuild
          // both routes now so the next tick need not wait for another pose.
          geometry_msgs::msg::PoseStamped pose;
          if (ul_departed_ && previous_progress_ == 4 && bb->get<bool>("ul_returning") &&
            bb->get<bool>("ul_heading_home") && bb->get("nav_mapPose", pose))
          {
            std::chrono::steady_clock::time_point received;
            const bool at_card = bb->get<bool>("rfid_supply") &&
              bb->get("referee_rfidStatus_received", received) &&
              std::chrono::duration<double>(std::chrono::steady_clock::now() - received).count() <
              input_timeout_sec_;
            const auto & p = pose.pose.position;
            const auto & home = home_.pose.position;
            if (at_card || std::hypot(p.x - home.x, p.y - home.y) <= bb->get<double>("ul_hold_radius")) {
              ul_departed_ = false;
              bb->set("ul_sortie", bb->get<int>("ul_sortie") + 1);
              updateCrossing(pose);
            }
          }
          bb->set("ul_returning", false);
        }
        previous_hp_ = m.current_hp;
        bool rfid_supply = false;
        (void)bb->get("rfid_supply", rfid_supply);
        const bool supply_cleared = rfid_supply || (m.maximum_hp > 0 && m.current_hp >= m.maximum_hp);
        bb->set("supply_exit_allowed", supply_cleared);
        if (m.current_hp > 0 && supply_cleared) { bb->set("needs_supply", false); }
      }
      bb->set("robot_id", static_cast<int>(m.robot_id));
      bb->set("status_valid", valid);
      bb->set("chassis_enabled", m.power_management_chassis_output != 0);
      bb->set("hp", static_cast<int>(m.current_hp));
      bb->set("max_hp", static_cast<int>(m.maximum_hp));
      rm_decision_interfaces::msg::RobotStatus status;
      (void)bb->get("referee_robotStatus", status);
      status.robot_id = m.robot_id;
      status.current_hp = m.current_hp;
      status.maximum_hp = m.maximum_hp;
      status.status_valid = valid;
      bb->set("referee_robotStatus", status);
    });

  // 聚合状态仍供热量/受击插件读取，但它的到达不能证明身份、HP 或弹量新鲜。
  subscribe<rm_decision_interfaces::msg::RobotStatus>(
    "referee/robot_status", "referee_aggregate", rclcpp::QoS(10),
    [this](const rm_decision_interfaces::msg::RobotStatus & m) {
      auto bb = globalBlackboard();
      rm_decision_interfaces::msg::RobotStatus status;
      (void)bb->get("referee_robotStatus", status);
      status.shooter_heat = m.shooter_heat;
      status.heat_valid = m.heat_valid;
      status.damage_info_valid = m.damage_info_valid;
      status.hp_deduction_reason = m.hp_deduction_reason;
      status.is_attacked = m.is_attacked;
      status.armor_id = m.armor_id;
      bb->set("referee_robotStatus", status);
    });

  subscribe<rm_decision_interfaces::msg::ProjectileAllowance>(
    "referee/projectile_allowance", "referee_projectileAllowance", rclcpp::QoS(10),
    [this](const rm_decision_interfaces::msg::ProjectileAllowance & m) {
      auto bb = globalBlackboard();
      bb->set("ammo_valid", true);
      bb->set("ammo", static_cast<int>(m.projectile_allowance_17mm));
      bb->set("gold", static_cast<int>(m.remaining_gold_coin));
      rm_decision_interfaces::msg::RobotStatus status;
      if (bb->get("referee_robotStatus", status)) {
        status.projectile_allowance_17mm = m.projectile_allowance_17mm;
        status.remaining_gold_coin = m.remaining_gold_coin;
        status.ammo_valid = true;
        bb->set("referee_robotStatus", status);
      }
    });

  subscribe<rm_decision_interfaces::msg::SwitchPosition>(
    "referee/switch_position", "referee_switchPosition", rclcpp::QoS(10),
    [this](const rm_decision_interfaces::msg::SwitchPosition & m) {
      auto bb = globalBlackboard();
      bb->set("switch_valid", true);
      bb->set("switch_position", static_cast<int>(m.switch_position));
    });

  subscribe<rm_decision_interfaces::msg::Buff>("referee/buff", "referee_buff");

  subscribe<nav_msgs::msg::Odometry>(
    "odometry", "nav_odometry", rclcpp::QoS(10),
    [this](const nav_msgs::msg::Odometry & m) {
      const double age = (node()->now() - rclcpp::Time(m.header.stamp)).seconds();
      if (m.header.frame_id == map_frame_ && age >= 0.0 && age < input_timeout_sec_ &&
          std::isfinite(m.pose.pose.position.x) && std::isfinite(m.pose.pose.position.y)) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = m.header;
        pose.pose = m.pose.pose;
        globalBlackboard()->set("nav_mapPose", pose);
        const auto stamp = rclcpp::Time(pose.header.stamp).nanoseconds();
        if (stamp != last_pose_stamp_) {
          last_pose_stamp_ = stamp;
          globalBlackboard()->set("nav_mapPose_received", std::chrono::steady_clock::now());
        }
        updateCrossing(pose);
        spin_tracker_->updateRobotPose(pose);
      }
    });

  subscribe<geometry_msgs::msg::PoseStamped>(
    "enemy_pose", "enemy_pose", rclcpp::SensorDataQoS());

  auto costmap_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  subscribe<nav_msgs::msg::OccupancyGrid>(
    "global_costmap/costmap", "nav_globalCostmap", costmap_qos);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node()->get_clock());
  // 从一开始就复用服务端的命名空间和 TF 重映射；隐式监听节点在仿真首个短目标期间容易漏掉 map 帧。
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node(), true);
  map_pose_timer_ = node()->create_wall_timer(
    std::chrono::milliseconds(100), [this]() {
      if (!tf_buffer_->canTransform(map_frame_, robot_base_frame_, tf2::TimePointZero)) {
        refreshInputState();
        return;
      }
      geometry_msgs::msg::PoseStamped pose;
      if (nav2_util::getCurrentPose(pose, *tf_buffer_, map_frame_, robot_base_frame_, 0.1)) {
        const double age = (node()->now() - rclcpp::Time(pose.header.stamp)).seconds();
        if (age >= 0.0 && age < input_timeout_sec_ &&
            std::isfinite(pose.pose.position.x) && std::isfinite(pose.pose.position.y)) {
          globalBlackboard()->set("nav_mapPose", pose);
          const auto stamp = rclcpp::Time(pose.header.stamp).nanoseconds();
          if (stamp != last_pose_stamp_) {
            last_pose_stamp_ = stamp;
            globalBlackboard()->set("nav_mapPose_received", std::chrono::steady_clock::now());
          }
          updateCrossing(pose);
          spin_tracker_->updateRobotPose(pose);
        }
      }
      refreshInputState();
    });
}

void SentryBehaviorServer::updateCrossing(const geometry_msgs::msg::PoseStamped & pose)
{
  if (!has_bypass_approach_ && !has_bypass_corners_) { return; }
  auto bb = globalBlackboard();
  const auto & p = pose.pose.position;
  const bool mixed = bb->get<std::string>("ul_route") == "passage";
  const bool passage_outbound = mixed && bb->get<int>("ul_sortie") > 1;
  const auto & home = home_.pose.position;
  if ((has_bypass_approach_ || mixed) && previous_progress_ == 4 &&
    !bb->get<bool>("ul_returning") && std::hypot(p.x - home.x, p.y - home.y) > 1.5)
  {
    ul_departed_ = true;
  }
  bb->set("ul_outbound_passage", passage_outbound);
  std::string outbound, inbound;
  // Build the detour home on every pose, even during an outbound crossing.
  // A low-HP preemption can switch branches before another pose arrives.
  if (has_bypass_corners_) {
    // Project onto the calibrated bend-to-bend axis (also works on rotated maps).
    const auto & w = bypass_west_.pose.position;
    const auto & e = bypass_east_.pose.position;
    const double dx = e.x - w.x, dy = e.y - w.y;
    const double length = std::hypot(dx, dy);
    const double along = ((p.x - w.x) * dx + (p.y - w.y) * dy) / length;
    const double lateral = std::abs((p.x - w.x) * dy - (p.y - w.y) * dx) / length;
    const int sector = along < 0.4 ? 1 : (along > length - 0.4 ? 3 : 2);
    bb->set("ul_bypass_sector", sector);
    if (!passage_outbound) {
      // Longitudinal progress alone can skip the home-side turn while the robot
      // is still well north/south of the bypass lane. Keep that turn in the
      // committed route until the robot is aligned with the bend-to-bend lane.
      const bool on_bypass_lane = lateral <= 0.45;
      const bool west_turn_still_needed = sector == 1 ||
        (!on_bypass_lane && (!bypass_mid_along_ || along < *bypass_mid_along_ - 0.45));
      if (west_turn_still_needed && std::hypot(p.x - w.x, p.y - w.y) > 0.45) {
        outbound += "rmul_bypass_west|";
      }
      if (bypass_mid_along_) {
        const auto & m = bypass_middle_.pose.position;
        const bool at_middle = std::hypot(p.x - m.x, p.y - m.y) <= 0.45;
        const bool passed_middle = sector == 3 ||
          (on_bypass_lane && along > *bypass_mid_along_ + 0.45);
        if (!at_middle && !passed_middle) { outbound += "rmul_bypass_middle|"; }
      }
      if (sector != 3) { outbound += "rmul_bypass_east|"; }
    }
    if (sector == 3 && std::hypot(p.x - e.x, p.y - e.y) > 0.45) {
      inbound += "rmul_bypass_east|";
    }
    if (bypass_mid_along_) {
      const auto & m = bypass_middle_.pose.position;
      const bool at_middle = std::hypot(p.x - m.x, p.y - m.y) <= 0.45;
      const bool on_home_side = along < *bypass_mid_along_ - 0.45;
      if (!at_middle && !on_home_side) { inbound += "rmul_bypass_middle|"; }
    }
    if (sector != 1) { inbound += "rmul_bypass_west|"; }
  }
  if (has_bypass_approach_) {
    const auto & b = bypass_approach_.pose.position;
    const double dx = b.x - home.x, dy = b.y - home.y;
    const double length = std::hypot(dx, dy);
    const double along = ((p.x - home.x) * dx + (p.y - home.y) * dy) / length;
    // From the centre the last bend must be followed by the supply approach.
    if (!inbound.empty() || along > length + 0.45) {
      inbound += "rmul_bypass_approach|";
    } else if (!passage_outbound && along < length - 0.45) {
      outbound = "rmul_bypass_approach|" + outbound;
    }
  }
  if (passage_outbound) {
    const auto & b = exit_.pose.position;
    const double dx = b.x - home.x, dy = b.y - home.y;
    const double length = std::hypot(dx, dy);
    const double along = ((p.x - home.x) * dx + (p.y - home.y) * dy) / length;
    const double lateral = std::abs((p.x - home.x) * dy - (p.y - home.y) * dx) / length;
    // Join the tunnel axis from the supply side without backtracking on restart.
    if (along < length / 2 && lateral > 0.45) { outbound += "rmul_supply|"; }
    if (along < length - 0.45) { outbound += "rmul_passage_exit|"; }
  }
  bb->set("ul_outbound", outbound + "rmul_center");
  bb->set("ul_inbound", inbound + "rmul_supply");
}

void SentryBehaviorServer::refreshInputState()
{
  auto bb = globalBlackboard();
  const auto now = std::chrono::steady_clock::now();
  bool ready = true;
  for (const auto & key : {"referee_gameStatus", "referee_identity"}) {
    std::chrono::steady_clock::time_point received;
    ready = bb->get(std::string(key) + "_received", received) &&
            std::chrono::duration<double>(now - received).count() < input_timeout_sec_ && ready;
  }
  bb->set("referee_ready", ready);
  std::chrono::steady_clock::time_point pose_received;
  bb->set("inputs_ready", ready && bb->get("nav_mapPose_received", pose_received) &&
    std::chrono::duration<double>(now - pose_received).count() < input_timeout_sec_);
  std::chrono::steady_clock::time_point identity_received;
  if (!bb->get("referee_identity_received", identity_received) ||
      std::chrono::duration<double>(now - identity_received).count() >= input_timeout_sec_) {
    bb->set("status_valid", false);
  }
  std::chrono::steady_clock::time_point ammo_received;
  const bool ammo_valid = bb->get("referee_projectileAllowance_received", ammo_received) &&
    std::chrono::duration<double>(now - ammo_received).count() < input_timeout_sec_;
  bb->set("ammo_valid", ammo_valid);
  rm_decision_interfaces::msg::RobotStatus status;
  if (bb->get("referee_robotStatus", status)) {
    status.status_valid = bb->get<bool>("status_valid");
    status.ammo_valid = ammo_valid;
    std::chrono::steady_clock::time_point damage_received;
    if (!bb->get("referee_aggregate_received", damage_received) ||
        std::chrono::duration<double>(now - damage_received).count() >= input_timeout_sec_) {
      status.damage_info_valid = false;
      status.is_attacked = false;
    }
    bb->set("referee_robotStatus", status);
  }
  rm_decision_interfaces::msg::EventData events;
  std::chrono::steady_clock::time_point event_received;
  const bool arena_valid = bb->get("referee_eventData", events) && events.battlefield_valid &&
    bb->get("referee_eventData_received", event_received) &&
    std::chrono::duration<double>(now - event_received).count() < input_timeout_sec_;
  bb->set("arena_valid", arena_valid);
  const bool center_valid = events.center_control_valid && events.center_control <= 2 &&
    events.center_gain_point_status <= 3 && bb->get<int>("game_type") == 4 &&
    bb->get("referee_eventData_received", event_received) &&
    std::chrono::duration<double>(now - event_received).count() < input_timeout_sec_;
  bb->set("ul_center_valid", center_valid);
  bb->set("ul_center_control", center_valid ? static_cast<int>(events.center_control) : -1);
  bb->set("ul_center_activation", center_valid ? static_cast<int>(events.center_gain_point_status) : -1);
  const size_t own = bb->get<int>("robot_id") == 107 ? 1 : 0, enemy = 1 - own;
  bb->set("own_outpost_control", arena_valid ? static_cast<int>(events.outpost_control[own]) : -1);
  bb->set("enemy_outpost_control", arena_valid ? static_cast<int>(events.outpost_control[enemy]) : -1);
  bb->set("own_base_control", arena_valid ? static_cast<int>(events.base_control[own]) : -1);
  bb->set("enemy_base_control", arena_valid ? static_cast<int>(events.base_control[enemy]) : -1);
  bb->set("own_highland_activation", arena_valid ? static_cast<int>(events.highland_activation[own]) : -1);
  bb->set("own_outpost_activation", arena_valid ? static_cast<int>(events.outpost_activation[own]) : -1);
  bb->set("own_fortress_activation", arena_valid ? static_cast<int>(events.fortress_activation[own]) : -1);
  bb->set("own_base_activation", arena_valid ? static_cast<int>(events.base_activation[own]) : -1);
  rm_decision_interfaces::msg::AllyRobotHP hp;
  std::chrono::steady_clock::time_point hp_received;
  const bool score_valid = bb->get("referee_allyRobotHP", hp) && hp.control_score_valid &&
    bb->get("referee_allyRobotHP_received", hp_received) &&
    std::chrono::duration<double>(now - hp_received).count() < input_timeout_sec_;
  bb->set("score_valid", score_valid);
  bb->set("control_lead", score_valid ? static_cast<int>(hp.ally_control_degree) - hp.enemy_control_degree : 0);
  if (score_valid) {
    bb->set("ally_outpost_hp", static_cast<int>(own == 0 ? hp.red_outpost_hp : hp.blue_outpost_hp));
  }
  for (const auto & pair : std::vector<std::pair<std::string, std::string>>{
      {"referee_allyRobotHP", "ally_hp_valid"}, {"referee_eventData", "event_valid"},
      {"referee_switchPosition", "switch_valid"}}) {
    std::chrono::steady_clock::time_point received;
    bb->set(pair.second, bb->get(pair.first + "_received", received) &&
        std::chrono::duration<double>(now - received).count() < input_timeout_sec_);
  }
  std::chrono::steady_clock::time_point rfid_received;
  if (!bb->get("referee_rfidStatus_received", rfid_received) ||
      std::chrono::duration<double>(now - rfid_received).count() >= input_timeout_sec_) {
    bb->set("rfid_supply", false);
    bb->set("rfid_center", false);
    bb->set("referee_rfidStatus", rm_decision_interfaces::msg::RfidStatus{});
    int hp = 0, max_hp = 0;
    const bool full_hp = bb->get("hp", hp) && bb->get("max_hp", max_hp) && max_hp > 0 && hp >= max_hp;
    bb->set("supply_exit_allowed", full_hp);
  }
}

}  // namespace srm27_behavior
