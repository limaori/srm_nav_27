// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <Eigen/Core>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "srm27_minco_interfaces/msg/passage_command.hpp"
#include "srm27_minco_interfaces/msg/passage_heading.hpp"
#include "srm27_minco_interfaces/msg/passage_heading_feedback.hpp"
#include "srm27_minco_interfaces/msg/passage_state.hpp"
#include "srm27_passage/passage.hpp"
#include "srm27_passage/passage_preview.hpp"
#include "srm27_passage/passage_progress.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "tf2_ros/buffer.h"

namespace srm27_passage
{

// 独立过洞执行器：封装两档分级预告、梁前门控、侧壁配准对中、足迹扫掠、下位机对齐/云台压低确认，
// 以及面向决策层的状态公开与受控中断/退洞控制。可被任意 Nav2 控制器以组合方式持有。
class PassageExecutor
{
public:
  struct StepInput
  {
    Eigen::Vector2d velocity{Eigen::Vector2d::Zero()};
    double state_yaw{0.0};
    double reaction_time{0.1};
    double brake_deceleration{3.0};
    double max_linear_speed{1.0};
    double max_linear_accel{2.0};
    double effective_speed_limit{1.0};
    double effective_accel_limit{2.0};
    double prediction_dt{0.02};
    std::string planning_frame{"odom"};
    std::string command_frame{"base_link"};
    bool recovering{false};
    bool has_previous_velocity{false};
    Eigen::Vector2d previous_velocity{Eigen::Vector2d::Zero()};
    double previous_control_stamp{-1.0};
    const nav_msgs::msg::Path * raw_path{nullptr};
    std::uint64_t path_version{0};
    std::function<Eigen::Vector2d(const Eigen::Vector2d &, double)> to_command_frame;
    std::function<geometry_msgs::msg::TwistStamped(const char *, double)> make_stop_command;
    std::function<void(const char *, double)> invalidate_trajectory;
    std::function<void()> request_external_plan;
  };

  struct StepOutput
  {
    geometry_msgs::msg::TwistStamped command;
    Eigen::Vector2d planning_velocity{Eigen::Vector2d::Zero()};
    bool has_planning_velocity{false};
    std::string owner;
    std::string stop_reason{"none"};
  };

  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & plugin_name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros);

  void activate();
  void deactivate(const rclcpp::Time & stamp);
  void cleanup();

  bool enabled() const {return !lanes_.empty();}
  bool locked() const {return locked_;}
  bool occupied() const {return occupied_;}
  PassagePhase phase() const {return progress_.phase();}

  // 过洞锁存期间忽略同一目标的周期刷新，避免打断状态机与轨迹延续。
  bool shouldIgnoreSameGoalPlan(
    const nav_msgs::msg::Path & incoming, const nav_msgs::msg::Path & current,
    const std::string & current_frame, double goal_tolerance) const;

  // 收到新目标时：洞外对齐阶段立即释放；洞内反方向新目标若未过中点则触发受控轴向退回。
  void onNewGoal(const nav_msgs::msg::Path & new_path, const rclcpp::Time & stamp);

  // 控制调用长时间中断（目标取消）且车不在梁下时释放锁存。
  void onControlGap(double call_gap, const rclcpp::Time & stamp);

  void onOdomReset() {registration_.reset();}

  // 只续约同一条已锁存路径。不得用冻结期间的 TF 更新位置、航向或发运动命令。
  void holdForLocalization(const rclcpp::Time & stamp)
  {
    if (locked_) {
      progress_.holdForLocalization(stamp.seconds());
      publishCommit(stamp, true);
    }
  }

  // 路径结束时若车体尚未离开保护区，释放路径锁存但保留低姿态和停旋。
  void release(const rclcpp::Time & stamp, std::optional<double> hold_yaw = std::nullopt);

  std::optional<StepOutput> step(
    const StepInput & input, const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);

private:
  using HeadingRequest = srm27_minco_interfaces::msg::PassageHeading;
  using HeadingFeedback = srm27_minco_interfaces::msg::PassageHeadingFeedback;
  using PassageStateMsg = srm27_minco_interfaces::msg::PassageState;
  using PassageCommandMsg = srm27_minco_interfaces::msg::PassageCommand;

  struct Registration
  {
    double live_center;
    double prior_center;
    bool single_wall;
    int observed_side;
    double heading_offset;
  };

  void publishCommit(const rclcpp::Time & stamp, bool committed);
  void publishHeading(
    const rclcpp::Time & stamp, double yaw, bool enabled, bool lower_gimbal, bool align_yaw);
  void publishOccupancy(const Passage & lane, const rclcpp::Time & stamp);
  void publishState(
    const rclcpp::Time & stamp, std::uint8_t phase_code, int lane_index, int direction,
    double target_yaw, double distance_to_entry, bool committed, bool under_beam,
    bool lower_gimbal_requested, bool chassis_ready, std::uint32_t blocked_lane = 0);
  bool isUnderAnyBeam(const Eigen::Vector2d & position, double clearance) const;

  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::vector<Passage> lanes_;
  std::vector<double> retry_at_;

  Eigen::Vector2d half_size_{0.30, 0.30};
  double costmap_period_{0.0};
  double static_half_width_{0.0};
  double corner_cut_{0.0};
  double lateral_offset_{0.0};
  double forward_yaw_{0.0};
  double approach_radius_{0.0};
  bool lower_gimbal_enabled_{true};

  uint64_t heading_id_{0};
  rclcpp_lifecycle::LifecyclePublisher<HeadingRequest>::SharedPtr heading_pub_;
  rclcpp::Subscription<HeadingFeedback>::SharedPtr heading_sub_;
  HeadingFeedback::ConstSharedPtr heading_feedback_;

  rclcpp_lifecycle::LifecyclePublisher<PassageStateMsg>::SharedPtr state_pub_;
  rclcpp::Subscription<PassageCommandMsg>::SharedPtr decision_cmd_sub_;
  PassageCommandMsg::ConstSharedPtr decision_cmd_;

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PolygonStamped>::SharedPtr
    occupancy_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::UInt32>::SharedPtr exclusion_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr commit_pub_;

  std::optional<PassagePreview> preview_;
  std::optional<PassageEgress> egress_;
  PassageProgress progress_;
  std::optional<Registration> registration_;
  bool locked_{false};
  bool occupied_{false};
  bool heading_active_{false};
  // 上一帧是否确实请求了通道航向。保姿回报不能放行进洞。
  bool rotation_authorized_{false};
  double heading_{0.0};
  double pose_stamp_{-1.0};
  double yaw_{0.0};
  double yaw_rate_{0.0};
  double last_state_pub_stamp_{-1.0};
  // Wall checks are safety-critical but do not need to rescan the same costmap
  // snapshot on every 50 Hz controller tick.
  double last_wall_scan_stamp_{-1.0};
  double passage_turn_radius_{0.0};
};

}  // namespace srm27_passage
