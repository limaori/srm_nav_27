// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace srm27_passage
{

// 控制器每周期续约。动作取消、失活或停止发布时，行为树自行恢复全局规划。
class PassageCommitted : public BT::ConditionNode
{
public:
  PassageCommitted(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    sub_ = node_->create_subscription<std_msgs::msg::Header>(
      "passage/commit", 1,
      [this](std_msgs::msg::Header::ConstSharedPtr msg) {
        committed_ = !msg->frame_id.empty();
        last_renewal_ = std::chrono::steady_clock::now();
      },
      options);
    // 仿真中的定位停车仅暂缓同一目标的周期重规划，避免用失信起点
    // 耗尽 BT 重试次数。该信号不锁存过洞，也不屏蔽后端先验观测。
    if (node_->get_parameter("use_sim_time").as_bool()) {
      hold_sub_ = node_->create_subscription<std_msgs::msg::Header>(
        "localization/replan_hold", 1,
        [this](std_msgs::msg::Header::ConstSharedPtr msg) {hold_stamp_ = msg->stamp;},
        options);
    }
    executor_.add_callback_group(group_, node_->get_node_base_interface());
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals"),
      BT::InputPort<nav_msgs::msg::Path>("path")};
  }

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    const auto age = std::chrono::steady_clock::now() - last_renewal_;
    const auto path = getInput<nav_msgs::msg::Path>("path");
    std::vector<geometry_msgs::msg::PoseStamped> request;
    if (const auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal")) {
      request.push_back(*goal);
    } else if (const auto goals = getInput<std::vector<geometry_msgs::msg::PoseStamped>>("goals")) {
      request = *goals;
    }
    if (path && request != request_) {
      // 抢占后的旧授权允许车体守住通道，但不能阻塞新目标的第一条路径。
      previous_path_stamp_ = path->header.stamp;
    }
    request_ = std::move(request);
    if (config().input_ports.count("path") && (!path || path->poses.empty())) {
      return BT::NodeStatus::FAILURE;
    }
    const bool waiting_for_new_path = path && path->header.stamp == previous_path_stamp_;
    const auto now = node_->now();
    const double hold_age =
      (now - rclcpp::Time(hold_stamp_, now.get_clock_type())).seconds();
    const bool held = hold_sub_ && path && rclcpp::Time(hold_stamp_).nanoseconds() > 0 &&
      hold_age >= 0.0 && hold_age < 0.25;
    const bool passage = committed_ && age < std::chrono::milliseconds(350);
    return (passage || held) && !waiting_for_new_path
             ? BT::NodeStatus::SUCCESS
             : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr hold_sub_;
  builtin_interfaces::msg::Time hold_stamp_;
  bool committed_{false};
  builtin_interfaces::msg::Time previous_path_stamp_;
  std::vector<geometry_msgs::msg::PoseStamped> request_;
  std::chrono::steady_clock::time_point last_renewal_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

}  // namespace srm27_passage

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<srm27_passage::PassageCommitted>("PassageCommitted");
}
