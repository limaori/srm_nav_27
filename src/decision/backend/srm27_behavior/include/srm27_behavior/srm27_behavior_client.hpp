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

#ifndef SRM27_BEHAVIOR__SRM27_BEHAVIOR_CLIENT_HPP_
#define SRM27_BEHAVIOR__SRM27_BEHAVIOR_CLIENT_HPP_

#include <chrono>
#include <future>
#include <memory>
#include <string>

#include "action_msgs/msg/goal_status_array.hpp"
#include "btcpp_ros2_interfaces/action/execute_tree.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/client.hpp"

namespace srm27_behavior
{

class SentryBehaviorClient : public rclcpp::Node
{
public:
  using BTExecuteTree = btcpp_ros2_interfaces::action::ExecuteTree;
  using GoalHandleBTExecuateTree = rclcpp_action::ClientGoalHandle<BTExecuteTree>;

  explicit SentryBehaviorClient(const rclcpp::NodeOptions & options);

private:
  void sendGoal();
  void resultCallback(const GoalHandleBTExecuateTree::WrappedResult & result);
  void feedbackCallback(
    GoalHandleBTExecuateTree::SharedPtr goal_handle,
    const std::shared_ptr<const BTExecuteTree::Feedback> feedback);

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_action::Client<BTExecuteTree>::SharedPtr action_client_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr status_sub_;
  std::shared_future<GoalHandleBTExecuateTree::SharedPtr> startup_goal_;
  std::chrono::steady_clock::time_point startup_deadline_;
  int64_t startup_stamp_ns_{0};
  int startup_attempts_{0};
  std::string target_tree_;
};

}  // namespace srm27_behavior

#endif  // SRM27_BEHAVIOR__SRM27_BEHAVIOR_CLIENT_HPP_
