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

#include "srm27_behavior/srm27_behavior_client.hpp"

#include <algorithm>

#include "rclcpp/logging.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;

namespace srm27_behavior
{

SentryBehaviorClient::SentryBehaviorClient(const rclcpp::NodeOptions & options)
: Node("sentry_behavior_client", options)
{
  declare_parameter<std::string>("target_tree", "rmul_2027");
  get_parameter("target_tree", target_tree_);

  action_client_ = rclcpp_action::create_client<BTExecuteTree>(this, "srm27_behavior");

  startup_deadline_ = std::chrono::steady_clock::now() + 10s;
  timer_ = create_wall_timer(250ms, std::bind(&SentryBehaviorClient::sendGoal, this));
  status_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
    "srm27_behavior/_action/status", rclcpp::QoS(1).transient_local(),
    [this](const action_msgs::msg::GoalStatusArray & msg) {
      using Status = action_msgs::msg::GoalStatus;
      if (std::any_of(msg.status_list.begin(), msg.status_list.end(), [this](const auto & status) {
          const bool active = status.status == Status::STATUS_ACCEPTED ||
            status.status == Status::STATUS_EXECUTING || status.status == Status::STATUS_CANCELING;
          return active || (startup_attempts_ > 0 &&
                 rclcpp::Time(status.goal_info.stamp).nanoseconds() >= startup_stamp_ns_);
        }))
      {
        timer_->cancel();  // A status confirms delivery even if the goal response was lost.
      }
    });
}

void SentryBehaviorClient::sendGoal()
{
  using namespace std::placeholders;
  const auto now = std::chrono::steady_clock::now();
  if (startup_goal_.valid() && startup_goal_.wait_for(0s) == std::future_status::ready) {
    if (!startup_goal_.get()) {
      RCLCPP_ERROR(get_logger(), "The server rejected the behavior tree goal");
    }
    timer_->cancel();
    return;
  }
  if (startup_goal_.valid() && now < startup_deadline_) {
    return;
  }
  if (startup_attempts_ >= 3 || (!action_client_->action_server_is_ready() && now >= startup_deadline_)) {
    RCLCPP_ERROR(get_logger(), "No startup response from the behavior tree action server");
    timer_->cancel();
    return;
  }
  if (!action_client_->action_server_is_ready()) {
    return;
  }

  auto goal_msg = BTExecuteTree::Goal();
  goal_msg.target_tree = target_tree_;

  RCLCPP_INFO(get_logger(), "Sending goal to execute Behavior Tree: %s", target_tree_.c_str());

  auto options = rclcpp_action::Client<BTExecuteTree>::SendGoalOptions();
  options.feedback_callback = std::bind(&SentryBehaviorClient::feedbackCallback, this, _1, _2);
  options.result_callback = std::bind(&SentryBehaviorClient::resultCallback, this, _1);

  if (startup_attempts_ == 0) {
    startup_stamp_ns_ = this->now().nanoseconds();
  }
  startup_goal_ = action_client_->async_send_goal(goal_msg, options);
  ++startup_attempts_;
  startup_deadline_ = now + 2s;
}

void SentryBehaviorClient::resultCallback(
  const rclcpp_action::ClientGoalHandle<BTExecuteTree>::WrappedResult & result)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(get_logger(), "Goal succeeded: %s", result.result->return_message.c_str());
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_WARN(get_logger(), "Goal was canceled.");
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_ERROR(get_logger(), "Goal failed: %s", result.result->return_message.c_str());
      break;
    case rclcpp_action::ResultCode::UNKNOWN:
      break;
  }
  // A cancel or failure must remain stopped until an explicit restart.
}

void SentryBehaviorClient::feedbackCallback(
  rclcpp_action::ClientGoalHandle<BTExecuteTree>::SharedPtr /*goal_handle*/,
  const std::shared_ptr<const BTExecuteTree::Feedback> feedback)
{
  RCLCPP_INFO(get_logger(), "Received feedback: %s", feedback->message.c_str());
}

}  // namespace srm27_behavior

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(srm27_behavior::SentryBehaviorClient)
