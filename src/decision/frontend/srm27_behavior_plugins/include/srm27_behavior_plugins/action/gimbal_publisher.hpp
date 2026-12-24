// Copyright 2026 SRM. Licensed under the Apache License, Version 2.0.

#ifndef SRM27_BEHAVIOR_PLUGINS__ACTION__GIMBAL_PUBLISHER_HPP_
#define SRM27_BEHAVIOR_PLUGINS__ACTION__GIMBAL_PUBLISHER_HPP_

#include <chrono>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_decision_interfaces/msg/gimbal_cmd.hpp"

namespace srm27_behavior
{

// Refresh commands while the action runs and revoke them on completion or halt.
class GimbalPublisher : public BT::StatefulActionNode
{
public:
  using Message = rm_decision_interfaces::msg::GimbalCmd;
  GimbalPublisher(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : BT::StatefulActionNode(name, config), node_(params.nh), default_topic_(params.default_port_value)
  {}

  BT::NodeStatus onStart() override
  {
    auto topic = getInput<std::string>("topic_name");
    const auto duration = getInput<std::chrono::milliseconds>("duration");
    if (!topic || topic.value().empty() || !duration || duration.value().count() <= 0) {
      return BT::NodeStatus::FAILURE;
    }
    const auto name = topic.value() == "__default__placeholder__" ? default_topic_ : topic.value();
    if (name.empty()) {return BT::NodeStatus::FAILURE;}
    publisher_ = node_->create_publisher<Message>(name, 10);
    duration_ = duration.value();
    started_ = node_->now();
    return publishCommand();
  }

  BT::NodeStatus onRunning() override
  {
    if (node_->now() - started_ >= rclcpp::Duration(duration_)) {
      publishStop();
      return BT::NodeStatus::SUCCESS;
    }
    return publishCommand();
  }

  void onHalted() override {publishStop();}

protected:
  virtual bool setMessage(Message & message) = 0;
  std::shared_ptr<rclcpp::Node> node_;

private:
  BT::NodeStatus publishCommand()
  {
    Message message;
    if (!setMessage(message)) {
      publishStop();
      return BT::NodeStatus::FAILURE;
    }
    publisher_->publish(message);
    return BT::NodeStatus::RUNNING;
  }

  void publishStop()
  {
    if (!publisher_) {return;}
    Message message;
    message.header.stamp = node_->now();
    message.yaw_type = Message::VELOCITY;
    message.pitch_type = Message::VELOCITY;
    // Zero velocity revokes the request without requiring angle bounds.
    publisher_->publish(message);
  }

  rclcpp::Publisher<Message>::SharedPtr publisher_;
  std::chrono::milliseconds duration_{0};
  rclcpp::Time started_;
  std::string default_topic_;
};

}  // namespace srm27_behavior

#endif  // SRM27_BEHAVIOR_PLUGINS__ACTION__GIMBAL_PUBLISHER_HPP_
