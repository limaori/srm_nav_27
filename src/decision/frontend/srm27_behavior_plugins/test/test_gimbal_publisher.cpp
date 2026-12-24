// Copyright 2026 SRM. Licensed under the Apache License, Version 2.0.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "srm27_behavior_plugins/action/pub_gimbal_absolute.hpp"
#include "srm27_behavior_plugins/action/pub_gimbal_velocity.hpp"

using namespace std::chrono_literals;
using Message = rm_decision_interfaces::msg::GimbalCmd;

class GimbalPublisherTest : public ::testing::Test
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}

  void checkPublisher(const std::string & action, bool halt)
  {
    auto node = std::make_shared<rclcpp::Node>("gimbal_publisher_test");
    std::vector<Message> messages;
    auto subscription = node->create_subscription<Message>(
      "gimbal_test", 10, [&](Message::SharedPtr msg) {messages.push_back(*msg);});
    BT::RosNodeParams params;
    params.nh = node;
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<srm27_behavior::PublishGimbalVelocity>("Velocity", params);
    factory.registerNodeType<srm27_behavior::PublishGimbalAbsolute>("Absolute", params);
    auto tree = factory.createTreeFromText(
      "<root BTCPP_format=\"4\"><BehaviorTree ID=\"Test\"><" + action +
      " topic_name=\"gimbal_test\" duration=\"300\" " +
      (action == "Velocity" ? "gimbal_vel_yaw=\"1.5\"" :
      "gimbal_yaw=\"-1.0\" gimbal_pitch=\"0.0\"") +
      "/></BehaviorTree></root>");
    ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
    const auto deadline = std::chrono::steady_clock::now() + 250ms;
    while (std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(20ms);
      ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
      rclcpp::spin_some(node);
    }
    ASSERT_GE(messages.size(), 3u);
    if (halt) {
      tree.haltTree();
    } else {
      std::this_thread::sleep_for(80ms);
      EXPECT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::SUCCESS);
    }
    for (int i = 0; i < 5; ++i) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_FALSE(messages.empty());
    EXPECT_EQ(messages.back().yaw_type, Message::VELOCITY);
    EXPECT_FLOAT_EQ(messages.back().velocity.yaw, 0.0f);
    EXPECT_FLOAT_EQ(messages.back().velocity.pitch, 0.0f);
  }
};

TEST_F(GimbalPublisherTest, VelocityRefreshesAndStopsOnCompletion)
{
  checkPublisher("Velocity", false);
}

TEST_F(GimbalPublisherTest, AbsoluteRefreshesAndStopsOnHalt)
{
  checkPublisher("Absolute", true);
}
