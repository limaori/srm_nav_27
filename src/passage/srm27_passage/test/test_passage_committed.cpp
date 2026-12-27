// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace
{

geometry_msgs::msg::PoseStamped makePose(double x, double y)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.w = 1.0;
  return pose;
}

TEST(PassageCommitted, PreservesTheCurrentPathAndPermitsPreemption)
{
  using namespace std::chrono_literals;
  auto node = std::make_shared<rclcpp::Node>("test_passage_commit");
  auto pub = node->create_publisher<std_msgs::msg::Header>("passage/commit", 1);
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin("libsrm27_passage_bt_nodes.so");
  auto board = BT::Blackboard::create();
  board->set("node", node);
  auto goal = makePose(1.0, 2.0);
  nav_msgs::msg::Path path;
  board->set("goal", goal);
  board->set("path", path);
  auto tree = factory.createTreeFromText(
    "<root BTCPP_format=\"3\"><BehaviorTree ID=\"MainTree\">"
    "<PassageCommitted goal=\"{goal}\" path=\"{path}\"/>"
    "</BehaviorTree></root>", board);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  for (int i = 0; i < 100 && pub->get_subscription_count() == 0; ++i) {
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_EQ(pub->get_subscription_count(), 1u);
  const auto check = [&](const std::string & frame, BT::NodeStatus expected) {
      std_msgs::msg::Header message;
      message.stamp = node->now();
      message.frame_id = frame;
      pub->publish(message);
      for (int i = 0; i < 30; ++i) {
        if (tree.tickRoot() == expected) {return;}
        std::this_thread::sleep_for(5ms);
      }
      EXPECT_EQ(tree.tickRoot(), expected);
    };
  check("map", BT::NodeStatus::FAILURE);
  path.poses.push_back(goal);
  path.header.stamp = node->now();
  board->set("path", path);
  check("map", BT::NodeStatus::SUCCESS);
  goal.pose.position.x += 1.0;
  board->set("goal", goal);
  check("map", BT::NodeStatus::FAILURE);
  path.poses.back() = goal;
  path.header.stamp = node->now();
  board->set("path", path);
  check("map", BT::NodeStatus::SUCCESS);
  check("", BT::NodeStatus::FAILURE);
  check("map", BT::NodeStatus::SUCCESS);
  std::this_thread::sleep_for(360ms);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST(PassageCommitted, SimulationHoldDefersOnlyTheCurrentPathAndExpires)
{
  using namespace std::chrono_literals;
  auto node = std::make_shared<rclcpp::Node>(
    "test_replan_hold", rclcpp::NodeOptions().parameter_overrides(
      {rclcpp::Parameter("use_sim_time", true)}));
  ASSERT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(), 5000000000LL), RCL_RET_OK);
  auto pub = node->create_publisher<std_msgs::msg::Header>("localization/replan_hold", 1);
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin("libsrm27_passage_bt_nodes.so");
  auto board = BT::Blackboard::create();
  board->set("node", node);
  auto goal = makePose(3.0, 4.0);
  board->set("goal", goal);
  nav_msgs::msg::Path path;
  board->set("path", path);
  auto tree = factory.createTreeFromText(
    R"(<root BTCPP_format="3"><BehaviorTree ID="MainTree">)"
    R"(<PassageCommitted goal="{goal}" path="{path}"/>)"
    R"(</BehaviorTree></root>)", board);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  for (int i = 0; i < 100 && pub->get_subscription_count() == 0; ++i) {
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_EQ(pub->get_subscription_count(), 1u);
  path.poses.push_back(goal);
  path.header.stamp = node->now();
  board->set("path", path);
  std_msgs::msg::Header lease;
  lease.stamp = node->now();
  lease.frame_id = "map";
  pub->publish(lease);
  for (int i = 0; i < 30 && tree.tickRoot() != BT::NodeStatus::SUCCESS; ++i) {
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  goal.pose.position.y += 1.0;
  board->set("goal", goal);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  path.header.stamp.nanosec += 1;
  board->set("path", path);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  ASSERT_EQ(rcl_set_ros_time_override(node->get_clock()->get_clock_handle(), 5260000000LL), RCL_RET_OK);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
