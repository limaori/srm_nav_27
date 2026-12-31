// Copyright 2026 SRM
//
// 按 Nav2 的插件契约加载规划器，再用真实 ROS 请求检查首条轨迹。

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_loader.hpp"
#include "nav2_core/global_planner.hpp"
#include "srm27_minco_interfaces/msg/minco_path_request.hpp"
#include "srm27_minco_interfaces/msg/minco_trajectory.hpp"
#include "../src/motion_change.hpp"

TEST(MincoPlannerPluginlib, LoadsByClassName)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
    "nav2_core", "nav2_core::GlobalPlanner");
  std::shared_ptr<nav2_core::GlobalPlanner> planner;
  ASSERT_NO_THROW(planner = loader.createSharedInstance("srm27_minco_planner::MincoPlanner"));
  EXPECT_NE(planner, nullptr);
}

TEST(MincoPlannerPluginlib, PublishesNewVersionBeforePeriodicTick)
{
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  using srm27_minco_interfaces::msg::MincoPathRequest;
  using srm27_minco_interfaces::msg::MincoTrajectory;

  rclcpp::init(0, nullptr);
  const auto shutdown = std::shared_ptr<void>(nullptr, [](void *) {rclcpp::shutdown();});
  rclcpp::NodeOptions parent_options;
  parent_options.parameter_overrides({
    rclcpp::Parameter("Grid.opt_frequency", 1.0),
    rclcpp::Parameter("Grid.state_timeout", 2.0),
    rclcpp::Parameter("Grid.follow_path_topic", "test_follow_path")});
  auto parent = std::make_shared<rclcpp_lifecycle::LifecycleNode>("planner_fixture", parent_options);
  rclcpp::NodeOptions map_options;
  map_options.parameter_overrides({
    rclcpp::Parameter("plugins", std::vector<std::string>{}),
    rclcpp::Parameter("global_frame", "map"), rclcpp::Parameter("robot_base_frame", "base_link"),
    rclcpp::Parameter("track_unknown_space", false),
    rclcpp::Parameter("origin_x", -2.0), rclcpp::Parameter("origin_y", -2.0),
    rclcpp::Parameter("width", 10), rclcpp::Parameter("height", 10)});
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>(map_options);
  ASSERT_EQ(map->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  auto tf = std::make_shared<tf2_ros::Buffer>(parent->get_clock());
  geometry_msgs::msg::TransformStamped link;
  // b985: 里程计仍在更新，但车体 TF 卡在弯前。静态地图修正包含非零平移和旋转。
  link.header.frame_id = "odom";
  link.header.stamp = parent->now() - rclcpp::Duration::from_seconds(3.0);
  link.child_frame_id = "base_link";
  link.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf->setTransform(link, "fixture"));
  link.header.frame_id = "map";
  link.header.stamp = builtin_interfaces::msg::Time{};
  link.child_frame_id = "odom";
  link.transform.translation.x = 0.1;
  link.transform.rotation.z = 0.7071067811865476;
  link.transform.rotation.w = 0.7071067811865476;
  ASSERT_TRUE(tf->setTransform(link, "fixture", true));

  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  auto planner = loader.createSharedInstance("srm27_minco_planner::MincoPlanner");
  planner->configure(parent, "Grid", tf, map);
  auto peer = std::make_shared<rclcpp::Node>("planner_peer");
  auto odom = peer->create_publisher<nav_msgs::msg::Odometry>("odometry", 10);
  auto request_pub = peer->create_publisher<MincoPathRequest>("test_follow_path", 1);
  std::uint64_t received = 0;
  MincoTrajectory trajectory;
  auto result = peer->create_subscription<MincoTrajectory>(
    "planning/minco_trajectory", 1,
    [&received, &trajectory](const MincoTrajectory & msg) {
      if (msg.goal_epoch == 1 && !msg.piece_durations.empty()) {
        received = msg.path_version;
        trajectory = msg;
      }
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(parent->get_node_base_interface());
  executor.add_node(peer);
  planner->activate();
  nav_msgs::msg::Odometry pose;
  pose.header.frame_id = "odom";
  pose.child_frame_id = "base_link";
  pose.pose.pose.orientation.w = 1.0;
  pose.pose.pose.position.y = -0.30;
  const auto spin_until = [&](Clock::time_point end, const auto & condition) {
      while (!condition() && Clock::now() < end) {
        pose.header.stamp = peer->now() - rclcpp::Duration::from_seconds(0.10);
        odom->publish(pose);
        executor.spin_some();
        std::this_thread::sleep_for(5ms);
      }
      return condition();
    };
  ASSERT_TRUE(spin_until(Clock::now() + 2s, [&] {
      return request_pub->get_subscription_count() && result->get_publisher_count();
    }));

  MincoPathRequest request;
  request.goal_epoch = 1;
  request.max_linear_speed = 1.0;
  request.max_linear_accel = 2.0;
  request.path.header.frame_id = "map";
  geometry_msgs::msg::PoseStamped waypoint;
  waypoint.header.frame_id = "map";
  waypoint.pose.orientation.w = 1.0;
  for (double x : {0., 1., 2., 3.}) {
    waypoint.pose.position.x = x;
    request.path.poses.push_back(waypoint);
  }
  request.path_version = 1;
  request_pub->publish(request);
  ASSERT_TRUE(spin_until(Clock::now() + 2s, [&] {return received == 1;}));
  ASSERT_FALSE(trajectory.y.empty());
  EXPECT_NEAR(trajectory.y.front(), -0.30, 1.0e-6);
  EXPECT_NEAR(trajectory.y.back(), -2.90, 1.0e-6);
  EXPECT_GE((peer->now() - rclcpp::Time(trajectory.header.stamp)).seconds(), 0.099);
  request.path_version = 2;
  request.path.poses.back().pose.position.y = 0.1;
  const auto updated = Clock::now();
  request_pub->publish(request);
  const bool woke_on_request = spin_until(updated + 350ms, [&] {return received == 2;});
  const bool completed = woke_on_request || spin_until(updated + 1500ms, [&] {return received == 2;});
  RecordProperty("updated_path_latency_ms",
    static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - updated).count()));
  EXPECT_TRUE(completed);
  EXPECT_TRUE(woke_on_request);
  // 子坐标系不匹配时不可用传感器位置冒充车体，也不能接受停更的车体 TF。
  pose.child_frame_id = "lidar";
  spin_until(Clock::now() + 50ms, [] {return false;});
  request.path_version = 3;
  request_pub->publish(request);
  EXPECT_FALSE(spin_until(Clock::now() + 150ms, [&] {return received == 3;}));
  pose.child_frame_id = "base_link";
  spin_until(Clock::now() + 50ms, [] {return false;});
  request.path_version = 4;
  request_pub->publish(request);
  EXPECT_TRUE(spin_until(Clock::now() + 500ms, [&] {return received == 4;}));

  // 18:06:17 实车回归。当前分支在下方，后面一圈的回程正好穿过车体位置。
  // 只能沿当前分支向 map +X 走，不能投影到最后一段向 map -Y 抄近路。
  request.path.poses.clear();
  for (const auto & xy : std::vector<std::pair<double, double>>{
      {0.4, -0.2}, {3.0, -0.2}, {3.0, 0.2}, {0.4, 0.2}, {0.4, -2.0}})
  {
    waypoint.pose.position.x = xy.first;
    waypoint.pose.position.y = xy.second;
    request.path.poses.push_back(waypoint);
  }
  request.path_version = 5;
  request_pub->publish(request);
  ASSERT_TRUE(spin_until(Clock::now() + 1500ms, [&] {return received == 5;}));
  ASSERT_FALSE(trajectory.y.empty());
  EXPECT_LT(trajectory.y.back(), -1.5);  // map +X is odom -Y under the fixture transform.
  EXPECT_EQ(trajectory.terminal_reason, "planning_horizon");
  planner->deactivate();
  planner->cleanup();
}

TEST(MincoPlannerPluginlib, TimelyNearbyTurnInterruptsPeriodicPlanning)
{
  srm27_minco_interfaces::msg::VelocityField before;
  before.epoch = 3;
  before.header.stamp.sec = 2;
  before.header.frame_id = "odom";
  auto & target = before.obstacles.emplace_back();
  target.id = 7;
  target.x = 1.8;
  target.vx = -2.;
  target.radius = 0.275;
  target.confidence = 0.9;
  auto now = before;
  now.header.stamp.nanosec = 50000000;
  auto & changed = now.obstacles.front();
  const auto trigger = [&]() {
    return srm27_minco_planner::motionChanged(before, now, 0., 0., 3.);
  };
  changed.x = 1.7;
  EXPECT_FALSE(trigger());
  changed.vx = -1.86;
  EXPECT_FALSE(trigger());
  changed.vx = 1.5;
  EXPECT_TRUE(trigger());
  changed.age = 0.05;
  EXPECT_FALSE(trigger());
  changed.age = 0.;
  changed.x = 4.0;
  EXPECT_FALSE(trigger());
  changed.x = 1.7;
  changed.confidence = 0.33;
  EXPECT_FALSE(trigger());
  changed.confidence = 0.9;
  changed.vx = -2.;
  changed.id = 8;
  EXPECT_TRUE(trigger());
  now.epoch++;
  EXPECT_FALSE(trigger());
  now.epoch = before.epoch;
  now.header.stamp.sec++;
  EXPECT_FALSE(trigger());
  now.header.stamp = before.header.stamp;
  EXPECT_FALSE(trigger());
}
