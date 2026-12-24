// Copyright 2026 SRM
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

#include <gtest/gtest.h>

#include <fstream>
#include <regex>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_msgs/msg/tf_message.hpp"

#include "srm27_nav_behavior_plugins/bt/remove_passed_goals_by_route.hpp"

using Pose = geometry_msgs::msg::PoseStamped;
using Goals = std::vector<Pose>;
using XY = std::vector<std::pair<double, double>>;

namespace
{

// 端口值必须与 nav2_bt/navigate_through_poses_route_aware.xml 保持一致
const char * kTreeXml = R"(
<root BTCPP_format="3">
  <BehaviorTree ID="MainTree">
    <RemovePassedGoalsByRoute input_goals="{goals}" output_goals="{goals_out}"
                              radius="0.70" keep_last="true"/>
  </BehaviorTree>
</root>
)";

// 任务用的 7 个航点(与 missions/227_1006_waypoint1.yaml 一致) —— 一个"八字":
// #1 -> #2 -> #3 -> #4 -> #5 -> #6 -> #7, 其中 #2 与 #5 在交叉处只差 0.44 m,
// 起点(#1)与终点(#7)也几乎贴在一起(车停在原点时: 离 #1 1.57 m、离 #7 0.77 m)。
// 这组坐标专门用来钉死"不许按路线弧长投影删点"这条规矩。
const XY kWaypoints = {
  {1.521, -0.401}, {1.752, -1.967}, {3.123, -1.643}, {2.457, -0.522},
  {1.478, -1.617}, {0.023, -1.555}, {-0.358, -0.678}};

// 判据本身的测试用一条简单直线路线(间距 1.2 m), 距离好算、边界清楚
const XY kLineRoute = {{2.0, 0.0}, {3.2, 0.0}, {4.4, 0.0}};

Pose makePose(double x, double y)
{
  Pose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.0;
  return p;
}

Goals makeGoals(const XY & pts, size_t from = 0, size_t to = SIZE_MAX)
{
  Goals goals;
  const size_t last = std::min(to, pts.size());
  for (size_t i = from; i < last; ++i) {
    goals.push_back(makePose(pts[i].first, pts[i].second));
  }
  return goals;
}

/// 测试夹具: 手工塞一个 map->base_link 的 TF, 不需要跑导航栈
class RemovePassedGoalsByRouteTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_remove_passed_goals");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());

    blackboard_ = BT::Blackboard::create();
    blackboard_->set("tf_buffer", tf_buffer_);
    blackboard_->set("node", node_);

    factory_.registerNodeType<srm27_nav_plugins::RemovePassedGoalsByRoute>(
      "RemovePassedGoalsByRoute");
    tree_ = factory_.createTreeFromText(kTreeXml, blackboard_);
  }

  void setRobot(double x, double y)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = node_->now();
    tf.header.frame_id = "map";
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.rotation.w = 1.0;
    tf_buffer_->setTransform(tf, "test");
  }

  std::vector<std::pair<double, double>> tick(const Goals & goals)
  {
    blackboard_->set("goals", goals);
    tree_.tickRoot();
    Goals out;
    blackboard_->get("goals_out", out);
    std::vector<std::pair<double, double>> result;
    for (const auto & g : out) {
      result.emplace_back(g.pose.position.x, g.pose.position.y);
    }
    return result;
  }

  /// 断言输出列表与某条路线的 [from, to) 段一模一样(顺序 + 坐标)
  void expectSame(const std::vector<std::pair<double, double>> & out, const XY & route,
    size_t from, size_t to)
  {
    ASSERT_EQ(out.size(), to - from);
    for (size_t i = from; i < to; ++i) {
      EXPECT_NEAR(out[i - from].first, route[i].first, 1e-6) << "第 " << i << " 个点";
      EXPECT_NEAR(out[i - from].second, route[i].second, 1e-6) << "第 " << i << " 个点";
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  BT::Blackboard::Ptr blackboard_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
};

TEST_F(RemovePassedGoalsByRouteTest, SlalomProgressBetweenGlobalPlans)
{
  // b985: 两次规划之间车已通过三个点，不能只在 0.2 Hz 下检查队首。
  factory_.registerFromPlugin("libnav2_pipeline_sequence_bt_node.so");
  factory_.registerFromPlugin("libnav2_rate_controller_bt_node.so");
  int plans = 0;
  factory_.registerSimpleAction("Plan", [&plans](BT::TreeNode &) {
      ++plans;
      return BT::NodeStatus::SUCCESS;
    });
  auto pipeline = factory_.createTreeFromText(R"(
    <root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree">
      <PipelineSequence>
        <RemovePassedGoalsByRoute input_goals="{goals}" output_goals="{goals}"
                                  route_request="{route_request}"/>
        <RateController hz="0.2"><Plan/></RateController>
        <KeepRunningUntilFailure><AlwaysSuccess/></KeepRunningUntilFailure>
      </PipelineSequence>
    </BehaviorTree></root>)", blackboard_);
  const XY route = {{8.02, 1.39}, {8.68, 2.02}, {8.00, 2.60}, {2.03, 2.39},
    {1.36, 3.00}, {2.01, 3.62}, {8.02, 3.40}, {8.66, 3.98}, {8.00, 4.64},
    {2.02, 4.43}, {1.39, 4.98}, {2.00, 5.62}, {8.01, 5.54}};
  blackboard_->set("goals", makeGoals(route));
  const auto advance = [&](double x, double y) {
      setRobot(x, y);
      EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
    };
  advance(2.23, 1.64);
  for (const auto & point : XY{{8.11, 1.30}, {8.68, 2.08}, {8.00, 2.75}, {3.93, 2.34}}) {
    advance(point.first, point.second);
  }
  EXPECT_EQ(blackboard_->get<Goals>("goals"), makeGoals(route, 3));
  for (const auto & point : XY{{2.13, 2.26}, {1.27, 3.12}, {2.10, 3.72}, {7.00, 3.22}}) {
    advance(point.first, point.second);
  }
  EXPECT_EQ(blackboard_->get<Goals>("goals"), makeGoals(route, 6));
  for (const auto & point : XY{{8.10, 3.25}, {8.74, 4.00}, {8.04, 4.79}, {3.48, 4.21}}) {
    advance(point.first, point.second);
  }
  EXPECT_EQ(blackboard_->get<Goals>("goals"), makeGoals(route, 9));
  EXPECT_EQ(blackboard_->get<Goals>("route_request"), makeGoals(route));
  EXPECT_EQ(plans, 1);
  blackboard_->set("goals", makeGoals(kLineRoute));
  advance(0.0, 0.0);
  EXPECT_EQ(blackboard_->get<Goals>("route_request"), makeGoals(kLineRoute));
}

// ============================================================================
// 严格半径判据(直线路线 (2,0)-(3.2,0)-(4.4,0))
// ============================================================================

// 车站在 (2.8, 0.512)，离队首 A(2,0) 0.95 m，未进入 0.70 m 到达半径。
// 离下一个点 B(3.2,0) 0.65 m 更近，仍然不能删除未进入到达半径的 A
TEST_F(RemovePassedGoalsByRouteTest, KeepsHeadAfterApproachingAndMovingOn)
{
  setRobot(2.8, 0.512);
  const auto out = tick(makeGoals(kLineRoute));        // [A, B, C]
  expectSame(out, kLineRoute, 0, 3);
}

// 车站在 (2.3, 0.8)，离 A 约 0.85 m，未进入到达半径，一个点都不删。
TEST_F(RemovePassedGoalsByRouteTest, KeepsHeadWhenNotMovingOn)
{
  setRobot(2.3, 0.8);
  const auto out = tick(makeGoals(kLineRoute));
  expectSame(out, kLineRoute, 0, 3);
}

// 离下一点更近也不能作为当前点已经到达的证据。
TEST_F(RemovePassedGoalsByRouteTest, KeepsHeadWhenNeverApproached)
{
  setRobot(2.8, 1.2);
  const auto out = tick(makeGoals(kLineRoute));
  expectSame(out, kLineRoute, 0, 3);
}

// 车贴着队首(0.2 m) → 半径判据命中
TEST_F(RemovePassedGoalsByRouteTest, DropsHeadWithinRadius)
{
  setRobot(2.0, 0.2);
  const auto out = tick(makeGoals(kLineRoute));
  ASSERT_EQ(out.size(), 2u);
  EXPECT_NEAR(out[0].first, kLineRoute[1].first, 1e-6);   // B
}

// 只能删连续前缀: 车就站在终点 C 上, 但队首 A 没到过 → A/B/C 一个都不许删
TEST_F(RemovePassedGoalsByRouteTest, NeverSkipsInteriorPoints)
{
  setRobot(kLineRoute[2].first, kLineRoute[2].second);
  const auto out = tick(makeGoals(kLineRoute));
  expectSame(out, kLineRoute, 0, 3);
}

// 没有 TF 时不能乱删(宁可留着, 也不能把没开过的点删掉)
TEST_F(RemovePassedGoalsByRouteTest, KeepsEverythingWithoutTf)
{
  const auto out = tick(makeGoals(kLineRoute));   // 从没 setRobot
  EXPECT_EQ(out.size(), 3u);
}

// A 到达后换到 [B, C]，车在 C 附近仍不能删除未到达的 B。
TEST_F(RemovePassedGoalsByRouteTest, EachHeadRequiresItsOwnArrival)
{
  setRobot(2.0, 0.2);                                   // 到过 A(半径内)
  (void)tick(makeGoals(kLineRoute));
  setRobot(4.2, 0.1);                                   // 车挪到 C 附近
  const auto out = tick(makeGoals(kLineRoute, 1, 3));   // 新列表 [B, C]
  expectSame(out, kLineRoute, 1, 3);
}

TEST_F(RemovePassedGoalsByRouteTest, CannotRememberNearMissAsArrival)
{
  setRobot(2.0, 0.7001);
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 0, 3);
  setRobot(3.2, 0.0);
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 0, 3);
}

TEST_F(RemovePassedGoalsByRouteTest, ArrivalBoundaryIsInclusive)
{
  setRobot(2.0, 0.70);
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 1, 3);
  setRobot(2.0, 0.7001);
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 1, 3);  // 已到达点永不复活
}

TEST_F(RemovePassedGoalsByRouteTest, ReachesHeadWithinSeventyCentimetres)
{
  setRobot(2.0, 0.65);
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 1, 3);
}

TEST_F(RemovePassedGoalsByRouteTest, ConsecutiveReachedPointsKeepFinalGoal)
{
  const XY route = {{2.0, 0.0}, {2.1, 0.0}, {2.15, 0.0}};
  setRobot(2.0, 0.0);
  expectSame(tick(makeGoals(route)), route, 2, 3);
}

TEST_F(RemovePassedGoalsByRouteTest, FinalSuccessRequiresAllIntermediateGoals)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin("libsrm27_remove_passed_goals_bt_node.so");
  auto check = factory.createTreeFromText(R"(
    <root><BehaviorTree ID="MainTree">
      <AllIntermediateGoalsReached goals="{goals}"/>
    </BehaviorTree></root>)", blackboard_);
  blackboard_->set("goals", makeGoals(kLineRoute));
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
  blackboard_->set("goals", makeGoals(kLineRoute, 2));
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
  blackboard_->set("goals", Goals{});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(RemovePassedGoalsByRouteTest, ReachedGoalCannotReturnAfterStaleWriteOrHalt)
{
  setRobot(2.0, 0.0);
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 1, 3);
  setRobot(4.4, 0.0);
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 1, 3);
  tree_.haltTree();
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 1, 3);
  // 后缀输入也不能替代当前点的到达证据。
  expectSame(tick(makeGoals(kLineRoute, 2)), kLineRoute, 1, 3);
}

TEST_F(RemovePassedGoalsByRouteTest, NewRequestTimestampStartsANewRoute)
{
  setRobot(2.0, 0.0);
  expectSame(tick(makeGoals(kLineRoute)), kLineRoute, 1, 3);
  auto next_request = makeGoals(kLineRoute);
  for (auto & pose : next_request) {pose.header.stamp.sec = 123;}
  setRobot(0.0, 0.0);
  expectSame(tick(next_request), kLineRoute, 0, 3);
}

TEST_F(RemovePassedGoalsByRouteTest, PublishesAuthoritativeProgressWithRequestIdentity)
{
  std::vector<nav_msgs::msg::Path> messages;
  auto sub = node_->create_subscription<nav_msgs::msg::Path>(
    "waypoint_progress", rclcpp::QoS(1).reliable().transient_local(),
    [&messages](nav_msgs::msg::Path::ConstSharedPtr msg) {messages.push_back(*msg);});
  auto request = makeGoals(kLineRoute);
  for (auto & goal : request) {goal.header.stamp.sec = 42;}
  setRobot(2.0, 0.0);
  (void)tick(request);
  for (int i = 0; i < 100 && messages.empty(); ++i) {
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_FALSE(messages.empty());
  EXPECT_EQ(messages.back().header.stamp.sec, 42);
  EXPECT_EQ(messages.back().poses, Goals(request.begin() + 1, request.end()));
}

TEST_F(RemovePassedGoalsByRouteTest, ExpiredPlanningResultCannotOverwriteActivePath)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin("libsrm27_remove_passed_goals_bt_node.so");
  auto commit = factory.createTreeFromText(R"(
    <root><BehaviorTree ID="Main">
      <CommitRoutePath goals="{goals}" planning_goals="{planning_goals}"
                       candidate="{candidate}" path="{active}"/>
    </BehaviorTree></root>)", blackboard_);
  nav_msgs::msg::Path active, candidate;
  active.poses = makeGoals(kLineRoute, 1);
  candidate.poses = makeGoals(kLineRoute);
  blackboard_->set("goals", makeGoals(kLineRoute, 1));
  blackboard_->set("planning_goals", makeGoals(kLineRoute));
  blackboard_->set("active", active);
  blackboard_->set("candidate", candidate);
  EXPECT_EQ(commit.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard_->get<nav_msgs::msg::Path>("active"), active);
  blackboard_->set("planning_goals", makeGoals(kLineRoute, 1));
  EXPECT_EQ(commit.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard_->get<nav_msgs::msg::Path>("active"), candidate);
}

// 用真实 PipelineSequence 验证过点重规划期间 FollowPath 不被 halt。
class ControlledRunningAction : public BT::StatefulActionNode
{
public:
  ControlledRunningAction(const std::string & name, const BT::NodeConfiguration & config,
    bool & done, int & ticks, int & halts)
  : BT::StatefulActionNode(name, config), done_(done), ticks_(ticks), halts_(halts) {}
  BT::NodeStatus onStart() override {return onRunning();}
  BT::NodeStatus onRunning() override
  {
    ++ticks_;
    return done_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }
  void onHalted() override {++halts_;}
private:
  bool & done_;
  int & ticks_;
  int & halts_;
};

TEST_F(RemovePassedGoalsByRouteTest, GoalProgressReplansImmediatelyWithoutStoppingFollower)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin("libsrm27_remove_passed_goals_bt_node.so");
  factory.registerFromPlugin("libnav2_pipeline_sequence_bt_node.so");
  bool plan_done = true, follow_done = false;
  int plans = 0, plan_halts = 0, follows = 0, follow_halts = 0;
  factory.registerBuilder<ControlledRunningAction>("Plan", [&](const auto & name, const auto & cfg) {
      return std::make_unique<ControlledRunningAction>(name, cfg, plan_done, plans, plan_halts);
    });
  factory.registerBuilder<ControlledRunningAction>("Follow", [&](const auto & name, const auto & cfg) {
      return std::make_unique<ControlledRunningAction>(name, cfg, follow_done, follows, follow_halts);
    });
  auto pipeline = factory.createTreeFromText(R"(
    <root><BehaviorTree ID="Main"><PipelineSequence>
      <ReplanOnGoalUpdate goals="{goals}" planning_goals="{planning_goals}" hz="0.02">
        <Plan/>
      </ReplanOnGoalUpdate>
      <Follow/>
    </PipelineSequence></BehaviorTree></root>)", blackboard_);
  blackboard_->set("goals", makeGoals(kLineRoute));
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(plans, 1);
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(plans, 1);  // 未过点时遵守 50 秒的限频
  plan_done = false;
  blackboard_->set("goals", makeGoals(kLineRoute, 1));
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(plans, 2);  // 刚到达就重规划，不等待 50 秒
  EXPECT_EQ(follows, 3);
  blackboard_->set("goals", makeGoals(kLineRoute, 2));
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(blackboard_->get<Goals>("planning_goals"), makeGoals(kLineRoute, 1));
  EXPECT_EQ(plan_halts, 0);  // 在途规划保持自己的请求快照
  plan_done = true;
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(blackboard_->get<Goals>("planning_goals"), makeGoals(kLineRoute, 2));
  EXPECT_EQ(follow_halts, 0);
}

TEST_F(RemovePassedGoalsByRouteTest, ExpiredFirstPlanCannotStartFollowerWithoutAPath)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin("libsrm27_remove_passed_goals_bt_node.so");
  factory.registerFromPlugin("libnav2_pipeline_sequence_bt_node.so");
  bool plan_done = false, follow_done = false;
  int plans = 0, plan_halts = 0, follows = 0, follow_halts = 0;
  factory.registerBuilder<ControlledRunningAction>("Plan", [&](const auto & name, const auto & cfg) {
      return std::make_unique<ControlledRunningAction>(name, cfg, plan_done, plans, plan_halts);
    });
  factory.registerBuilder<ControlledRunningAction>("Follow", [&](const auto & name, const auto & cfg) {
      return std::make_unique<ControlledRunningAction>(name, cfg, follow_done, follows, follow_halts);
    });
  auto pipeline = factory.createTreeFromText(R"(
    <root><BehaviorTree ID="Main"><PipelineSequence>
      <ReplanOnGoalUpdate goals="{goals}" planning_goals="{planning_goals}" hz="0.02">
        <Plan/>
      </ReplanOnGoalUpdate>
      <Follow/>
    </PipelineSequence></BehaviorTree></root>)", blackboard_);
  blackboard_->set("goals", makeGoals(kLineRoute));
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(follows, 0);
  blackboard_->set("goals", makeGoals(kLineRoute, 1));
  plan_done = true;
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(follows, 0);
  EXPECT_EQ(pipeline.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(blackboard_->get<Goals>("planning_goals"), makeGoals(kLineRoute, 1));
  EXPECT_EQ(follows, 1);
  EXPECT_EQ(follow_halts, 0);
}

// ============================================================================
// 回归: 2026-10-09 仿真里"八字跑不了 / 第一瓣被切掉"的真实场景
// ============================================================================

// 场景 1(第一次跑挂在这里): 车停在任务起点 (0,0) —— 离 #1 有 1.57 m, 离**终点 #7** 只有
// 0.77 m(八字的头和尾几乎贴在一起)。旧实现做"整条路线取最近点"的全局投影, 投影落到路线
// 末端(弧长 8.18 m = 全长), "车已经走过整条路线"成立 ⇒ 6 个途径点在 3.6 s 内被删光、
// 车 7 s 冲终点。现在必须一个点都不删。
TEST_F(RemovePassedGoalsByRouteTest, FigureEightStartKeepsAllGoals)
{
  setRobot(0.0, 0.0);
  const auto out = tick(makeGoals(kWaypoints));
  expectSame(out, kWaypoints, 0, 7);
}

// 场景 1b: 车停在 (0.43,-0.33) —— 实测那次任务的起点(离 #7 0.86 m、离 #1 1.09 m),
// 旧实现第一拍就把 #6(离车 1.29 m, 根本没到过)删掉了
TEST_F(RemovePassedGoalsByRouteTest, FigureEightNearStartKeepsAllGoals)
{
  setRobot(0.43, -0.33);
  const auto out = tick(makeGoals(kWaypoints));
  expectSame(out, kWaypoints, 0, 7);
}

// 场景 2: 车开到 #2 附近时, 与 #2 只差 0.44 m 的 #5(另一条分支)绝不能被当成"已通过"
// 删掉 —— 那样八字的第一瓣就被切掉了; 此刻 #1 也没到过(离 1.58 m), 同样要保留
TEST_F(RemovePassedGoalsByRouteTest, FigureEightCrossingKeepsLaterBranch)
{
  setRobot(kWaypoints[1].first, kWaypoints[1].second);   // 车正好在 #2 上
  const auto out = tick(makeGoals(kWaypoints));
  expectSame(out, kWaypoints, 0, 7);
}

// 场景 3(第二次跑挂在这里): 车抄近道从八字中间穿过去, 此时队首是 #3, 车离 #3 有 1.24 m
// (没到过), 而离路线 #3→#4 那一段的垂距只有 0.98 m。旧的"按弧长投影"版本因此把 #3 判成
// 已走过 ⇒ #3/#4 被删掉、车直线冲向终点, 第一瓣又没了。
// 队首离车 1.24 m，未进入到达半径，一个点都不能删。
TEST_F(RemovePassedGoalsByRouteTest, DoesNotDropHeadJustBecausePathIsNearTheRoute)
{
  setRobot(1.90, -1.50);
  const auto out = tick(makeGoals(kWaypoints, 2, 7));    // [#3,#4,#5,#6,#7]
  expectSame(out, kWaypoints, 2, 7);
}

// 场景 4: 任务跑到一半, 车在交叉处 #5 上, 列表头是 #3(没到过) → #3/#4 必须留着
TEST_F(RemovePassedGoalsByRouteTest, MidMissionCrossingKeepsUnvisitedHead)
{
  setRobot(kWaypoints[4].first, kWaypoints[4].second);   // 车在 #5 上
  const auto out = tick(makeGoals(kWaypoints, 2, 7));    // [#3,#4,#5,#6,#7]
  expectSame(out, kWaypoints, 2, 7);
}

// 终点永不删: 就算车站在终点上
TEST_F(RemovePassedGoalsByRouteTest, NeverDropsLastGoal)
{
  setRobot(kWaypoints[6].first, kWaypoints[6].second);
  const auto out = tick(makeGoals(kWaypoints));
  ASSERT_FALSE(out.empty());
  EXPECT_NEAR(out.back().first, kWaypoints[6].first, 1e-6);
  EXPECT_EQ(out.back().second, kWaypoints[6].second);
}

// 不存"谁已经通过"的持久记忆: 车贴着队首 #2 时, 同一串目标连判两拍都是"只删 #2"
// (nav2 的行为树里 input_goals 与 output_goals 是同一个 blackboard 变量, 列表只会变短;
//  没有持久记忆, "同一串点再来一轮"(loop)才不会被上一轮结果污染)
TEST_F(RemovePassedGoalsByRouteTest, TickingTwiceIsStable)
{
  setRobot(kWaypoints[1].first + 0.39, kWaypoints[1].second);
  const auto first = tick(makeGoals(kWaypoints, 1, 4));    // [#2,#3,#4]
  const auto second = tick(makeGoals(kWaypoints, 1, 4));
  ASSERT_EQ(first.size(), 2u);
  EXPECT_NEAR(first[0].first, kWaypoints[2].first, 1e-6);  // #2 被删, 队首变成 #3
  ASSERT_EQ(second.size(), 2u);
  EXPECT_NEAR(second[0].first, kWaypoints[2].first, 1e-6);
}

// 车站在 #2 上但队首是没到过的 #1 → 一个点都不能删(前缀规矩的八字版本:
// #2 与 #5 只差 0.44 m, 少了这条规矩就会把另一瓣的点当成"已到过")
TEST_F(RemovePassedGoalsByRouteTest, HeadNotVisitedBlocksEverythingBehindIt)
{
  setRobot(kWaypoints[1].first, kWaypoints[1].second);
  const auto out = tick(makeGoals(kWaypoints));
  expectSame(out, kWaypoints, 0, 7);
}

// ============================================================================
// The plugin package owns a minimal XML fixture so its test does not depend on bringup sources.
// ============================================================================
TEST(RemovePassedGoalsByRouteTreeTest, NodeUsedByRouteAwareTreeIsRegistered)
{
  BT::BehaviorTreeFactory factory;
  const std::vector<std::string> libs = {"srm27_remove_passed_goals_bt_node"};
  // 与 nav2 的 bt_navigator 一样: plugin_lib_names 里是逻辑名, 实际要拼成 lib<name>.so
  for (const auto & lib : libs) {
    const std::string file = "lib" + lib + ".so";
    try {
      factory.registerFromPlugin(file);
    } catch (const std::exception & ex) {
      FAIL() << "加载 BT 节点库失败: " << file << " -> " << ex.what();
    }
  }
  // 自研节点必须真的注册上了(没定义 BT_PLUGIN_EXPORT 时就会漏)
  EXPECT_NE(factory.manifests().count("RemovePassedGoalsByRoute"), 0u)
    << "srm27_remove_passed_goals_bt_node 没有注册 RemovePassedGoalsByRoute"
    << "(多半是编译时漏了 BT_PLUGIN_EXPORT)";

  std::ifstream file(SRM27_ROUTE_AWARE_BT_XML);
  ASSERT_TRUE(file.good()) << "打不开 " << SRM27_ROUTE_AWARE_BT_XML;
  const std::string xml((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  ASSERT_FALSE(xml.empty());

  EXPECT_NE(xml.find("<RemovePassedGoalsByRoute"), std::string::npos)
    << "fixture 必须包含 Nav2 route-aware 树使用的自研节点";

  // 端口名必须是节点真正提供的 —— 拼错端口不会报错, 只会静默用默认值
  for (const char * port : {"radius", "keep_last"}) {
    EXPECT_NE(xml.find(port), std::string::npos)
      << "route_aware 行为树里应当显式写出端口 " << port;
  }
  // 弧长投影那套端口已经废弃, 别再把它们加回来
  for (const char * gone : {"advance_window", "projection_max_dist", "corridor",
      "approach_radius", "route_margin"}) {
    EXPECT_EQ(xml.find(gone), std::string::npos)
      << "route_aware 行为树里不该再出现已废弃的端口 " << gone;
  }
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

TEST(RemovePassedGoalsByRouteTreeTest, DefersRecordedFourthPoleLoopOnlyOnce)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin("libsrm27_remove_passed_goals_bt_node.so");
  auto bb = BT::Blackboard::create();
  auto tree = factory.createTreeFromText(R"(
    <root main_tree_to_execute="Main"><BehaviorTree ID="Main">
      <KeepRouteOnDetour request="{request}" goals="{goals}"
                         candidate="{candidate}" active="{active}"/>
    </BehaviorTree></root>)", bb);
  auto path = [](XY points) {
      nav_msgs::msg::Path result;
      result.header.frame_id = "map";
      for (const auto & xy : points) {
        Pose pose;
        pose.header = result.header;
        pose.pose.position.x = xy.first;
        pose.pose.position.y = xy.second;
        result.poses.push_back(pose);
      }
      return result;
    };
  const auto goals = path({{-3.904, 0.135}, {-4.087, 0.789}}).poses;
  const auto prior = path({{-3.04, 0.26}, {-3.39, 0.16}, {-3.89, 0.16}});
  const auto loop = path({{-3.13, 0.05}, {-2.89, 0.31}, {-2.89, 0.86},
    {-3.24, 1.21}, {-3.69, 1.21}, {-3.99, 0.91}, {-4.04, 0.81}, {-3.89, 0.16}});
  bb->set("goals", goals);
  bb->set("request", goals);
  bb->set("candidate", prior);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  bb->set("active", prior);
  bb->set("candidate", loop);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  bb->set("active", loop);
  bb->set("request", prior.poses);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);

  // 05:14:06: a stale #14 sends the robot back down the previous lane.
  const auto remaining = path({{-1.22, -0.37}, {-1.94, -0.15}, {-3.17, 6.50}}).poses;
  const auto original = path({{-2.10, -0.04}, {-1.22, -0.37}, {-1.94, -0.15},
    {-1.29, 5.67}, {-1.78, 6.84}, {-2.42, 4.08}, {-3.43, 0.05}, {-3.17, 6.50}});
  const auto extra_lap = path({{-1.78, 6.84}, {-2.29, 6.46}, {-0.69, 0.16},
    {-1.22, -0.37}, {-1.94, -0.15}, {-1.29, 5.67}, {-1.78, 6.84},
    {-2.42, 4.08}, {-3.43, 0.05}, {-3.17, 6.50}});
  bb->set("request", remaining);
  bb->set("goals", remaining);
  bb->set("candidate", original);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  bb->set("active", original);
  bb->set("candidate", extra_lap);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}
