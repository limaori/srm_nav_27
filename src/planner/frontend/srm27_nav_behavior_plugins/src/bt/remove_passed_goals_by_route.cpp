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

#include "srm27_nav_behavior_plugins/bt/remove_passed_goals_by_route.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <utility>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "behaviortree_cpp_v3/decorator_node.h"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"

namespace srm27_nav_plugins
{

RemovePassedGoalsByRoute::RemovePassedGoalsByRoute(
  const std::string & xml_tag_name, const BT::NodeConfiguration & conf)
: BT::ActionNodeBase(xml_tag_name, conf)
{
  // nav2 的 BT navigator 会把 tf_buffer 与 node 放进 blackboard
  try {
    tf_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  } catch (const std::exception &) {
    tf_ = nullptr;
  }
  try {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  } catch (const std::exception &) {
    node_ = nullptr;
  }
  if (node_) {
    progress_pub_ = node_->create_publisher<nav_msgs::msg::Path>(
      "waypoint_progress", rclcpp::QoS(1).reliable().transient_local());
  }
}

BT::PortsList RemovePassedGoalsByRoute::providedPorts()
{
  return {
    BT::InputPort<Goals>("input_goals", "原始目标列表(顺序即规划意图的路线)"),
    BT::OutputPort<Goals>("output_goals", "删掉已通过的途径点之后的目标列表"),
    BT::OutputPort<Goals>("route_request", "供过洞锁存识别抢占的原始请求（可选）"),
    BT::InputPort<double>("radius", 0.40, "车离该点小于该半径即判为已通过"),
    BT::InputPort<bool>("keep_last", true, "永不删除最后一个点(终点)"),
    BT::InputPort<std::string>("global_frame", std::string("map"), "全局坐标系"),
    BT::InputPort<std::string>("robot_base_frame", std::string("base_link"), "机器人坐标系"),
  };
}

bool RemovePassedGoalsByRoute::robotXY(
  const std::string & global_frame, const std::string & base_frame, double & x, double & y)
{
  if (!tf_) {
    if (node_ && !warned_no_tf_) {
      warned_no_tf_ = true;
      RCLCPP_WARN(
        node_->get_logger(),
        "RemovePassedGoalsByRoute: blackboard 里没有 tf_buffer, 无法判断'已通过', 本次不删任何点");
    }
    return false;
  }
  try {
    const auto tf = tf_->lookupTransform(global_frame, base_frame, tf2::TimePointZero);
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    return true;
  } catch (const tf2::TransformException & ex) {
    if (node_ && !warned_no_tf_) {
      warned_no_tf_ = true;
      RCLCPP_WARN(
        node_->get_logger(),
        "RemovePassedGoalsByRoute: 拿不到 %s -> %s 的 TF (%s), 本次不删任何点",
        global_frame.c_str(), base_frame.c_str(), ex.what());
    }
    return false;
  }
}

BT::NodeStatus RemovePassedGoalsByRoute::tick()
{
  Goals input_goals;
  const auto read_result = getInput("input_goals", input_goals);
  if (!read_result) {
    throw BT::RuntimeError(
            "RemovePassedGoalsByRoute: 读 input_goals 失败: ", read_result.error());
  }

  // Nav2 恢复或迟到的黑板回写可能重新给出原列表/旧后缀。
  // 以完整请求（含时间戳）识别任务，同一请求内到达进度永不回退。
  const bool same_request = request_ && input_goals.size() <= request_->size() &&
    std::equal(input_goals.rbegin(), input_goals.rend(), request_->rbegin());
  const bool new_request = !same_request;
  if (new_request) {
    request_ = input_goals;
    reached_count_ = 0;
  }
  if (config().output_ports.count("route_request") != 0) {
    const auto result = setOutput("route_request", *request_);
    if (!result) {
      throw BT::RuntimeError("RemovePassedGoalsByRoute: 写 route_request 失败: ", result.error());
    }
  }

  double radius = 0.40;
  bool keep_last = true;
  std::string global_frame = "map";
  std::string robot_base_frame = "base_link";
  (void)getInput("radius", radius);
  (void)getInput("keep_last", keep_last);
  (void)getInput("global_frame", global_frame);
  (void)getInput("robot_base_frame", robot_base_frame);

  const auto & request = *request_;
  const size_t count = request.size();
  double robot_x = 0.0;
  double robot_y = 0.0;
  const bool have_pose = robotXY(global_frame, robot_base_frame, robot_x, robot_y);

  auto distTo = [&](const geometry_msgs::msg::PoseStamped & pose) {
      return std::hypot(
        robot_x - pose.pose.position.x, robot_y - pose.pose.position.y);
    };

  const size_t before = reached_count_;
  const size_t last = count == 0 ? 0 : count - 1;
  const size_t limit = keep_last ? last : count;
  while (have_pose && reached_count_ < limit) {
    const double distance = distTo(request[reached_count_]);
    if (!std::isfinite(distance) || distance > radius) {
      break;
    }
    ++reached_count_;
  }
  // 即使 keep_last=false，输出仍然保留终点，避免规划收到空目标列表。
  Goals output(request.begin() + std::min(reached_count_, last), request.end());
  if (reached_count_ > before && node_) {
    RCLCPP_INFO(node_->get_logger(),
      "RemovePassedGoalsByRoute: 本次到达 %zu 个途径点，累计 %zu 个，剩 %zu 个 (半径 %.2f m)",
      reached_count_ - before, reached_count_, output.size(), radius);
  }
  const auto write_result = setOutput("output_goals", output);
  if (!write_result) {
    throw BT::RuntimeError(
            "RemovePassedGoalsByRoute: 写 output_goals 失败: ", write_result.error());
  }
  if (progress_pub_ && (new_request || reached_count_ > before)) {
    nav_msgs::msg::Path progress;
    if (!request.empty()) {
      progress.header = request.front().header;
    }
    progress.poses = std::move(output);
    progress_pub_->publish(progress);
  }
  return BT::NodeStatus::SUCCESS;
}

// 正常按 hz 限频，当前途径点变化时立即安排下一次规划。
// 只调度规划子树，不 halt 并列的 FollowPath，也不取消导航 action。
class ReplanOnGoalUpdate : public BT::DecoratorNode
{
  using Goals = RemovePassedGoalsByRoute::Goals;
  using Clock = std::chrono::steady_clock;
public:
  using BT::DecoratorNode::DecoratorNode;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Goals>("goals"), BT::InputPort<double>("hz", 0.2, "Planning frequency"),
      BT::OutputPort<Goals>("planning_goals")};
  }
  BT::NodeStatus tick() override
  {
    const auto goals = getInput<Goals>("goals");
    if (!goals) {throw BT::RuntimeError("ReplanOnGoalUpdate: missing goals");}
    const auto now = Clock::now();
    if (!running_) {
      const double hz = getInput<double>("hz").value();
      if (!std::isfinite(hz) || hz <= 0.0) {
        throw BT::RuntimeError("ReplanOnGoalUpdate: hz must be positive");
      }
      if (planned_ && *planned_ == *goals &&
        std::chrono::duration<double>(now - finished_).count() < 1.0 / hz)
      {
        return BT::NodeStatus::RUNNING;
      }
      pending_ = *goals;
      setOutput("planning_goals", pending_);
      running_ = true;
    }
    const auto result = child_node_->executeTick();
    if (result != BT::NodeStatus::RUNNING) {
      planned_ = pending_;
      finished_ = Clock::now();
      running_ = false;
      resetChild();
      if (result == BT::NodeStatus::SUCCESS && pending_ != *goals) {
        // 首条规划过期时不能放行尚未拿到有效路径的 FollowPath。
        // PipelineSequence 已在跟踪时仍会继续 tick 下游。
        return BT::NodeStatus::RUNNING;
      }
    }
    return result;
  }
  void halt() override
  {
    BT::DecoratorNode::halt();
    running_ = false;
    planned_.reset();
  }
private:
  std::optional<Goals> planned_;
  Goals pending_;
  Clock::time_point finished_{};
  bool running_{false};
};

// 异步规划/平滑完成时，拒绝覆盖为仍包含已到达点的过期路径。
// 返回 SUCCESS 保持现有跟踪运行，调度器下一周期会规划最新剩余点。
class CommitRoutePath : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<RemovePassedGoalsByRoute::Goals>("goals"),
      BT::InputPort<RemovePassedGoalsByRoute::Goals>("planning_goals"),
      BT::InputPort<nav_msgs::msg::Path>("candidate"),
      BT::OutputPort<nav_msgs::msg::Path>("path")};
  }
  BT::NodeStatus tick() override
  {
    const auto goals = getInput<RemovePassedGoalsByRoute::Goals>("goals");
    const auto planned = getInput<RemovePassedGoalsByRoute::Goals>("planning_goals");
    const auto candidate = getInput<nav_msgs::msg::Path>("candidate");
    if (!goals || !planned || !candidate) {
      throw BT::RuntimeError("CommitRoutePath: missing input");
    }
    if (*goals == *planned && !candidate->poses.empty()) {
      setOutput("path", *candidate);
    }
    return BT::NodeStatus::SUCCESS;
  }
};

// FollowPath 的终点成功不能掩盖未实际到达的途径点。
class AllIntermediateGoalsReached : public BT::ConditionNode
{
public:
  using BT::ConditionNode::ConditionNode;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<RemovePassedGoalsByRoute::Goals>("goals")};
  }
  BT::NodeStatus tick() override
  {
    const auto goals = getInput<RemovePassedGoalsByRoute::Goals>("goals");
    return goals && goals->size() == 1u ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// A near waypoint can be reached by a long loop around the wrong side of a pole.
// Defer one replacement only. FollowPath still validates against the live ESDF.
class KeepRouteOnDetour : public BT::ConditionNode
{
  using Goals = std::vector<geometry_msgs::msg::PoseStamped>;
  using Path = nav_msgs::msg::Path;

public:
  using BT::ConditionNode::ConditionNode;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Goals>("request"), BT::InputPort<Goals>("goals"),
      BT::InputPort<Path>("active"), BT::InputPort<Path>("candidate")};
  }

  BT::NodeStatus tick() override
  {
    const auto request = getInput<Goals>("request");
    const auto goals = getInput<Goals>("goals");
    const auto active = getInput<Path>("active");
    const auto candidate = getInput<Path>("candidate");
    if (!request || !goals || !candidate || request->empty() || goals->empty()) {
      accepted_ = Path{};
      return BT::NodeStatus::FAILURE;
    }
    if (active && !accepted_.poses.empty() && *active == accepted_ &&
      *request == request_ && *goals == accepted_goals_ && goals->size() > 1 &&
      candidate->header.frame_id == active->header.frame_id &&
      candidate->header.frame_id == goals->front().header.frame_id &&
      (detours(*candidate, goals->front()) || addsLoop(*active, *candidate)))
    {
      accepted_ = Path{};
      return BT::NodeStatus::SUCCESS;
    }
    request_ = *request;
    accepted_goals_ = *goals;
    accepted_ = *candidate;
    return BT::NodeStatus::FAILURE;
  }

private:
  // A stale waypoint can add an entire lap even when the path to that
  // waypoint is direct. Compare against the whole old path (conservative).
  static bool addsLoop(const Path & active, const Path & candidate)
  {
    if (candidate.poses.size() < 2 || active.poses.size() < 2) {return false;}
    const auto length = [](const Path & path) {
        double total = 0.0;
        for (size_t i = 1; i < path.poses.size(); ++i) {
          const auto & a = path.poses[i - 1].pose.position;
          const auto & b = path.poses[i].pose.position;
          total += std::hypot(b.x - a.x, b.y - a.y);
        }
        return total;
      };
    const auto & a = active.poses.back().pose.position;
    const auto & b = candidate.poses.back().pose.position;
    if (std::hypot(a.x - b.x, a.y - b.y) > 0.15) {return false;}
    const double previous = length(active);
    return length(candidate) > previous + std::max(3.0, previous * 0.15);
  }

  static bool detours(const Path & path, const Goals::value_type & head)
  {
    if (path.poses.empty()) {return false;}
    const auto distance = [](const auto & a, const auto & b) {
        return std::hypot(a.pose.position.x - b.pose.position.x,
          a.pose.position.y - b.pose.position.y);
      };
    const double direct = distance(path.poses.front(), head);
    if (direct < 0.15 || direct > 1.20) {return false;}
    double length = 0.0;
    for (size_t i = 1; i < path.poses.size(); ++i) {
      length += distance(path.poses[i - 1], path.poses[i]);
      if (distance(path.poses[i], head) < 0.15) {
        return length > 2.0 * direct + 0.40;
      }
    }
    return false;
  }

  Goals request_;
  Goals accepted_goals_;
  Path accepted_;
};

// 新目标必须先取得自己的路径，避免暂时搜索失败时恢复上一个目标的路径。
class PreparePathValidation : public BT::ConditionNode
{
public:
  using BT::ConditionNode::ConditionNode;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("planned_goal"),
      BT::InputPort<nav_msgs::msg::Path>("path"), BT::OutputPort<nav_msgs::msg::Path>("samples")};
  }
  BT::NodeStatus tick() override
  {
    const auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    const auto planned = getInput<geometry_msgs::msg::PoseStamped>("planned_goal");
    const auto path = getInput<nav_msgs::msg::Path>("path");
    if (!goal || !planned || *goal != *planned || !path || path->poses.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    // YAstar 会将整条过洞直线化为两个端点。Nav2 逐姿态查代价，须同时检查段内。
    nav_msgs::msg::Path samples;
    samples.header = path->header;
    samples.poses.push_back(path->poses.front());
    for (size_t i = 1; i < path->poses.size(); ++i) {
      const auto & a = path->poses[i - 1];
      const auto & b = path->poses[i];
      const double dx = b.pose.position.x - a.pose.position.x;
      const double dy = b.pose.position.y - a.pose.position.y;
      const int steps = static_cast<int>(std::ceil(std::hypot(dx, dy) / 0.025));
      for (int j = 1; j < steps; ++j) {
        auto pose = a;
        pose.pose.position.x += dx * j / steps;
        pose.pose.position.y += dy * j / steps;
        samples.poses.push_back(pose);
      }
      samples.poses.push_back(b);
    }
    setOutput("samples", samples);
    return BT::NodeStatus::SUCCESS;
  }
};

}  // namespace srm27_nav_plugins

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<srm27_nav_plugins::RemovePassedGoalsByRoute>(
    "RemovePassedGoalsByRoute");
  factory.registerNodeType<srm27_nav_plugins::ReplanOnGoalUpdate>("ReplanOnGoalUpdate");
  factory.registerNodeType<srm27_nav_plugins::CommitRoutePath>("CommitRoutePath");
  factory.registerNodeType<srm27_nav_plugins::AllIntermediateGoalsReached>(
    "AllIntermediateGoalsReached");
  factory.registerNodeType<srm27_nav_plugins::KeepRouteOnDetour>("KeepRouteOnDetour");
  factory.registerNodeType<srm27_nav_plugins::PreparePathValidation>("PreparePathValidation");
}
