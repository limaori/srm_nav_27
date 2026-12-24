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

#ifndef SRM27_NAV_BEHAVIOR_PLUGINS__BT__REMOVE_PASSED_GOALS_BY_ROUTE_HPP_
#define SRM27_NAV_BEHAVIOR_PLUGINS__BT__REMOVE_PASSED_GOALS_BY_ROUTE_HPP_

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/buffer.h"

namespace srm27_nav_plugins
{

/**
 * @brief 按顺序删除已实际到达的途径点。
 *
 * 当前机器人位置进入队首 radius（默认 0.40 m）才允许删除该点。
 * 只删除满足此条件的连续前缀，未到达的队首会阻止后面所有点推进。
 * 不使用靠近后远离、离下一点更近或路线投影作为通过证据。
 * keep_last=true 时终点始终保留，由控制器的 goal checker 判定停稳。
 * 到达进度在同一请求内锁存，并通过 waypoint_progress 发布给任务脚本。
 * 中间点只更新待规划列表，连续 FollowPath 不会逐点结束。
 */
class RemovePassedGoalsByRoute : public BT::ActionNodeBase
{
public:
  using Goals = std::vector<geometry_msgs::msg::PoseStamped>;

  RemovePassedGoalsByRoute(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

  void halt() override {}

private:
  /// 车在 global_frame 里的位置; 拿不到(没 TF)返回 false
  bool robotXY(const std::string & global_frame, const std::string & base_frame,
    double & x, double & y);

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  bool warned_no_tf_{false};

  std::optional<Goals> request_;
  std::size_t reached_count_{0};  // 同一请求只增不减，恢复或黑板回写不能复活已到达点
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr progress_pub_;

};

}  // namespace srm27_nav_plugins

#endif  // SRM27_NAV_BEHAVIOR_PLUGINS__BT__REMOVE_PASSED_GOALS_BY_ROUTE_HPP_
