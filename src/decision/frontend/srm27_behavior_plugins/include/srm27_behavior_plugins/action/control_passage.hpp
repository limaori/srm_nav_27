// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#ifndef SRM27_BEHAVIOR_PLUGINS__ACTION__CONTROL_PASSAGE_HPP_
#define SRM27_BEHAVIOR_PLUGINS__ACTION__CONTROL_PASSAGE_HPP_

#include <string>

#include "behaviortree_ros2/bt_topic_pub_node.hpp"
#include "srm27_minco_interfaces/msg/passage_command.hpp"

namespace srm27_behavior
{

// 决策层过洞协同控制动作：向 srm27_passage 下发 ALLOW / ABORT_OUTSIDE / REVERSE_EXIT 指令，
// 并显式协调停旋与云台俯仰压低。
class ControlPassageAction
  : public BT::RosTopicPubNode<srm27_minco_interfaces::msg::PassageCommand>
{
public:
  ControlPassageAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);

  static BT::PortsList providedPorts();

  bool setMessage(srm27_minco_interfaces::msg::PassageCommand & msg) override;
};

}  // namespace srm27_behavior

#endif  // SRM27_BEHAVIOR_PLUGINS__ACTION__CONTROL_PASSAGE_HPP_
