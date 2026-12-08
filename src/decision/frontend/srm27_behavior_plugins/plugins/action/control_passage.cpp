// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include "srm27_behavior_plugins/action/control_passage.hpp"

#include <string>

namespace srm27_behavior
{

ControlPassageAction::ControlPassageAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: RosTopicPubNode<srm27_minco_interfaces::msg::PassageCommand>(name, config, params)
{
}

BT::PortsList ControlPassageAction::providedPorts()
{
  return providedBasicPorts({
    BT::InputPort<std::string>(
      "action", "ALLOW", "Passage command: ALLOW | ABORT_OUTSIDE | REVERSE_EXIT"),
    BT::InputPort<bool>("inhibit_spin", true, "Coordinate chassis spin inhibition during passage"),
    BT::InputPort<bool>("lower_gimbal", true, "Coordinate gimbal pitch lowering during passage"),
  });
}

bool ControlPassageAction::setMessage(srm27_minco_interfaces::msg::PassageCommand & msg)
{
  using Cmd = srm27_minco_interfaces::msg::PassageCommand;
  std::string action = "ALLOW";
  bool inhibit_spin = true;
  bool lower_gimbal = true;
  getInput("action", action);
  getInput("inhibit_spin", inhibit_spin);
  getInput("lower_gimbal", lower_gimbal);

  if (action == "ABORT_OUTSIDE") {
    msg.action = Cmd::ACTION_ABORT_OUTSIDE;
  } else if (action == "REVERSE_EXIT") {
    msg.action = Cmd::ACTION_REVERSE_EXIT;
  } else if (action == "ALLOW") {
    msg.action = Cmd::ACTION_ALLOW;
  } else {
    RCLCPP_ERROR(node_->get_logger(), "ControlPassage: invalid action '%s'", action.c_str());
    return false;
  }
  msg.stamp = node_->now();
  msg.inhibit_spin = inhibit_spin;
  msg.lower_gimbal = lower_gimbal;
  return true;
}

}  // namespace srm27_behavior

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(srm27_behavior::ControlPassageAction, "ControlPassage");
