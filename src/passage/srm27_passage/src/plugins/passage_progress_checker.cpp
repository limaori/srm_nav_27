// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include <atomic>
#include <chrono>
#include <cmath>

#include "nav2_controller/plugins/simple_progress_checker.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "srm27_minco_interfaces/msg/passage_state.hpp"
#include "std_msgs/msg/header.hpp"

namespace srm27_passage
{

class PassageProgressChecker : public nav2_controller::SimpleProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name) override
  {
    SimpleProgressChecker::initialize(parent, name);
    lease_sub_ = parent.lock()->create_subscription<std_msgs::msg::Header>(
      "passage/commit", 1, [this](std_msgs::msg::Header::ConstSharedPtr msg) {
        // MINCO can spend well over one 50 Hz period building or revalidating
        // a passage-adjacent trajectory. Keep the progress lease alive across
        // those bounded controller gaps so yaw alignment is not mistaken for
        // a stalled vehicle and aborted by Nav2.
        lease_until_.store(
          msg->frame_id.empty() ? Clock::time_point{}
                                : Clock::now() + std::chrono::seconds(30));
      });
    state_sub_ = parent.lock()->create_subscription<srm27_minco_interfaces::msg::PassageState>(
      "passage/state", 1, [this](srm27_minco_interfaces::msg::PassageState::ConstSharedPtr msg) {
        state_committed_.store(msg->committed);
      });
  }

  bool check(geometry_msgs::msg::PoseStamped & pose) override
  {
    const bool committed = state_committed_.load() || Clock::now() < lease_until_.load();
    if (committed != in_passage_) {
      SimpleProgressChecker::reset();
      in_passage_ = committed;
    }
    // Alignment, traversal, and controlled reverse are owned by
    // PassageProgress. Nav2's generic no-motion timeout must not abort while
    // the chassis is intentionally stationary for yaw alignment.
    if (committed) {
      return true;
    }
    return SimpleProgressChecker::check(pose);
  }

private:
  using Clock = std::chrono::steady_clock;
  bool in_passage_{false};
  std::atomic<Clock::time_point> lease_until_{Clock::time_point{}};
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr lease_sub_;
  rclcpp::Subscription<srm27_minco_interfaces::msg::PassageState>::SharedPtr state_sub_;
  std::atomic_bool state_committed_{false};
};

}  // namespace srm27_passage

PLUGINLIB_EXPORT_CLASS(srm27_passage::PassageProgressChecker, nav2_core::ProgressChecker)
