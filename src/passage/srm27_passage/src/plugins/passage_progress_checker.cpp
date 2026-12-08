// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include <atomic>
#include <chrono>
#include <cmath>

#include "nav2_controller/plugins/simple_progress_checker.hpp"
#include "pluginlib/class_list_macros.hpp"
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
        lease_until_.store(
          msg->frame_id.empty() ? Clock::time_point{}
                                : Clock::now() + std::chrono::milliseconds(350));
      });
  }

  bool check(geometry_msgs::msg::PoseStamped & pose) override
  {
    const bool committed = Clock::now() < lease_until_.load();
    if (committed != in_passage_) {
      SimpleProgressChecker::reset();
      in_passage_ = committed;
    }
    // 对齐、穿梁与倒车由通道状态机检查有符号进度。保留无位移超时兜底。
    if (
      committed && baseline_pose_set_ &&
      std::hypot(
        pose.pose.position.x - baseline_pose_.x, pose.pose.position.y - baseline_pose_.y) >= 0.10) {
      SimpleProgressChecker::reset();
    }
    return SimpleProgressChecker::check(pose);
  }

private:
  using Clock = std::chrono::steady_clock;
  bool in_passage_{false};
  std::atomic<Clock::time_point> lease_until_{Clock::time_point{}};
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr lease_sub_;
};

}  // namespace srm27_passage

PLUGINLIB_EXPORT_CLASS(srm27_passage::PassageProgressChecker, nav2_core::ProgressChecker)
