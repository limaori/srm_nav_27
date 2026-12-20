// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <utility>
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace terrain_analysis
{
// Publish the latest cloud as soon as a pose within 50 ms is available.
// A pending cloud is replaced on arrival of a newer scan, bounding latency.
class ScanPoseSync
{
public:
  using Pose = nav_msgs::msg::Odometry;
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Callback = std::function<void(Pose::ConstSharedPtr, Cloud::ConstSharedPtr)>;
  explicit ScanPoseSync(Callback callback) : callback_(std::move(callback)) {}

  void addPose(Pose::ConstSharedPtr pose)
  {
    poses_.push_back(std::move(pose));
    while (poses_.size() > 8) {poses_.pop_front();}
    dispatch();
  }

  void addCloud(Cloud::ConstSharedPtr cloud)
  {
    cloud_ = std::move(cloud);
    dispatch();
  }

private:
  static double stamp(const builtin_interfaces::msg::Time & t)
  {
    return t.sec + 1e-9 * t.nanosec;
  }

  void dispatch()
  {
    if (!cloud_) {return;}
    Pose::ConstSharedPtr best;
    double gap = std::numeric_limits<double>::infinity();
    for (const auto & pose : poses_) {
      const double delta = std::abs(stamp(pose->header.stamp) - stamp(cloud_->header.stamp));
      if (pose->header.frame_id == cloud_->header.frame_id && delta < gap) {
        best = pose;
        gap = delta;
      }
    }
    if (best && gap <= 0.05 + 1e-9) {
      auto cloud = std::move(cloud_);
      callback_(best, cloud);
    }
  }

  Callback callback_;
  std::deque<Pose::ConstSharedPtr> poses_;
  Cloud::ConstSharedPtr cloud_;
};
}  // namespace terrain_analysis
