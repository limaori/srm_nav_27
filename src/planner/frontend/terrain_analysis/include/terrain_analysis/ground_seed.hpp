// Copyright 2026 SRM
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the SRM nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef TERRAIN_ANALYSIS__GROUND_SEED_HPP_
#define TERRAIN_ANALYSIS__GROUND_SEED_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "terrain_analysis/ground_layers.hpp"
#include "srm27_passage/passage_returns.hpp"

namespace terrain_analysis
{

// 只使用传感器位姿与机器人 URDF 的相对变换，同一逻辑用于仿真和实车。
class GroundSeed
{
public:
  explicit GroundSeed(const rclcpp::Node::SharedPtr & node)
  : frame_(node->declare_parameter<std::string>("groundFrame", "base_link")),
    buffer_(node->get_clock()), listener_(buffer_, node, true)
  {}

  srm27_passage::PassageReturns passageReturns(
    const std::vector<srm27_passage::PassageProfile> & profiles, const GroundContact & contact,
    const std::string & odom_frame, double stamp)
  {
    if (stamp < previous_contact_stamp_ || odom_frame != previous_odom_frame_) {
      passage_vertical_origins_.clear();
    }
    previous_contact_stamp_ = stamp;
    previous_odom_frame_ = odom_frame;
    if (profiles.empty() || !std::isfinite(contact.z)) {return {};}
    try {
      const auto tf = buffer_.lookupTransform("map", odom_frame, tf2::TimePointZero).transform;
      const auto & q = tf.rotation;
      const double yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      Eigen::Isometry2d map_from_odom = Eigen::Isometry2d::Identity();
      map_from_odom.linear() = Eigen::Rotation2Dd(yaw).toRotationMatrix();
      map_from_odom.translation() = Eigen::Vector2d(tf.translation.x, tf.translation.y);
      return srm27_passage::PassageReturns(
        profiles, map_from_odom, {contact.x, contact.y, contact.z}, passage_vertical_origins_,
        Eigen::Vector2d(contact.sx, contact.sy));
    } catch (const tf2::TransformException &) {
      return {};
    }
  }

  GroundContact contact(const nav_msgs::msg::Odometry & odometry) const
  {
    const auto & sensor = odometry.pose.pose.position;
    const GroundContact unknown{static_cast<float>(sensor.x), static_cast<float>(sensor.y),
      std::numeric_limits<float>::quiet_NaN()};
    try {
      const auto stamp = tf2::TimePoint(
        std::chrono::nanoseconds(
          rclcpp::Time(odometry.header.stamp).nanoseconds()));
      const auto transform = buffer_.lookupTransform(
        odometry.child_frame_id, frame_, stamp, tf2::durationFromSec(0.035)).transform;
      const auto & offset = transform.translation;
      tf2::Quaternion orientation;
      tf2::Quaternion body;
      tf2::fromMsg(odometry.pose.pose.orientation, orientation);
      tf2::fromMsg(transform.rotation, body);
      const auto point = tf2::Vector3(sensor.x, sensor.y, sensor.z) +
        tf2::quatRotate(orientation, tf2::Vector3(offset.x, offset.y, offset.z));
      const auto normal = tf2::quatRotate(orientation * body, tf2::Vector3(0, 0, 1));
      if (normal.z() <= 0.7) {return unknown;}
      return {static_cast<float>(point.x()), static_cast<float>(point.y()),
        static_cast<float>(point.z()), -normal.x() / normal.z(), -normal.y() / normal.z()};
    } catch (const tf2::TransformException &) {
      return unknown;
    }
  }

private:
  std::string frame_;
  std::string previous_odom_frame_;
  double previous_contact_stamp_{0.0};
  std::vector<std::optional<srm27_passage::PassageFloorAnchor>> passage_vertical_origins_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
};

}  // namespace terrain_analysis

#endif  // TERRAIN_ANALYSIS__GROUND_SEED_HPP_
