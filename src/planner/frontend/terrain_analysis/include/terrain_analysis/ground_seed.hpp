#ifndef TERRAIN_ANALYSIS__GROUND_SEED_HPP_
#define TERRAIN_ANALYSIS__GROUND_SEED_HPP_

#include <limits>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace terrain_analysis
{

// 只使用传感器位姿与机器人 URDF 的相对变换，同一逻辑用于仿真和实车。
class GroundSeed
{
public:
  explicit GroundSeed(const rclcpp::Node::SharedPtr & node)
  : frame_(node->declare_parameter<std::string>("groundFrame", "base_link")),
    buffer_(node->get_clock()), listener_(buffer_, node, false)
  {}

  float height(const nav_msgs::msg::Odometry & odometry) const
  {
    try {
      const auto offset = buffer_.lookupTransform(
        odometry.child_frame_id, frame_, tf2::TimePointZero).transform.translation;
      tf2::Quaternion orientation;
      tf2::fromMsg(odometry.pose.pose.orientation, orientation);
      return odometry.pose.pose.position.z +
             tf2::quatRotate(orientation, tf2::Vector3(offset.x, offset.y, offset.z)).z();
    } catch (const tf2::TransformException &) {
      return std::numeric_limits<float>::quiet_NaN();
    }
  }

private:
  std::string frame_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
};

}  // namespace terrain_analysis

#endif  // TERRAIN_ANALYSIS__GROUND_SEED_HPP_
