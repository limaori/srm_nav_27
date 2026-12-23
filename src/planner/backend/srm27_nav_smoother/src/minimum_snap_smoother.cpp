// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.
//
// 算法来自东北大学 T-DT 的 tdt-nav-kit（MIT），vendored 源码在本包
// vendor/src/MinimumSnapOsqp/ 内，见本包 THIRD_PARTY_NOTICES.md 与 PATCHES.md。

#include "srm27_nav_smoother/minimum_snap_smoother.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "srm27_map_adapter/costmap_adapter.hpp"
#include "srm27_map_core/grid_snapshot.hpp"
#include "srm27_map_core/esdf_2d.hpp"
#include "srm27_nav_smoother/path_preprocessing.hpp"
#include "srm27_nav_smoother/reference_smoothing.hpp"

using nav2_util::declare_parameter_if_not_declared;
using srm27_map_adapter::makeGridSnapshot;
using srm27_map_core::GridSnapshot;
using srm27_nav_common::pointsFromPath;
using srm27_nav_common::writePath;

namespace srm27_nav_smoother
{
namespace
{

std::string frameIdOf(const nav_msgs::msg::Path & path)
{
  return path.header.frame_id.empty() ? "map" : path.header.frame_id;
}

/// 只统计 RViz 真的会画的方块（有限值且有面积），与 makeSfcMarkerArray 的过滤一致。
struct BoxSummary
{
  std::size_t count{0};
  float mean_w{0.0f};
  float mean_h{0.0f};
};

BoxSummary summarizeBoxes(const std::vector<SfcBox> & boxes)
{
  BoxSummary summary;
  double sum_w = 0.0;
  double sum_h = 0.0;
  for (const auto & box : boxes) {
    if (!std::all_of(
        box.begin(), box.end(), [](float value) {return std::isfinite(value);}) ||
      box[2] <= box[0] || box[3] <= box[1])
    {
      continue;
    }
    ++summary.count;
    sum_w += static_cast<double>(box[2] - box[0]);
    sum_h += static_cast<double>(box[3] - box[1]);
  }
  if (summary.count > 0) {
    summary.mean_w = static_cast<float>(sum_w / static_cast<double>(summary.count));
    summary.mean_h = static_cast<float>(sum_h / static_cast<double>(summary.count));
  }
  return summary;
}

std::string formatBoxSummary(const BoxSummary & summary)
{
  if (summary.count == 0) {
    return "none";
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(2);
  text << summary.count << (summary.count == 1 ? " box " : " boxes ") <<
    summary.mean_w << "x" << summary.mean_h << " m";
  return text.str();
}

/// 白字标签：放在路径中点上方，避免路径靠近画面边缘时被裁掉。
/// 路径为空时返回 DELETE，避免上一次的文字残留在 RViz 里。
visualization_msgs::msg::Marker makeLegendMarker(
  const nav_msgs::msg::Path & path,
  const std::string & frame_id,
  const rclcpp::Time & stamp,
  const std::string & text,
  int id,
  float z)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame_id;
  marker.header.stamp = stamp;
  marker.ns = "sfc_legend";
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;

  if (path.poses.empty()) {
    marker.action = visualization_msgs::msg::Marker::DELETE;
    return marker;
  }

  const auto & mid = path.poses[path.poses.size() / 2].pose.position;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = mid.x;
  marker.pose.position.y = mid.y;
  marker.pose.position.z = z;
  marker.pose.orientation.w = 1.0;
  marker.scale.z = 0.09f;
  marker.color.r = 1.0f;
  marker.color.g = 1.0f;
  marker.color.b = 1.0f;
  marker.color.a = 1.0f;
  marker.text = text;
  return marker;
}

}  // namespace

void MinimumSnapSmoother::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
  std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("MinimumSnapSmoother: unable to lock lifecycle node");
  }
  if (!costmap_sub) {
    throw std::runtime_error("MinimumSnapSmoother: costmap_sub is null");
  }

  node_ = parent;
  tf_ = tf;
  costmap_sub_ = costmap_sub;
  footprint_sub_ = footprint_sub;
  plugin_name_ = name;
  clock_ = node->get_clock();

  const std::string p = plugin_name_ + ".";
  declare_parameter_if_not_declared(
    node, p + "occupancy_threshold", rclcpp::ParameterValue(costmap_config_.occupied_cost_threshold));
  declare_parameter_if_not_declared(
    node, p + "treat_unknown_as_obstacle",
    rclcpp::ParameterValue(treat_unknown_as_obstacle_));
  declare_parameter_if_not_declared(node, p + "order", rclcpp::ParameterValue(order_));
  declare_parameter_if_not_declared(node, p + "max_dx", rclcpp::ParameterValue(max_dx_));
  declare_parameter_if_not_declared(
    node, p + "strict_collision", rclcpp::ParameterValue(strict_collision_));
  declare_parameter_if_not_declared(node, p + "backend", rclcpp::ParameterValue(backend_));
  declare_parameter_if_not_declared(
    node, p + "collision_iter", rclcpp::ParameterValue(collision_iter_));
  declare_parameter_if_not_declared(node, p + "norm_time", rclcpp::ParameterValue(norm_time_));
  declare_parameter_if_not_declared(
    node, p + "max_corridor_range", rclcpp::ParameterValue(max_corridor_range_));
  declare_parameter_if_not_declared(
    node, p + "corridor_shrink", rclcpp::ParameterValue(corridor_shrink_));
  declare_parameter_if_not_declared(node, p + "max_speed", rclcpp::ParameterValue(max_speed_));
  declare_parameter_if_not_declared(node, p + "max_acc", rclcpp::ParameterValue(max_acc_));
  declare_parameter_if_not_declared(
    node, p + "input_simplify_tolerance", rclcpp::ParameterValue(input_simplify_tolerance_));
  declare_parameter_if_not_declared(
    node, p + "input_max_segment_length", rclcpp::ParameterValue(input_max_segment_length_));
  declare_parameter_if_not_declared(
    node, p + "minimum_clearance", rclcpp::ParameterValue(minimum_clearance_));
  declare_parameter_if_not_declared(
    node, p + "max_path_deviation", rclcpp::ParameterValue(max_path_deviation_));
  declare_parameter_if_not_declared(
    node, p + "straight_tolerance", rclcpp::ParameterValue(straight_tolerance_));
  declare_parameter_if_not_declared(
    node, p + "output_spacing", rclcpp::ParameterValue(output_spacing_));
  declare_parameter_if_not_declared(
    node, p + "orientation_mode",
    rclcpp::ParameterValue(
      std::string(srm27_nav_common::orientationModeName(orientation_mode_))));
  declare_parameter_if_not_declared(node, p + "publish_sfc", rclcpp::ParameterValue(publish_sfc_));
  declare_parameter_if_not_declared(node, p + "sfc_topic", rclcpp::ParameterValue(sfc_topic_));
  declare_parameter_if_not_declared(
    node, p + "sfc_line_width", rclcpp::ParameterValue(static_cast<double>(sfc_line_width_)));

  costmap_config_.occupied_cost_threshold =
    static_cast<int>(node->get_parameter(p + "occupancy_threshold").as_int());
  treat_unknown_as_obstacle_ =
    node->get_parameter(p + "treat_unknown_as_obstacle").as_bool();
  order_ = static_cast<int>(node->get_parameter(p + "order").as_int());
  max_dx_ = static_cast<int>(node->get_parameter(p + "max_dx").as_int());
  strict_collision_ = node->get_parameter(p + "strict_collision").as_bool();
  backend_ = node->get_parameter(p + "backend").as_string();
  collision_iter_ = static_cast<int>(node->get_parameter(p + "collision_iter").as_int());
  norm_time_ = node->get_parameter(p + "norm_time").as_bool();
  max_corridor_range_ =
    static_cast<float>(node->get_parameter(p + "max_corridor_range").as_double());
  corridor_shrink_ = static_cast<float>(node->get_parameter(p + "corridor_shrink").as_double());
  max_speed_ = static_cast<float>(node->get_parameter(p + "max_speed").as_double());
  max_acc_ = static_cast<float>(node->get_parameter(p + "max_acc").as_double());
  input_simplify_tolerance_ = node->get_parameter(p + "input_simplify_tolerance").as_double();
  input_max_segment_length_ = node->get_parameter(p + "input_max_segment_length").as_double();
  minimum_clearance_ = node->get_parameter(p + "minimum_clearance").as_double();
  max_path_deviation_ = node->get_parameter(p + "max_path_deviation").as_double();
  straight_tolerance_ = node->get_parameter(p + "straight_tolerance").as_double();
  output_spacing_ = node->get_parameter(p + "output_spacing").as_double();
  if (!std::isfinite(input_simplify_tolerance_) || input_simplify_tolerance_ < 0.0 ||
    !std::isfinite(input_max_segment_length_) || input_max_segment_length_ < 0.0 ||
    !std::isfinite(minimum_clearance_) || minimum_clearance_ < 0.0 ||
    !std::isfinite(max_path_deviation_) || max_path_deviation_ <= 0.0 ||
    !std::isfinite(straight_tolerance_) || straight_tolerance_ < 0.0 ||
    straight_tolerance_ > max_path_deviation_ ||
    !std::isfinite(output_spacing_) || output_spacing_ <= 0.0 ||
    !std::isfinite(max_corridor_range_) || max_corridor_range_ < 0.0f ||
    !std::isfinite(corridor_shrink_) || corridor_shrink_ < 0.0f)
  {
    throw std::runtime_error("MinimumSnapSmoother: invalid input path spacing parameters");
  }

  orientation_mode_ = srm27_nav_common::parseOrientationMode(
    node->get_parameter(p + "orientation_mode").as_string());
  publish_sfc_ = node->get_parameter(p + "publish_sfc").as_bool();
  sfc_topic_ = node->get_parameter(p + "sfc_topic").as_string();
  sfc_line_width_ = static_cast<float>(node->get_parameter(p + "sfc_line_width").as_double());
  sfc_style_.line_width = sfc_line_width_;

  // SFC 走廊：transient_local + 固定 (ns, id)，RViz 晚打开也能看到最近一次的走廊，
  // 每次发布整体替换，方块数量变化不会留下残影。
  if (publish_sfc_) {
    sfc_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      sfc_topic_, rclcpp::QoS(1).transient_local());
    RCLCPP_INFO(
      node->get_logger(),
      "MinimumSnapSmoother: SFC 方形走廊 -> %s（publish_sfc=false 可关闭）",
      sfc_pub_->get_topic_name());
  } else {
    sfc_pub_.reset();
  }

  RCLCPP_INFO(
    node->get_logger(),
    "MinimumSnapSmoother: TDT order=%d max_dx=%d backend=%s "
    "collision_iter=%d norm_time=%s corridor=[%.2f m, shrink %.2f m]",
    order_, max_dx_, backend_.c_str(), collision_iter_,
    norm_time_ ? "true" : "false",
    static_cast<double>(max_corridor_range_), static_cast<double>(corridor_shrink_));
}

void MinimumSnapSmoother::cleanup()
{
  sfc_pub_.reset();
  costmap_sub_.reset();
  footprint_sub_.reset();
  tf_.reset();
  active_ = false;
}

void MinimumSnapSmoother::activate()
{
  active_ = true;
}

void MinimumSnapSmoother::deactivate()
{
  active_ = false;
}

void MinimumSnapSmoother::publishSfcMarkers(
  const nav_msgs::msg::Path & path,
  const std::vector<SfcBox> & free_space_boxes,
  const std::vector<SfcBox> & final_boxes,
  bool solve_ok)
{
  if (!sfc_pub_) {
    return;
  }

  const std::string frame_id = frameIdOf(path);
  const auto stamp = clock_->now();

  // 黄色细线：getCorridor() 的初始自由方块（未碰撞收缩），代表"实际还剩多少空间"。
  SfcMarkerStyle free_style = sfc_style_;
  free_style.marker_namespace = "sfc_corridor";
  free_style.red = 1.0f;
  free_style.green = 0.90f;
  free_style.blue = 0.10f;
  free_style.alpha = 0.95f;

  // 橙色粗线：求解迭代后的最终约束，可能被 upstream shrink 成小方块/点。
  SfcMarkerStyle final_style = sfc_style_;
  final_style.marker_namespace = "sfc_corridor_final";
  final_style.red = 1.0f;
  final_style.green = 0.35f;
  final_style.blue = 0.0f;
  final_style.alpha = 0.95f;
  final_style.line_width = std::max(0.03f, sfc_line_width_ * 1.5f);

  auto array = makeSfcMarkerArray(free_space_boxes, frame_id, stamp, free_style);
  auto final_array = makeSfcMarkerArray(final_boxes, frame_id, stamp, final_style);
  array.markers.insert(
    array.markers.end(), final_array.markers.begin(), final_array.markers.end());
  const auto free_summary = summarizeBoxes(free_space_boxes);
  const auto final_summary = summarizeBoxes(final_boxes);
  const std::string free_text = "SFC free (yellow): " + formatBoxSummary(free_summary);
  const std::string final_text = std::string("SFC final (orange): ") +
    (solve_ok ? formatBoxSummary(final_summary) : "no result");
  array.markers.push_back(makeLegendMarker(path, frame_id, stamp, free_text, 0, 0.90f));
  array.markers.push_back(makeLegendMarker(path, frame_id, stamp, final_text, 1, 1.02f));

  sfc_pub_->publish(array);
}

bool MinimumSnapSmoother::smooth(
  nav_msgs::msg::Path & path,
  const rclcpp::Duration & max_time)
{
  if (!active_) {
    return false;
  }
  if (path.poses.size() < 2) {
    // 单点/空路径：无走廊可解，保持原路径并清掉上一次的方块。
    publishSfcMarkers(path, {}, {}, false);
    return true;
  }

  auto node = node_.lock();
  if (!node) {
    return false;
  }

  // 1) 取栅格快照。CostmapSubscriber 返回的是共享指针，
  //    但内容仍可能被 costmap 线程更新，故先深拷贝再算。
  auto costmap = costmap_sub_ ? costmap_sub_->getCostmap() : nullptr;
  if (!costmap) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *clock_, 2000,
      "MinimumSnapSmoother: costmap unavailable, keep original path");
    publishSfcMarkers(path, {}, {}, false);
    return false;
  }

  GridSnapshot snapshot;
  try {
    std::string reason;
    if (!makeGridSnapshot(
        costmap.get(), costmap_config_, node->now().seconds(), snapshot, nullptr, &reason))
    {
      throw std::runtime_error(reason);
    }
    if (minimum_clearance_ > 0.0) {
      auto raw_config = costmap_config_;
      raw_config.occupied_cost_threshold = kSmoothingRawObstacleThreshold;
      GridSnapshot raw;
      GridSnapshot padded;
      if (!makeGridSnapshot(
          costmap.get(), raw_config, snapshot.stamp(), raw, nullptr, &reason) ||
        !buildSmoothingClearanceMap(
          raw, snapshot, minimum_clearance_, treat_unknown_as_obstacle_, padded))
      {
        throw std::runtime_error("unable to build footprint clearance for smoothing");
      }
      snapshot = std::move(padded);
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *clock_, 2000,
      "MinimumSnapSmoother: costmap conversion failed (%s), keep original path", e.what());
    publishSfcMarkers(path, {}, {}, false);
    return false;
  }

  ReferenceSmoothingOptions options;
  options.order = order_;
  options.max_dx = max_dx_;
  options.strict_collision = strict_collision_;
  options.backend = backend_;
  options.collision_iter = collision_iter_;
  options.norm_time = norm_time_;
  options.unknown_is_obstacle = treat_unknown_as_obstacle_;
  options.max_corridor_range = max_corridor_range_;
  options.corridor_shrink = corridor_shrink_;
  options.max_speed = max_speed_;
  options.max_acc = max_acc_;
  options.simplify_tolerance = input_simplify_tolerance_;
  options.max_segment_length = input_max_segment_length_;
  options.max_path_deviation = max_path_deviation_;
  options.straight_tolerance = straight_tolerance_;
  options.output_spacing = output_spacing_;
  const auto input_size = path.poses.size();
  const auto t0 = std::chrono::steady_clock::now();
  const auto result = smoothReferencePath(pointsFromPath(path), snapshot, options, max_time.seconds());
  const double elapsed =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  publishSfcMarkers(path, result.free_space_boxes, result.final_boxes, result.success);
  if (!result.success) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *clock_, 2000,
      "MinimumSnapSmoother: %s (%.1f ms), input unchanged",
      result.reason.c_str(), elapsed * 1000.0);
    return false;
  }

  // Only publish a validated geometric path. Polynomial timing is internal to
  // the smoother and does not command a vehicle stop at each input waypoint.
  path.header.stamp = node->now();
  writePath(path, result.path, orientation_mode_);
  if (result.used_reference) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *clock_, 2000,
      "MinimumSnapSmoother: %s, %zu -> %zu points, %.1f ms",
      result.reason.c_str(), input_size, result.path.size(), elapsed * 1000.0);
  } else {
    RCLCPP_INFO_THROTTLE(
      node->get_logger(), *clock_, 2000,
      "MinimumSnapSmoother: %s, %zu -> %zu points, iter=%d/%d, %.1f ms",
      result.reason.c_str(), input_size, result.path.size(), result.iterations,
      collision_iter_, elapsed * 1000.0);
  }
  return true;
}

}  // namespace srm27_nav_smoother

PLUGINLIB_EXPORT_CLASS(srm27_nav_smoother::MinimumSnapSmoother, nav2_core::Smoother)
