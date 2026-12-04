// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.
//
// 算法来自东北大学 T-DT 的 tdt-nav-kit（MIT），vendored 源码在本包
// vendor/src/YAstar/ 内，见本包 THIRD_PARTY_NOTICES.md 与 PATCHES.md。

#include "srm27_nav_planner/yastar_global_planner.hpp"

#include <cmath>
#include <string>
#include <vector>

#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "srm27_map_core/occupancy_geometry.hpp"
#include "srm27_nav_common/path_utils.hpp"
#include "srm27_nav_planner/yastar_path.hpp"
#include "yastar.hpp"

using nav2_util::declare_parameter_if_not_declared;
using srm27_map_core::nearestFreePoint;
using srm27_nav_common::toPath;

namespace srm27_nav_planner
{

void YAstarGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::PlannerException("YAstarGlobalPlanner: unable to lock lifecycle node");
  }
  if (!costmap_ros) {
    throw nav2_core::PlannerException("YAstarGlobalPlanner: costmap_ros is null");
  }

  node_ = parent;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  plugin_name_ = name;
  clock_ = node->get_clock();
  declare_parameter_if_not_declared(
    node, "passage_model", rclcpp::ParameterValue(std::vector<double>{}));
  passages_ = srm27_map_core::parsePassages(node->get_parameter("passage_model").as_double_array());
  stable_goal_.reset();

  declare_parameter_if_not_declared(
    node, plugin_name_ + ".occupancy_threshold",
    rclcpp::ParameterValue(occupancy_threshold_));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".treat_unknown_as_obstacle",
    rclcpp::ParameterValue(treat_unknown_as_obstacle_));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".mask_num_layers", rclcpp::ParameterValue(mask_num_layers_));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".cost_inflate_radius",
    rclcpp::ParameterValue(static_cast<double>(cost_inflate_radius_)));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".simplify_epsilon",
    rclcpp::ParameterValue(static_cast<double>(simplify_epsilon_)));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".save_point_max_radius",
    rclcpp::ParameterValue(static_cast<double>(save_point_max_radius_)));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".orientation_mode",
    rclcpp::ParameterValue(
      std::string(srm27_nav_common::orientationModeName(orientation_mode_))));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".debug_timing", rclcpp::ParameterValue(debug_timing_));

  occupancy_threshold_ =
    static_cast<int>(node->get_parameter(plugin_name_ + ".occupancy_threshold").as_int());
  treat_unknown_as_obstacle_ =
    node->get_parameter(plugin_name_ + ".treat_unknown_as_obstacle").as_bool();
  mask_num_layers_ =
    node->get_parameter(plugin_name_ + ".mask_num_layers").as_int();
  cost_inflate_radius_ = static_cast<float>(
    node->get_parameter(plugin_name_ + ".cost_inflate_radius").as_double());
  simplify_epsilon_ = static_cast<float>(
    node->get_parameter(plugin_name_ + ".simplify_epsilon").as_double());
  save_point_max_radius_ = static_cast<float>(
    node->get_parameter(plugin_name_ + ".save_point_max_radius").as_double());
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_snap_max_radius",
    rclcpp::ParameterValue(static_cast<double>(save_point_max_radius_)));
  goal_snap_max_radius_ = static_cast<float>(
    node->get_parameter(plugin_name_ + ".goal_snap_max_radius").as_double());
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".goal_recovery_radius", rclcpp::ParameterValue(0.0));
  goal_recovery_radius_ = static_cast<float>(
    node->get_parameter(plugin_name_ + ".goal_recovery_radius").as_double());
  orientation_mode_ = srm27_nav_common::parseOrientationMode(
    node->get_parameter(plugin_name_ + ".orientation_mode").as_string());
  debug_timing_ = node->get_parameter(plugin_name_ + ".debug_timing").as_bool();

  srm27_map_adapter::CostmapConfig costmap_config;
  costmap_config.occupied_cost_threshold = occupancy_threshold_;
  std::string costmap_reason;
  if (!costmap_adapter_.configure(costmap_ros_, costmap_config, &costmap_reason)) {
    throw nav2_core::PlannerException(
            "YAstarGlobalPlanner: costmap adapter: " + costmap_reason);
  }

  if (mask_num_layers_ < 1) {
    throw nav2_core::PlannerException("YAstarGlobalPlanner: mask_num_layers must be >= 1");
  }
  if (cost_inflate_radius_ <= 0.0f || simplify_epsilon_ <= 0.0f) {
    throw nav2_core::PlannerException(
            "YAstarGlobalPlanner: cost_inflate_radius / simplify_epsilon must be positive");
  }
  if (!std::isfinite(save_point_max_radius_) || save_point_max_radius_ < 0.0f ||
    !std::isfinite(goal_snap_max_radius_) || goal_snap_max_radius_ < 0.0f)
  {
    throw nav2_core::PlannerException(
            "YAstarGlobalPlanner: save_point_max_radius and goal_snap_max_radius "
            "must be finite and nonnegative");
  }
  if (!std::isfinite(goal_recovery_radius_) || goal_recovery_radius_ < 0.0f ||
    goal_recovery_radius_ > goal_snap_max_radius_)
  {
    throw nav2_core::PlannerException("过洞恢复终点容差超出目标吸附范围");
  }
}

void YAstarGlobalPlanner::cleanup()
{
  stable_goal_.reset();
  costmap_adapter_ = srm27_map_adapter::CostmapAdapter();
  costmap_ros_.reset();
  tf_.reset();
  node_.reset();
}

void YAstarGlobalPlanner::activate()
{
  active_ = true;
}

void YAstarGlobalPlanner::deactivate()
{
  active_ = false;
  stable_goal_.reset();
}

nav_msgs::msg::Path YAstarGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  if (!active_ || !costmap_ros_) {
    throw nav2_core::PlannerException("YAstarGlobalPlanner: plugin is not active");
  }
  auto node = node_.lock();
  if (!node) {
    throw nav2_core::PlannerException("YAstarGlobalPlanner: lifecycle node expired");
  }

  const auto t_begin = clock_->now();
  double setup_ms = 0.0, search_ms = 0.0;

  srm27_map_core::GridSnapshot snap;
  std::uint64_t map_version = 0;
  std::string snapshot_reason;
  if (!costmap_adapter_.snapshot(
      node->now().seconds(), snap, map_version, &snapshot_reason))
  {
    throw nav2_core::PlannerException(
            "YAstarGlobalPlanner: costmap snapshot failed: " + snapshot_reason);
  }

  // YAstar 6 参 setMap 要求 0 = 可行 / 1 = 阻挡；未知格是否算障碍由参数决定。
  std::vector<std::int8_t> mask = snap.buildBinaryMask(treat_unknown_as_obstacle_);

  YAstar planner;
  // 只能用 6 参重载：0 = 可行、非 0 = 占用，且同时设置 mapping / originPos。
  // 3 参 u_char* 重载语义相反（0 = 障碍），且不更新 resolution / 原点。
  planner.setMap(
    snap.sizeX(), snap.sizeY(), static_cast<float>(snap.resolution()),
    static_cast<float>(snap.originX()), static_cast<float>(snap.originY()), mask);
  // setMaskNumLayers 会按 occMap 尺寸重建掩码，必须在 setMap 之后。
  // 上游 main.cpp:96 固定 4 层；本仓库不接动态 Mask，空层不影响静态图搜索。
  planner.setMaskNumLayers(mask_num_layers_);
  // 上游 main.cpp:109 的人工势场：cost = 1 + 0.5/(0.1+d)。
  planner.setCostField(
    cost_inflate_radius_,
    [](float x) {return 0.5f / (0.1f + x);});
  planner.initCostMap();

  const auto resolved_start = nearestFreePoint(
    snap, Eigen::Vector2f(start.pose.position.x, start.pose.position.y), save_point_max_radius_,
    treat_unknown_as_obstacle_);
  if (!resolved_start) {
    throw nav2_core::PlannerException(
            "YAstarGlobalPlanner: no free start within configured tolerance");
  }
  const Eigen::Vector2f requested_goal(goal.pose.position.x, goal.pose.position.y);
  const auto resolved_goal = stable_goal_.resolve(
    snap, requested_goal, goal_snap_max_radius_, treat_unknown_as_obstacle_, goal_recovery_radius_);
  if (!resolved_goal) {
    throw nav2_core::PlannerException(
            "YAstarGlobalPlanner: goal unavailable at (" + std::to_string(
              requested_goal.x()) + ", " +
            std::to_string(requested_goal.y()) + "), goal_snap_max_radius=" +
            std::to_string(goal_snap_max_radius_) + " m");
  }
  const Eigen::Vector2f s = *resolved_start;
  const Eigen::Vector2f g = *resolved_goal;
  setup_ms = (clock_->now() - t_begin).seconds() * 1000.0;
  const auto t_search = clock_->now();

  // 使用快照判为自由的同一格中心搜索，避免 YAstar 的 float 除法将边界点舍入到邻格。
  const auto cell_center = [&snap](const Eigen::Vector2f & point) {
    int i, j;
    double x, y;
    snap.worldToCell(point.x(), point.y(), i, j);
    snap.cellToWorld(i, j, x, y);
    return Eigen::Vector2f(x, y);
  };
  std::vector<Eigen::Vector2f> path = planner.search(cell_center(s), cell_center(g));
  search_ms = (clock_->now() - t_search).seconds() * 1000.0;

  if (debug_timing_) {
    RCLCPP_INFO(
      node->get_logger(),
      "YAstarGlobalPlanner 计时: 转换+初始化=%.2f 吸附+搜索=%.2f 总=%.2f ms",
      setup_ms, search_ms, (clock_->now() - t_begin).seconds() * 1000.0);
  }

  // Humble 的 createPlan 没有 cancel_checker 参数，取消由 planner_server 在
  // 动作层处理；这里不做主动取消检查。
  // 上游 main.cpp:133-134：搜索后只做 DP 化简 + 直线化简，不加密、不回退。
  path = nav2PathFromYastar(snap, path, s, g, treat_unknown_as_obstacle_);
  // 上游 main.cpp 在 search() 之后先判 empty 再 simplify；这里必须保留同样的
  // 前置条件：vendored simplifyPath() 为空时会读 path[0]（越界）。
  if (path.size() < 2) {
    throw nav2_core::PlannerException(
            "YAstarGlobalPlanner: no path between free cells, map_version=" + std::to_string(map_version) +
            ", start=(" + std::to_string(s.x()) + "," + std::to_string(s.y()) +
            "), goal=(" + std::to_string(g.x()) + "," + std::to_string(g.y()) + ")");
  }
  path = planner.simplifyPath(path, simplify_epsilon_);
  path = planner.simplifyPathHypot(path);
  if (path.size() < 2) {
    throw nav2_core::PlannerException(
            "YAstarGlobalPlanner: simplification returned a degenerate path");
  }
  // 搜索势场会对整段窄通道累加靠墙代价。起终点就在洞两侧时比较可停车的直接通路。
  const auto length = [](const auto & points) {
    float sum = 0.0f;
    for (size_t i = 1; i < points.size(); ++i) {sum += (points[i] - points[i - 1]).norm();}
    return sum;
  };
  if (costmap_ros_->getGlobalFrameID() == "map") {
    for (const auto & lane : passages_) {
      const auto a = lane.project(s.cast<double>()), b = lane.project(g.cast<double>());
      const bool forward = b.x() > a.x();
      const auto from = forward ? a : b, to = forward ? b : a;
      // 远距离全场选路仍由图搜索决定。
      if (from.x() > lane.portal_begin || to.x() < lane.portal_end ||
        from.x() < lane.wall_begin - 2.0 || to.x() > lane.wall_end + 2.0 ||
        std::max(std::abs(from.y()), std::abs(to.y())) > 2.0 * lane.half_width) {continue;}
      const double pad = costmap_ros_->getRobotRadius();
      const auto entry = lane.point(std::max(from.x(), lane.wall_begin - pad)).cast<float>().eval();
      const auto exit = lane.point(std::min(to.x(), lane.wall_end + pad)).cast<float>().eval();
      std::vector<Eigen::Vector2f> candidate{s, forward ? entry : exit, forward ? exit : entry, g};
      candidate.erase(std::unique(candidate.begin(), candidate.end(), [](const auto & x, const auto & y) {
        return (x - y).squaredNorm() < 1e-10f;
      }), candidate.end());
      if (length(candidate) < length(path) && srm27_map_core::pathIsFree(snap, candidate, true)) {
        path = std::move(candidate);
      }
    }
  }
  return toPath(
    path, costmap_ros_->getGlobalFrameID(), node->now(), orientation_mode_);
}

}  // namespace srm27_nav_planner

// 必须在 namespace 之外（与 srm27_minco_controller.cpp:2015 的写法一致）。
PLUGINLIB_EXPORT_CLASS(srm27_nav_planner::YAstarGlobalPlanner, nav2_core::GlobalPlanner)
