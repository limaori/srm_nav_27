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

namespace srm27_nav_planner {

struct YAstarGlobalPlanner::SearchCache {
  YAstar planner;
  std::uint64_t occupancy_version{0};
  std::uint64_t raw_version{0};
};

void YAstarGlobalPlanner::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: unable to lock lifecycle node");
  }
  if (!costmap_ros) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: costmap_ros is null");
  }

  node_ = parent;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  plugin_name_ = name;
  clock_ = node->get_clock();
  declare_parameter_if_not_declared(
      node, "passage_model", rclcpp::ParameterValue(std::vector<double>{}));
  passages_ = srm27_passage::parsePassages(
      node->get_parameter("passage_model").as_double_array());
  declare_parameter_if_not_declared(node, plugin_name_ + ".reject_passage_detours",
                                    rclcpp::ParameterValue(false));
  reject_passage_detours_ =
      node->get_parameter(plugin_name_ + ".reject_passage_detours").as_bool();
  const auto reference_key = plugin_name_ + ".static_reference_clearance";
  declare_parameter_if_not_declared(node, reference_key, rclcpp::ParameterValue(0.0));
  static_reference_.configure(*node, node->get_parameter(reference_key).as_double());
  stable_goal_.reset();
  clearance_grid_ = srm27_map_core::GridSnapshot();
  search_cache_.reset();

  declare_parameter_if_not_declared(
      node, plugin_name_ + ".occupancy_threshold",
      rclcpp::ParameterValue(occupancy_threshold_));
  declare_parameter_if_not_declared(
      node, plugin_name_ + ".treat_unknown_as_obstacle",
      rclcpp::ParameterValue(treat_unknown_as_obstacle_));
  declare_parameter_if_not_declared(node, plugin_name_ + ".mask_num_layers",
                                    rclcpp::ParameterValue(mask_num_layers_));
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
      rclcpp::ParameterValue(std::string(
          srm27_nav_common::orientationModeName(orientation_mode_))));
  declare_parameter_if_not_declared(node, plugin_name_ + ".debug_timing",
                                    rclcpp::ParameterValue(debug_timing_));

  occupancy_threshold_ = static_cast<int>(
      node->get_parameter(plugin_name_ + ".occupancy_threshold").as_int());
  treat_unknown_as_obstacle_ =
      node->get_parameter(plugin_name_ + ".treat_unknown_as_obstacle")
          .as_bool();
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
  declare_parameter_if_not_declared(node,
                                    plugin_name_ + ".goal_recovery_radius",
                                    rclcpp::ParameterValue(0.0));
  goal_recovery_radius_ = static_cast<float>(
      node->get_parameter(plugin_name_ + ".goal_recovery_radius").as_double());
  orientation_mode_ = srm27_nav_common::parseOrientationMode(
      node->get_parameter(plugin_name_ + ".orientation_mode").as_string());
  debug_timing_ = node->get_parameter(plugin_name_ + ".debug_timing").as_bool();
  declare_parameter_if_not_declared(node, plugin_name_ + ".minimum_clearance",
                                    rclcpp::ParameterValue(0.0));
  minimum_clearance_ =
      node->get_parameter(plugin_name_ + ".minimum_clearance").as_double();
  if (!std::isfinite(minimum_clearance_) || minimum_clearance_ < 0.0) {
    throw nav2_core::PlannerException(
        "YAstar minimum_clearance must be finite and nonnegative");
  }

  srm27_map_adapter::CostmapConfig costmap_config;
  costmap_config.occupied_cost_threshold = occupancy_threshold_;
  std::string costmap_reason;
  if (!costmap_adapter_.configure(costmap_ros_, costmap_config,
                                  &costmap_reason)) {
    throw nav2_core::PlannerException("YAstarGlobalPlanner: costmap adapter: " +
                                      costmap_reason);
  }
  srm27_map_adapter::CostmapConfig passage_costmap_config;
  passage_costmap_config.occupied_cost_threshold =
      253; // >253 才阻挡（仅致命格）
  if (!passage_costmap_adapter_.configure(costmap_ros_, passage_costmap_config,
                                          &costmap_reason)) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: passage costmap adapter: " + costmap_reason);
  }

  if (mask_num_layers_ < 1) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: mask_num_layers must be >= 1");
  }
  if (cost_inflate_radius_ <= 0.0f || simplify_epsilon_ <= 0.0f) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: cost_inflate_radius / simplify_epsilon must be "
        "positive");
  }
  if (!std::isfinite(save_point_max_radius_) || save_point_max_radius_ < 0.0f ||
      !std::isfinite(goal_snap_max_radius_) || goal_snap_max_radius_ < 0.0f) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: save_point_max_radius and goal_snap_max_radius "
        "must be finite and nonnegative");
  }
  if (!std::isfinite(goal_recovery_radius_) || goal_recovery_radius_ < 0.0f ||
      goal_recovery_radius_ > goal_snap_max_radius_) {
    throw nav2_core::PlannerException("过洞恢复终点容差超出目标吸附范围");
  }
}

void YAstarGlobalPlanner::cleanup() {
  static_reference_.reset();
  search_cache_.reset();
  stable_goal_.reset();
  costmap_adapter_ = srm27_map_adapter::CostmapAdapter();
  passage_costmap_adapter_ = srm27_map_adapter::CostmapAdapter();
  costmap_ros_.reset();
  tf_.reset();
  node_.reset();
}

void YAstarGlobalPlanner::activate() { active_ = true; }

void YAstarGlobalPlanner::deactivate() {
  active_ = false;
  stable_goal_.reset();
}

nav_msgs::msg::Path
YAstarGlobalPlanner::createPlan(const geometry_msgs::msg::PoseStamped &start,
                                const geometry_msgs::msg::PoseStamped &goal) {
  if (!active_ || !costmap_ros_) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: plugin is not active");
  }
  auto node = node_.lock();
  if (!node) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: lifecycle node expired");
  }

  // A transient return must not move a through-pose or commit the whole
  // route to a side of a moving target. Only shortcut a surveyed, clear
  // straight leg. Real corners and passages still use the normal search.
  const std::vector<Eigen::Vector2f> leg{
      {static_cast<float>(start.pose.position.x), static_cast<float>(start.pose.position.y)},
      {static_cast<float>(goal.pose.position.x), static_cast<float>(goal.pose.position.y)}};
  const auto &frame = costmap_ros_->getGlobalFrameID();
  if (start.header.frame_id == frame && goal.header.frame_id == frame &&
      static_reference_.covering(frame, leg)) {
    return toPath(leg, frame, node->now(), orientation_mode_);
  }

  const auto t_begin = clock_->now();
  double setup_ms = 0.0, search_ms = 0.0;

  srm27_map_core::GridSnapshot snap;
  std::uint64_t map_version = 0;
  std::string snapshot_reason;
  if (!costmap_adapter_.snapshot(node->now().seconds(), snap, map_version,
                                 &snapshot_reason)) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: costmap snapshot failed: " + snapshot_reason);
  }

  if (minimum_clearance_ > 0.0) {
    srm27_map_core::GridSnapshot raw;
    std::uint64_t raw_version = 0;
    if (!passage_costmap_adapter_.snapshot(node->now().seconds(), raw,
                                           raw_version, &snapshot_reason)) {
      throw nav2_core::PlannerException(
          "YAstar failed to read raw obstacles for footprint checks");
    }
    if (!clearance_grid_.valid() || clearance_raw_version_ != raw_version ||
        clearance_occupancy_version_ != map_version) {
      if (!buildClearanceSearchGrid(raw, snap, minimum_clearance_,
                                    treat_unknown_as_obstacle_,
                                    clearance_grid_)) {
        throw nav2_core::PlannerException(
            "YAstar failed to build the footprint search grid");
      }
      clearance_raw_version_ = raw_version;
      clearance_occupancy_version_ = map_version;
    }
    snap = clearance_grid_;
  }

  const bool rebuild_search =
      !search_cache_ || search_cache_->occupancy_version != map_version ||
      search_cache_->raw_version != clearance_raw_version_;
  if (rebuild_search) {
    search_cache_ = std::make_shared<SearchCache>();
    auto &planner = search_cache_->planner;
    // YAstar 6 参 setMap 要求 0 = 可行 / 1 = 阻挡。
    auto mask = snap.buildBinaryMask(treat_unknown_as_obstacle_);
    // 只能用 6 参重载：0 = 可行、非 0 = 占用，且同时设置 mapping / originPos。
    // 3 参 u_char* 重载语义相反（0 = 障碍），且不更新 resolution / 原点。
    planner.setMap(snap.sizeX(), snap.sizeY(),
                   static_cast<float>(snap.resolution()),
                   static_cast<float>(snap.originX()),
                   static_cast<float>(snap.originY()), mask);
    // setMaskNumLayers 会按 occMap 尺寸重建掩码，必须在 setMap 之后。
    // 上游 main.cpp:96 固定 4 层；本仓库不接动态 Mask，空层不影响静态图搜索。
    planner.setMaskNumLayers(mask_num_layers_);
    // 上游 main.cpp:109 的人工势场：cost = 1 + 0.5/(0.1+d)。
    planner.setCostField(cost_inflate_radius_,
                         [radius = cost_inflate_radius_](float distance) {
                           return yastarObstaclePenalty(distance, radius);
                         });
    planner.initCostMap();
    search_cache_->occupancy_version = map_version;
    search_cache_->raw_version = clearance_raw_version_;
  }
  auto &planner = search_cache_->planner;

  const auto resolved_start = nearestFreePoint(
      snap, Eigen::Vector2f(start.pose.position.x, start.pose.position.y),
      save_point_max_radius_, treat_unknown_as_obstacle_);
  if (!resolved_start) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: no free start within configured tolerance");
  }
  const Eigen::Vector2f requested_goal(goal.pose.position.x,
                                       goal.pose.position.y);
  const auto resolved_goal =
      stable_goal_.resolve(snap, requested_goal, goal_snap_max_radius_,
                           treat_unknown_as_obstacle_, goal_recovery_radius_);
  if (!resolved_goal) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: goal unavailable at (" +
        std::to_string(requested_goal.x()) + ", " +
        std::to_string(requested_goal.y()) + "), goal_snap_max_radius=" +
        std::to_string(goal_snap_max_radius_) + " m");
  }
  const Eigen::Vector2f s = *resolved_start;
  const Eigen::Vector2f g = *resolved_goal;
  setup_ms = (clock_->now() - t_begin).seconds() * 1000.0;
  const auto t_search = clock_->now();

  // 使用快照判为自由的同一格中心搜索，避免 YAstar 的 float
  // 除法将边界点舍入到邻格。
  const auto cell_center = [&snap](const Eigen::Vector2f &point) {
    int i, j;
    double x, y;
    snap.worldToCell(point.x(), point.y(), i, j);
    snap.cellToWorld(i, j, x, y);
    return Eigen::Vector2f(x, y);
  };
  std::vector<Eigen::Vector2f> path =
      planner.search(cell_center(s), cell_center(g), true);
  search_ms = (clock_->now() - t_search).seconds() * 1000.0;

  // A tunnel can be represented by lethal side-wall cells in the normal
  // planning grid. In that case YAstar has no graph connection even though
  // the passage controller can safely drive the calibrated centerline. Build
  // the same centerline candidate used by the post-search passage refinement
  // before reporting a planning failure. This keeps Nav2 from issuing
  // stop_all while the passage executor is aligning and turning.
  if (path.empty() && costmap_ros_->getGlobalFrameID() == "map" && !passages_.empty()) {
    srm27_map_core::GridSnapshot passage_snap;
    std::uint64_t passage_version = 0;
    std::string passage_reason;
    if (passage_costmap_adapter_.snapshot(
          node->now().seconds(), passage_snap, passage_version, &passage_reason)) {
      for (const auto &lane : passages_) {
        const auto a = lane.project(s.cast<double>());
        const auto b = lane.project(g.cast<double>());
        if (!a.allFinite() || !b.allFinite() || !lane.origin.allFinite() ||
            !lane.axis.allFinite() || !std::isfinite(lane.length) ||
            lane.length < 0.1 || !std::isfinite(lane.half_width) ||
            lane.half_width <= 0.0 || !std::isfinite(lane.wall_begin) ||
            !std::isfinite(lane.wall_end) || !std::isfinite(lane.portal_begin) ||
            !std::isfinite(lane.portal_end) || lane.wall_begin > lane.portal_begin ||
            lane.portal_begin < 0.0 || lane.portal_begin >= lane.portal_end ||
            lane.portal_end > lane.wall_end || lane.portal_end > lane.length) {
          continue;
        }
        const bool forward = b.x() >= a.x();
        const auto from = forward ? a : b;
        const auto to = forward ? b : a;
        if (from.x() >= lane.portal_begin || to.x() <= lane.portal_end ||
            std::max(std::abs(from.y()), std::abs(to.y())) > 2.0 * lane.half_width) {
          continue;
        }
        const double entry_s = std::max(from.x(), lane.wall_begin - 0.50);
        const double exit_s = std::min(to.x(), lane.wall_end + 0.50);
        if (!std::isfinite(entry_s) || !std::isfinite(exit_s) || exit_s <= entry_s) {
          continue;
        }
        const auto entry = lane.point(entry_s);
        const auto exit = lane.point(exit_s);
        std::vector<Eigen::Vector2f> candidate{
            s, (forward ? entry : exit).cast<float>(),
            (forward ? exit : entry).cast<float>(), g};
        candidate.erase(std::unique(candidate.begin(), candidate.end(),
                                    [](const auto &x, const auto &y) {
                                      return x.allFinite() && y.allFinite() &&
                                             (x - y).squaredNorm() < 1e-10f;
                                    }),
                        candidate.end());
        if (candidate.size() >= 2 &&
            srm27_map_core::pathIsFree(passage_snap, candidate, true)) {
          path = std::move(candidate);
          RCLCPP_WARN(
              node->get_logger(),
              "YAstar: 普通栅格无连通路径，已启用通道中心线兜底 lane=%zu",
              static_cast<std::size_t>(&lane - passages_.data()));
          break;
        }
      }
    } else {
      RCLCPP_WARN_THROTTLE(
          node->get_logger(), *node->get_clock(), 5000,
          "YAstar: 通道中心线兜底快照失败: %s", passage_reason.c_str());
    }
  }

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
        "YAstarGlobalPlanner: no path between free cells, map_version=" +
        std::to_string(map_version) + ", start=(" + std::to_string(s.x()) +
        "," + std::to_string(s.y()) + "), goal=(" + std::to_string(g.x()) +
        "," + std::to_string(g.y()) + ")");
  }
  path = planner.simplifyPath(path, simplify_epsilon_);
  path = planner.simplifyPathHypot(path);
  if (path.size() < 2) {
    throw nav2_core::PlannerException(
        "YAstarGlobalPlanner: simplification returned a degenerate path");
  }
  // 搜索势场会对整段窄通道累加靠墙代价。只要起终点确实位于洞口两侧，
  // 就优先使用通道中心线；起终点可以离墙段很远，不能把绝对距离限制在
  // wall_[begin,end] 附近，否则“车在洞前、目标在洞后”的正常用法永远不会触发。
  if (costmap_ros_->getGlobalFrameID() == "map") {
    srm27_map_core::GridSnapshot passage_snap;
    bool passage_snapshot_attempted = false;
    bool passage_snapshot_ready = false;
    for (const auto &lane : passages_) {
      // passage_model 是导航安全模型，不能让它参与 YAstar 的栅格搜索；这里只在
      // 搜索完成后把穿越该通道的路线钉到中心线上。所有几何量先做有限值检查，
      // 避免坏参数/边界值把 planner_server 带进未定义行为。
      const auto a = lane.project(s.cast<double>()),
                 b = lane.project(g.cast<double>());
      if (!a.allFinite() || !b.allFinite() || !lane.origin.allFinite() ||
          !lane.axis.allFinite() || !std::isfinite(lane.length) ||
          lane.length < 0.1 || !std::isfinite(lane.half_width) ||
          lane.half_width <= 0.0 || !std::isfinite(lane.wall_begin) ||
          !std::isfinite(lane.wall_end) || !std::isfinite(lane.portal_begin) ||
          !std::isfinite(lane.portal_end) ||
          lane.wall_begin > lane.portal_begin || lane.portal_begin < 0.0 ||
          lane.portal_begin >= lane.portal_end ||
          lane.portal_end > lane.wall_end || lane.portal_end > lane.length) {
        RCLCPP_WARN(node->get_logger(), "YAstar: 忽略非法 passage_model 几何");
        continue;
      }
      const bool forward = b.x() >= a.x();
      const auto from = forward ? a : b, to = forward ? b : a;
      // 起点必须在入口前，终点必须在出口后。不要用 wall_begin/wall_end
      // 限制起终点距离：它们描述的是通道自身的侧壁范围，不是目标点的
      // 有效范围；例如本场景的目标通常在 x=8 m，而洞的 wall_end 只有 1 m。
      // 横向仍保留“明显不在该通道附近”过滤，避免任意跨场景目标被强制
      // 拉到这条通道。
      if (from.x() >= lane.portal_begin || to.x() <= lane.portal_end ||
          std::max(std::abs(from.y()), std::abs(to.y())) >
              2.0 * lane.half_width) {
        continue;
      }
      // 在整段侧壁之前归中，给约 0.74 m 长的车体留出对齐距离。
      // 只钉住横梁截面会让前端轨迹斜切侧壁入口。
      const double entry_s = std::max(from.x(), lane.wall_begin - 0.50);
      const double exit_s = std::min(to.x(), lane.wall_end + 0.50);
      if (!std::isfinite(entry_s) || !std::isfinite(exit_s) ||
          exit_s <= entry_s) {
        continue;
      }
      const auto entry_d = lane.point(entry_s);
      const auto exit_d = lane.point(exit_s);
      if (!entry_d.allFinite() || !exit_d.allFinite()) {
        continue;
      }
      // 通道中心线检查使用只把致命格当障碍的快照。通行层已经用真实矩形
      // 车体足迹核算过通道；若仍用常规 252 阈值，车辆圆半径膨胀出来的 253
      // 会把整条通道判成障碍，洞前刚看到侧壁/洞顶时就会退回绕行。
      if (!passage_snapshot_attempted) {
        passage_snapshot_attempted = true;
        std::uint64_t passage_version = 0;
        std::string passage_reason;
        passage_snapshot_ready = passage_costmap_adapter_.snapshot(
            node->now().seconds(), passage_snap, passage_version,
            &passage_reason);
        if (!passage_snapshot_ready) {
          RCLCPP_WARN_THROTTLE(
              node->get_logger(), *node->get_clock(), 5000,
              "YAstar: 通道中心线宽松快照失败，退回常规地图: %s",
              passage_reason.c_str());
        }
      }
      std::vector<Eigen::Vector2f> candidate{
          s, (forward ? entry_d : exit_d).cast<float>(),
          (forward ? exit_d : entry_d).cast<float>(), g};
      candidate.erase(std::unique(candidate.begin(), candidate.end(),
                                  [](const auto &x, const auto &y) {
                                    return x.allFinite() && y.allFinite() &&
                                           (x - y).squaredNorm() < 1e-10f;
                                  }),
                      candidate.end());
      // passage_model 的目的就是保证穿洞，不再用“候选路径必须更短”把 YAstar
      // 的绕行路线选回来；仍以栅格碰撞检查作为最后一道保险。通道中心线
      // 只需避开致命格，253 的圆半径膨胀带交给控制器/PassageExecutor 复核。
      const auto &passage_check = passage_snapshot_ready ? passage_snap : snap;
      if (candidate.size() >= 2 &&
          srm27_map_core::pathIsFree(passage_check, candidate, true)) {
        path = std::move(candidate);
        RCLCPP_DEBUG(node->get_logger(), "YAstar: passage 路径已锁定到中心线");
        break;
      }
    }
  }
  // Through-poses smoothing commits a single global route. A temporarily
  // blocked approach must not send it through a tunnel and back to the
  // initial side. Let the BT retry with the next costmap observation.
  if (reject_passage_detours_ && costmap_ros_->getGlobalFrameID() == "map") {
    for (const auto &lane : passages_) {
      if (isPassageDetour(lane, path)) {
        throw nav2_core::PlannerException(
            "YAstar: unexpected passage crossing on same-side waypoint leg");
      }
    }
  }
  return toPath(path, costmap_ros_->getGlobalFrameID(), node->now(),
                orientation_mode_);
}

} // namespace srm27_nav_planner

// 必须在 namespace 之外（与 srm27_minco_controller.cpp:2015 的写法一致）。
PLUGINLIB_EXPORT_CLASS(srm27_nav_planner::YAstarGlobalPlanner,
                       nav2_core::GlobalPlanner)
