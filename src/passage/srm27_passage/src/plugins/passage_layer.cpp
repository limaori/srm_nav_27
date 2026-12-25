// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "srm27_costmap_plugins/layers/intensity_voxel_layer.hpp"
#include "srm27_passage/passage.hpp"
#include "srm27_passage/passage_walls.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace srm27_passage
{

class PassageLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("model", rclcpp::ParameterValue(std::vector<double>{}));
    declareParameter("half_size", rclcpp::ParameterValue(std::vector<double>{0.32, 0.32}));
    declareParameter("static_half_width", rclcpp::ParameterValue(0.0));
    declareParameter("corner_cut", rclcpp::ParameterValue(0.0));
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("route_exclusion", rclcpp::ParameterValue(false));
    passages_ = parsePassages(
      node->get_parameter(getFullName("model")).as_double_array());
    const auto size = node->get_parameter(getFullName("half_size")).as_double_array();
    if (size.size() != 2 || !std::all_of(size.begin(), size.end(), [](double value) {
        return std::isfinite(value) && value > 0.0 && value <= 1.0;
      }))
    {
      throw std::invalid_argument("通道足迹半尺寸无效");
    }
    half_size_ = {size[0], size[1]};
    static_half_width_ = node->get_parameter(getFullName("static_half_width")).as_double();
    if (!std::isfinite(static_half_width_) || static_half_width_ < 0.0) {
      throw std::invalid_argument("标定侧壁半宽无效");
    }
    corner_cut_ = node->get_parameter(getFullName("corner_cut")).as_double();
    if (!std::isfinite(corner_cut_) || corner_cut_ < 0.0 || corner_cut_ >= half_size_.minCoeff()) {
      throw std::invalid_argument("通道足迹切角无效");
    }
    enabled_ = node->get_parameter(getFullName("enabled")).as_bool();
    excluded_until_.resize(passages_.size());
    if (node->get_parameter(getFullName("route_exclusion")).as_bool()) {
      // 代价图位于车名下的子命名空间，控制器在车名下发布封路通知。
      const std::string costmap_ns = node->get_namespace();
      const auto topic = costmap_ns.substr(0, costmap_ns.rfind('/')) + "/passage/blocked_lane";
      exclusion_sub_ = node->create_subscription<std_msgs::msg::UInt32>(
        topic, rclcpp::QoS(10), [this](std_msgs::msg::UInt32::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(exclusion_mutex_);
          if (msg->data < excluded_until_.size()) {
            excluded_until_[msg->data] = std::chrono::steady_clock::now() + std::chrono::seconds(12);
          }
        });
    }
    current_ = true;
  }

  bool isClearable() override {return false;}
  void reset() override {current_ = false;}

  void updateBounds(
    double robot_x, double robot_y, double, double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    if (!enabled_ || passages_.empty()) {
      return;
    }
    robot_position_ = {robot_x, robot_y};
    const auto include = [&]() {
        *min_x = std::min(*min_x, bounds_[0]);
        *min_y = std::min(*min_y, bounds_[1]);
        *max_x = std::max(*max_x, bounds_[2]);
        *max_y = std::max(*max_y, bounds_[3]);
      };
    if (pose_valid_) {
      include();
    }
    try {
      const auto pose = tf_->lookupTransform(
        layered_costmap_->getGlobalFrameID(), "map", tf2::TimePointZero);
      translation_ = {pose.transform.translation.x, pose.transform.translation.y};
      const double yaw = tf2::getYaw(pose.transform.rotation);
      rotation_ = Eigen::Rotation2Dd(yaw);
      pose_valid_ = translation_.allFinite() && std::isfinite(yaw);
    } catch (const tf2::TransformException &) {
      pose_valid_ = false;
    }
    if (!pose_valid_) {
      return;
    }

    const double inf = std::numeric_limits<double>::infinity();
    const double radius = half_size_.norm();
    const double padding = transitionPadding(layered_costmap_->getCostmap()->getResolution());
    bounds_ = {inf, inf, -inf, -inf};
    for (const auto & lane : passages_) {
      for (double s : {-padding, lane.length + padding}) {
        for (double l : {-lane.half_width, lane.half_width}) {
          const Eigen::Vector2d world = rotation_ * lane.point(s, l) + translation_;
          bounds_[0] = std::min(bounds_[0], world.x() - radius);
          bounds_[1] = std::min(bounds_[1], world.y() - radius);
          bounds_[2] = std::max(bounds_[2], world.x() + radius);
          bounds_[3] = std::max(bounds_[3], world.y() + radius);
        }
      }
    }
    include();
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_x, int min_y, int max_x, int max_y) override
  {
    current_ = true;
    if (!enabled_ || !pose_valid_) {
      return;
    }
    std::lock_guard<std::mutex> lock(exclusion_mutex_);
    const auto now = std::chrono::steady_clock::now();
    constexpr auto lethal = nav2_costmap_2d::LETHAL_OBSTACLE;
    constexpr auto inflated = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    const double cell_size = master.getResolution();
    const double half_cell = cell_size * 0.5;
    const double padding = transitionPadding(cell_size);
    const int cells = static_cast<int>(std::ceil(half_size_.norm() / cell_size + 0.5));
    using GridLock = std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t>;
    GridLock prior_lock, observation_lock;
    std::shared_ptr<nav2_costmap_2d::CostmapLayer> prior, observed;
    std::vector<std::optional<double>> observed_shift(passages_.size());
    // Both costmaps need the same surveyed-wall correction.  The global layer
    // additionally owns the blocked-lane subscription, but the local rolling
    // map must still separate passage side walls from obstacles in the swept
    // body corridor or its ESDF will reject every centerline trajectory.
    for (const auto & layer : *layered_costmap_->getPlugins()) {
      const auto name = layer->getName();
      const auto kind = name.substr(name.rfind('.') + 1);
      if (kind == "static_layer") {
        prior = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(layer);
      } else if (kind == "intensity_voxel_layer") {
        observed = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(layer);
      } else if (kind != "inflation_layer" && layer.get() != this) {
        prior.reset();
        observed.reset();
        break;
      }
    }
    if (prior && observed && static_half_width_ > 0.0) {
      prior_lock = GridLock(*prior->getMutex());
      observation_lock = GridLock(*observed->getMutex());
      for (std::size_t k = 0; k < passages_.size(); ++k) {
        observed_shift[k] = wallShift(passages_[k], *prior, *observed, cell_size);
      }
    }
    for (int j = min_y; j < max_y; ++j) {
      for (int i = min_x; i < max_x; ++i) {
        const auto cost = master.getCost(i, j);
        if (cost == nav2_costmap_2d::NO_INFORMATION) {
          continue;
        }
        double wx, wy;
        master.mapToWorld(i, j, wx, wy);
        const Eigen::Vector2d world(wx, wy);
        const Eigen::Vector2d point = rotation_.inverse() * (world - translation_);
        for (std::size_t k = 0; k < passages_.size(); ++k) {
          const auto & lane = passages_[k];
          if (!lane.contains(point, padding)) {
            continue;
          }
          const auto sl = lane.project(point);
          const bool excluded = now < excluded_until_[k] &&
            sl.x() >= lane.portal_begin - cell_size && sl.x() <= lane.portal_end + cell_size;
          if (excluded) {
            master.setCost(i, j, lethal);
            break;
          }
          const Eigen::Vector2d axis = rotation_ * lane.axis;
          if (prior && observed && (observed_shift[k] || static_half_width_ > 0.0) &&
            std::abs(sl.y()) <= half_size_.y() * 0.5) {
            const Eigen::Vector2d normal(-axis.y(), axis.x());
            const auto * lidar_layer =
              dynamic_cast<const srm27_nav_costmap::IntensityVoxelLayer *>(observed.get());
            const double shift = observed_shift[k].value_or(0.0);
            const bool clear = footprintClear(*prior, world, axis, true, &lane) &&
              footprintClear(*observed, world + shift * normal, axis, false, &lane, lidar_layer, shift);
            if (clear || cost != lethal) {
              master.setCost(i, j, clear ? std::min(cost, static_cast<unsigned char>(inflated - 1)) :
                inflated);
            }
            break;
          }
          if (cost == lethal) {
            break;
          }
          bool clear = true;
          for (int dy = -cells; clear && dy <= cells; ++dy) {
            for (int dx = -cells; dx <= cells; ++dx) {
              if (!intersectsCell(
                  Eigen::Vector2d(dx * cell_size, dy * cell_size), axis, half_size_, half_cell,
                  Eigen::Vector2d::Zero(), corner_cut_))
              {
                continue;
              }
              const int col = i + dx, row = j + dy;
              if (col < 0 || row < 0 || col >= static_cast<int>(master.getSizeInCellsX()) ||
                row >= static_cast<int>(master.getSizeInCellsY()) ||
                master.getCost(col, row) >= lethal)
              {
                clear = false;
                break;
              }
            }
          }
          master.setCost(
            i, j, clear ? std::min(cost, static_cast<unsigned char>(inflated - 1)) : inflated);
          break;
        }
      }
    }
  }

private:
  std::optional<double> wallShift(
    const Passage & lane, const nav2_costmap_2d::Costmap2D & prior,
    const nav2_costmap_2d::Costmap2D & observed, double resolution) const
  {
    // 覆盖 terrain_map_ext 的 10 m 观测范围：车辆在 1.3~10 m 外接近通道时若 ZLIO 存在数厘米横向漂移，
    // 同样需通过两侧对称墙截面估计横向偏移，避免全局代价图误将畅通通道标为 253 引发半路大绕行。
    const auto body = lane.project(rotation_.inverse() * (robot_position_ - translation_));
    const double clamped_s = std::clamp(body.x(), lane.wall_begin, lane.wall_end);
    if (std::hypot(body.x() - clamped_s, body.y()) > 10.5) {
      return std::nullopt;
    }
    const double span = lane.wall_end - lane.wall_begin;
    const double inner = std::min(0.25, 0.45 * span);
    const double section_offset = std::min(0.20, span / 3.0);
    const double start = lane.wall_begin + inner, end = lane.wall_end - inner;
    const double origin = std::clamp(body.x(), start, end);
    const Eigen::Vector2d axis = rotation_ * lane.axis;
    const double tolerance = 0.5 * lane.half_width;
    const double step = std::max(0.28, (end - start) / 6.0);
    for (int section = 0; section <= 6; ++section) {
      for (int side : {-1, 1}) {
        const auto center = rotation_ * lane.point(
          std::clamp(origin + section * side * step, start, end)) + translation_;
        const auto a = detectSideWalls(
          prior, center, axis, lane.half_width, half_size_.y(), resolution,
          nav2_costmap_2d::LETHAL_OBSTACLE, section_offset);
        const auto b = detectSideWalls(
          observed, center, axis, lane.half_width, half_size_.y(), tolerance,
          nav2_costmap_2d::LETHAL_OBSTACLE, section_offset);
        const auto match = matchSideWalls(a, b, 2.0 * resolution, tolerance);
        if (match && !match->single_wall) {
          return match->observed_shift - match->prior_shift;
        }
      }
    }
    return std::nullopt;
  }

  bool footprintClear(
    const nav2_costmap_2d::Costmap2D & grid, const Eigen::Vector2d & center,
    const Eigen::Vector2d & axis, bool unknown_blocks,
    const Passage * surveyed = nullptr,
    const srm27_nav_costmap::IntensityVoxelLayer * lidar_layer = nullptr,
    double observed_shift = 0.0) const
  {
    const double resolution = grid.getResolution();
    const double half_cell = 0.5 * resolution;
    const double radius = half_size_.norm() + half_cell;
    int left, right, bottom, top;
    grid.worldToMapNoBounds(center.x() - radius, center.y() - radius, left, bottom);
    grid.worldToMapNoBounds(center.x() + radius, center.y() + radius, right, top);
    if (left < 0 || bottom < 0 || right >= static_cast<int>(grid.getSizeInCellsX()) ||
      top >= static_cast<int>(grid.getSizeInCellsY()))
    {
      return false;
    }
    const Eigen::Vector2d normal(-axis.y(), axis.x());
    for (int row = bottom; row <= top; ++row) {
      for (int col = left; col <= right; ++col) {
        const auto cost = grid.getCost(col, row);
        if (cost != nav2_costmap_2d::LETHAL_OBSTACLE &&
          !(unknown_blocks && cost == nav2_costmap_2d::NO_INFORMATION))
        {
          continue;
        }
        double x, y;
        grid.mapToWorld(col, row, x, y);
        const Eigen::Vector2d cell_world(x, y);
        if (intersectsCell(
            cell_world - center, axis, half_size_, half_cell,
            Eigen::Vector2d::Zero(), corner_cut_))
        {
          if (surveyed && cost == nav2_costmap_2d::LETHAL_OBSTACLE) {
            const auto cell = surveyed->project(rotation_.inverse() * (cell_world - translation_));
            const auto body = surveyed->project(rotation_.inverse() * (center - translation_));
            if (lidar_layer) {
              // 全局代价图的实时体素层仅用于检测真正侵入通道中心走廊的动态障碍（如敌车/堵洞物）；
              // 远距离（5~10 m）斜视单壁遮挡时 wallShift 可能为空，纯 LIO 累积的 5~14 cm 横向/偏航漂移
              // 会让通道自身侧壁落入侧壁漂移带，不应在全局图上误封空通道引发半路大换边。
              // 近场物理防碰仍由 PassageExecutor 的实时制动扫掠与 passage/blocked_lane 闭环保障。
              const double cell_side = cell.y() - observed_shift;
              const double wall_end_pad = std::max(0.15, 1.5 * resolution);
              const double wall_core_half_width = std::max(0.18, surveyed->half_width - 0.14);
              const bool on_wall =
                cell.x() >= surveyed->wall_begin - wall_end_pad &&
                cell.x() <= surveyed->wall_end + wall_end_pad &&
                std::abs(cell_side) >= wall_core_half_width;
              if (on_wall) {
                const Eigen::Vector2d outward = std::copysign(1.0, cell_side) * normal;
                const auto * bounds = lidar_layer->observedBounds(
                  static_cast<unsigned int>(col), static_cast<unsigned int>(row));
                if (!bounds) {
                  continue;
                }
                const Eigen::Vector2d closest(
                  (*bounds)[outward.x() >= 0.0 ? 0 : 2], (*bounds)[outward.y() >= 0.0 ? 1 : 3]);
                const Eigen::Vector2d closest_map = rotation_.inverse() * (closest - translation_);
                const double closest_side =
                  std::abs(surveyed->project(closest_map).y() - observed_shift);
                if (closest_side >= wall_core_half_width) {
                  continue;
                }
              }
            } else if (
              static_half_width_ > 0.0 &&
              cell.x() >= surveyed->wall_begin - 0.5 * resolution &&
              cell.x() <= surveyed->wall_end + 0.5 * resolution &&
              std::abs(cell.y()) >= static_half_width_ - std::sqrt(2.0) * resolution &&
              std::abs(body.y()) + half_size_.y() < static_half_width_)
            {
              continue;
            }
          }
          return false;
        }
      }
    }
    return true;
  }

  double transitionPadding(double resolution) const
  {
    return half_size_.norm() - half_size_.x() + 2.0 * resolution;
  }

  std::vector<Passage> passages_;
  std::vector<std::chrono::steady_clock::time_point> excluded_until_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr exclusion_sub_;
  std::mutex exclusion_mutex_;
  std::array<double, 4> bounds_{};
  Eigen::Vector2d half_size_{0.32, 0.32};
  double corner_cut_{0.0};
  double static_half_width_{0.0};
  Eigen::Vector2d translation_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d robot_position_{Eigen::Vector2d::Zero()};
  Eigen::Rotation2Dd rotation_{0.0};
  bool pose_valid_{false};
};

}  // namespace srm27_passage

PLUGINLIB_EXPORT_CLASS(srm27_passage::PassageLayer, nav2_costmap_2d::Layer)
