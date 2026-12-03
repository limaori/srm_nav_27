// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace srm27_nav_costmap
{

// 在实体侧壁间用已对齐的底盘矩形计算中心可达空间。静态及实时致命格均参加检查。
class PassageLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("lanes", rclcpp::ParameterValue(std::vector<double>{}));
    declareParameter("half_extent", rclcpp::ParameterValue(0.32));
    declareParameter("enabled", rclcpp::ParameterValue(true));
    const auto lanes = node->get_parameter(getFullName("lanes")).as_double_array();
    half_extent_ = node->get_parameter(getFullName("half_extent")).as_double();
    enabled_ = node->get_parameter(getFullName("enabled")).as_bool();
    if (lanes.size() % 4 != 0 || !std::isfinite(half_extent_) || half_extent_ <= 0.0) {
      throw std::invalid_argument("狗洞代价层参数无效");
    }
    for (std::size_t i = 0; i < lanes.size(); i += 4) {
      if (!std::all_of(lanes.begin() + i, lanes.begin() + i + 4,
          [](double value) {return std::isfinite(value);}) ||
        lanes[i] >= lanes[i + 1] || lanes[i + 3] <= 0.0)
      {
        throw std::invalid_argument("狗洞区间无效");
      }
      passages_.push_back({lanes[i], lanes[i + 1], lanes[i + 2], lanes[i + 3]});
    }
    current_ = true;
  }

  bool isClearable() override {return false;}
  void reset() override {current_ = false;}

  void updateBounds(
    double, double, double, double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    if (!enabled_ || passages_.empty()) {return;}
    auto include_previous_passage_cells = [&]() {
        *min_x = std::min(*min_x, bounds_[0]);
        *min_y = std::min(*min_y, bounds_[1]);
        *max_x = std::max(*max_x, bounds_[2]);
        *max_y = std::max(*max_y, bounds_[3]);
      };
    if (pose_valid_) {include_previous_passage_cells();}
    try {
      const auto pose = tf_->lookupTransform(
        layered_costmap_->getGlobalFrameID(), "map", tf2::TimePointZero);
      translation_x_ = pose.transform.translation.x;
      translation_y_ = pose.transform.translation.y;
      const double yaw = tf2::getYaw(pose.transform.rotation);
      cos_ = std::cos(yaw);
      sin_ = std::sin(yaw);
      pose_valid_ = true;
    } catch (const tf2::TransformException &) {
      // TF 丢失时保留其他层生成的圆形包络。
      pose_valid_ = false;
      return;
    }

    const double inf = std::numeric_limits<double>::infinity();
    bounds_ = {inf, inf, -inf, -inf};
    for (const auto & lane : passages_) {
      for (double x : {lane[0], lane[1]}) {
        for (double y : {lane[2] - lane[3], lane[2] + lane[3]}) {
          const double wx = cos_ * x - sin_ * y + translation_x_;
          const double wy = sin_ * x + cos_ * y + translation_y_;
          bounds_[0] = std::min(bounds_[0], wx - half_extent_);
          bounds_[1] = std::min(bounds_[1], wy - half_extent_);
          bounds_[2] = std::max(bounds_[2], wx + half_extent_);
          bounds_[3] = std::max(bounds_[3], wy + half_extent_);
        }
      }
    }
    include_previous_passage_cells();
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_x, int min_y, int max_x, int max_y) override
  {
    current_ = true;
    if (!enabled_ || !pose_valid_) {return;}
    constexpr auto occupied = nav2_costmap_2d::LETHAL_OBSTACLE;
    constexpr auto inflated = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    const double radius = half_extent_ * (std::abs(cos_) + std::abs(sin_));
    const int cells = static_cast<int>(std::floor(radius / master.getResolution() + 0.5));
    const int width = master.getSizeInCellsX();
    const int height = master.getSizeInCellsY();
    for (int j = min_y; j < max_y; ++j) {
      for (int i = min_x; i < max_x; ++i) {
        const auto cost = master.getCost(i, j);
        if (cost >= occupied) {continue;}
        double wx, wy;
        master.mapToWorld(i, j, wx, wy);
        wx -= translation_x_;
        wy -= translation_y_;
        const double x = cos_ * wx + sin_ * wy;
        const double y = -sin_ * wx + cos_ * wy;
        const bool in_passage = std::any_of(passages_.begin(), passages_.end(), [x, y](const auto & lane) {
          return x >= lane[0] && x <= lane[1] && std::abs(y - lane[2]) <= lane[3];
        });
        if (!in_passage) {continue;}

        bool clear = i >= cells && j >= cells && i + cells < width && j + cells < height;
        for (int row = j - cells; clear && row <= j + cells; ++row) {
          for (int col = i - cells; col <= i + cells; ++col) {
            if (master.getCost(col, row) >= occupied) {
              clear = false;
              break;
            }
          }
        }
        master.setCost(i, j, clear ? std::min(cost, static_cast<unsigned char>(inflated - 1)) : inflated);
      }
    }
  }

private:
  // 每组为沿 map X 轴的起止、中心线 Y 和中心格处理半宽。
  std::vector<std::array<double, 4>> passages_;
  std::array<double, 4> bounds_{};
  double half_extent_{0.32};
  double translation_x_{0.0}, translation_y_{0.0};
  double cos_{1.0}, sin_{0.0};
  bool pose_valid_{false};
};

}  // namespace srm27_nav_costmap

PLUGINLIB_EXPORT_CLASS(srm27_nav_costmap::PassageLayer, nav2_costmap_2d::Layer)
