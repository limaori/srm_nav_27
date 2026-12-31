// Copyright 2026 SRM27 Navigation Team
// Licensed under the Apache License, Version 2.0.

#pragma once

#include <Eigen/Core>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "srm27_map_core/grid_snapshot.hpp"

namespace srm27_map_adapter
{
// A static, footprint-inflated reference for straight through-pose legs.
// Also useful for comparing lane widths without including passing cars.
// Independent collision checks always use the live costmaps.
class StaticReference
{
public:
  using Map = nav_msgs::msg::OccupancyGrid;
  using Grid = std::shared_ptr<const srm27_map_core::GridSnapshot>;

  template <class Node>
  void configure(Node & node, double clearance)
  {
    reset();
    if (clearance == 0.0) {
      return;
    }
    if (!std::isfinite(clearance) || clearance < 0.0) {
      throw std::invalid_argument("static_reference_clearance must be finite and nonnegative");
    }
    // Capture the storage, not the plugin. A late callback from a previous
    // lifecycle must not be able to overwrite a newly configured view.
    grid_ = std::make_shared<Grid>();
    subscription_ = node.template create_subscription<Map>(
      "map", rclcpp::QoS(1).reliable().transient_local(),
      [slot = grid_, clearance](Map::ConstSharedPtr msg) {
        std::atomic_store(slot.get(), build(*msg, clearance));
      });
  }

  void reset()
  {
    subscription_.reset();
    grid_.reset();
  }

  static Grid build(const Map & map, double clearance);

  Grid snapshot(const std::string & frame) const
  {
    return frame == "map" && grid_ ? std::atomic_load(grid_.get()) : Grid{};
  }

  Grid covering(const std::string & frame, const std::vector<Eigen::Vector2f> & path) const;

private:
  std::shared_ptr<Grid> grid_;
  rclcpp::Subscription<Map>::SharedPtr subscription_;
};
}  // namespace srm27_map_adapter
