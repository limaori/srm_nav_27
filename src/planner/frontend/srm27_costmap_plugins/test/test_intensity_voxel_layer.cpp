// Copyright 2026 SRM
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <fstream>
#include <sstream>
#include <limits>
#include <thread>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/observation.hpp"
#include "nav2_costmap_2d/observation_buffer.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "srm27_costmap_plugins/layers/intensity_voxel_layer.hpp"

namespace
{
class PersistentObstacleLayer : public nav2_costmap_2d::Layer
{
public:
  void reset() override {}
  bool isClearable() override { return false; }

  void onInitialize() override
  {
    enabled_ = true;
    current_ = true;
  }

  void updateBounds(
    double, double, double, double * min_x, double * min_y, double * max_x,
    double * max_y) override
  {
    *min_x = std::min(*min_x, obstacle_x_);
    *min_y = std::min(*min_y, obstacle_y_);
    *max_x = std::max(*max_x, obstacle_x_);
    *max_y = std::max(*max_y, obstacle_y_);
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int, int, int, int) override
  {
    unsigned int mx = 0, my = 0;
    if (master_grid.worldToMap(obstacle_x_, obstacle_y_, mx, my)) {
      master_grid.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

private:
  const double obstacle_x_{2.05};
  const double obstacle_y_{2.05};
};

class RosEnvironment : public ::testing::Environment
{
public:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
const bool registered = []() {
  ::testing::AddGlobalTestEnvironment(new RosEnvironment());
  return true;
}();

class IntensityVoxelLayerTest : public ::testing::Test
{
protected:
  void configure(
    bool _rolling = false, bool _persistent_obstacle = false, double _hold_time = 0.0,
    bool _footprint_clearing = false, int _min_points = 1, double _self_filter_radius = 0.0,
    int _mark_threshold = 0, bool _raw = false, double _resolution = 0.1,
    double _raw_min_height = 0.6, bool _low_terrain = false, int _neighbour_cells = 0)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("terrain.footprint_clearing_enabled", _footprint_clearing),
       rclcpp::Parameter("terrain.origin_z", 0.0),
       rclcpp::Parameter("terrain.min_obstacle_points", _min_points),
       rclcpp::Parameter("terrain.point_confirmation_radius_cells", _neighbour_cells),
       rclcpp::Parameter("terrain.mark_threshold", _mark_threshold),
       rclcpp::Parameter("terrain.self_filter_radius", _self_filter_radius),
       rclcpp::Parameter("terrain.hold_time", _hold_time),
       rclcpp::Parameter("terrain.z_resolution", _raw ? 0.1 : 0.05),
       rclcpp::Parameter("terrain.min_obstacle_height", _raw ? _raw_min_height : (_low_terrain ? -0.15 : 0.0)),
       rclcpp::Parameter("terrain.max_obstacle_height", _raw ? 1.5 : 2.0),
       rclcpp::Parameter("terrain.min_obstacle_intensity", _raw ? -3.4e38 : (_low_terrain ? 0.15 : 0.1)),
       rclcpp::Parameter("terrain.max_obstacle_intensity", _raw ? 3.4e38 : 2.0)});
    node_ = std::make_shared<nav2_util::LifecycleNode>("intensity_layer_test", "", options);
    tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    map_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", _rolling, false);
    map_->resizeMap(200, 200, _resolution, -5.0, -5.0);
    if (_footprint_clearing) {
      map_->setFootprint(nav2_costmap_2d::makeFootprintFromRadius(0.3));
    }
    if (_persistent_obstacle) {
      persistent_layer_ = std::make_shared<PersistentObstacleLayer>();
      map_->addPlugin(persistent_layer_);
      persistent_layer_->initialize(
        map_.get(), "persistent", tf_.get(), node_,
        node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
    }
    layer_ = std::make_shared<srm27_nav_costmap::IntensityVoxelLayer>();
    map_->addPlugin(layer_);
    layer_->initialize(
      map_.get(), "terrain", tf_.get(), node_,
      node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
  }

  void observe(float _x, float _y, float _z = 0.2F, float _intensity = 0.2F)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(1);
    *sensor_msgs::PointCloud2Iterator<float>(cloud, "x") = _x;
    *sensor_msgs::PointCloud2Iterator<float>(cloud, "y") = _y;
    *sensor_msgs::PointCloud2Iterator<float>(cloud, "z") = _z;
    *sensor_msgs::PointCloud2Iterator<float>(cloud, "intensity") = _intensity;
    nav2_costmap_2d::Observation observation(cloud, 10.0, 0.0);
    layer_->addStaticObservation(observation, true, false);
  }

  unsigned char cost(double _x, double _y)
  {
    unsigned int x = 0, y = 0;
    EXPECT_TRUE(map_->getCostmap()->worldToMap(_x, _y, x, y));
    return map_->getCostmap()->getCost(x, y);
  }

  std::shared_ptr<nav2_util::LifecycleNode> node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> map_;
  std::shared_ptr<PersistentObstacleLayer> persistent_layer_;
  std::shared_ptr<srm27_nav_costmap::IntensityVoxelLayer> layer_;
};
}  // namespace

TEST_F(IntensityVoxelLayerTest, DisappearedObservationClearsMasterCell)
{
  configure();
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  layer_->clearStaticObservations(true, false);
  map_->updateMap(0, 0, 0);
  unsigned int layer_x = 0, layer_y = 0;
  ASSERT_TRUE(layer_->worldToMap(2.05, 2.05, layer_x, layer_y));
  EXPECT_EQ(layer_->getCost(layer_x, layer_y), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, NewObservationElsewhereDoesNotLeaveOldObstacle)
{
  configure();
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  layer_->clearStaticObservations(true, false);
  observe(-2.05, -2.05);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(-2.05, -2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, RollingOriginStillClearsPreviousWorldLocation)
{
  configure(true);
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  layer_->clearStaticObservations(true, false);
  map_->updateMap(1.0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, DisablingLayerClearsItsPreviousBounds)
{
  configure();
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("terrain.enabled", false)).successful);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, DisappearedObservationDoesNotEraseOtherLayerObstacle)
{
  configure(false, true);
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  layer_->clearStaticObservations(true, false);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

// ---- hold_time（残影保持）：云台半视野自转时"看见一下又丢几秒"的补偿 ----

TEST_F(IntensityVoxelLayerTest, HoldTimeKeepsMarkAfterObservationStops)
{
  configure(false, false, 10.0);
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  // 视野转走：本周期没有任何观测，残影表必须把它留在图上。
  layer_->clearStaticObservations(true, false);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, HoldTimeExpiresMarkAfterDeadline)
{
  configure(false, false, 0.15);
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  layer_->clearStaticObservations(true, false);
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, HoldTimeSurvivesRollingWindowShift)
{
  configure(true, false, 10.0);
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  // 窗口向右滚动 1 m（10 格），残影键是世界格，障碍物必须还在原世界位置。
  layer_->clearStaticObservations(true, false);
  map_->updateMap(1.0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, HoldTimeDoesNotRecordObstacleInsideFootprint)
{
  configure(false, false, 10.0, true);
  observe(0.25, 0.0);   // 车体 footprint（半径 0.3 m）内
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(0.25, 0.0), nav2_costmap_2d::FREE_SPACE);  // 每周期被 footprint 清掉

  // 机器人让开这个格子：残影表里没有它，所以不会变成跟车的幽灵障碍。
  layer_->clearStaticObservations(true, false);
  map_->updateMap(1.0, 0, 0);
  EXPECT_EQ(cost(0.25, 0.0), nav2_costmap_2d::FREE_SPACE);

  // 车体外的障碍照常进残影表：丢观测后仍保持。
  observe(2.05, 2.05);
  map_->updateMap(1.0, 0, 0);
  ASSERT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  layer_->clearStaticObservations(true, false);
  map_->updateMap(1.0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

// ---- 2026-11-27：判定收紧（min_obstacle_points / self_filter_radius）----
//
// 背景：单点即障碍 + 车体原点附近不止回波，把"不该判定为障碍"的点也标成致命格。
// 两个参数默认值都与旧行为逐位一致（1 / 0），下面同时钉住"默认不变"和"收紧生效"。

TEST_F(IntensityVoxelLayerTest, DefaultSinglePointStillMarksObstacle)
{
  configure();
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, MinObstaclePointsRequiresMultipleHitsInOneUpdate)
{
  configure(false, false, 0.0, false, 3);
  observe(2.05, 2.05);
  observe(2.05, 2.05);          // 2 个点 < 3
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);

  // 同一周期内凑够 3 个点才标；不足 3 个点的格子保持自由。
  layer_->clearStaticObservations(true, false);
  map_->updateMap(0, 0, 0);
  observe(2.05, 2.05);
  observe(2.05, 2.05);
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, SelfFilterRadiusDropsRobotBodyReturns)
{
  configure(false, false, 0.0, false, 1, 0.45);
  observe(0.35, 0.0);   // 车体原点 0.35 m 内：自车回波，跳过
  observe(1.05, 0.0);   // 圆外：正常障碍
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(0.35, 0.0), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(1.05, 0.0), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, SelfFilterRadiusZeroKeepsOldBehaviour)
{
  configure();
  observe(0.35, 0.0);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(0.35, 0.0), nav2_costmap_2d::LETHAL_OBSTACLE);
}


TEST_F(IntensityVoxelLayerTest, PointCountDoesNotBypassHeightLayerThreshold)
{
  configure(false, false, 0.0, false, 3, 0.0, 1);
  for (int i = 0; i < 3; ++i) {
    observe(2.05, 2.05, 0.2);
  }
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);

  // Fourth point supplies the second height layer, after the count threshold.
  observe(2.05, 2.05, 0.3);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, HeightLayersDoNotBypassPointCountThreshold)
{
  configure(false, false, 0.0, false, 3, 0.0, 1);
  observe(2.05, 2.05, 0.2);
  observe(2.05, 2.05, 0.3);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);
  observe(2.05, 2.05, 0.3);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, InvalidPointDoesNotSupplyObstacleEvidence)
{
  configure(false, false, 0.0, false, 3);
  observe(2.05, 2.05);
  observe(2.05, 2.05);
  observe(2.05, 2.05, 0.2, std::numeric_limits<float>::quiet_NaN());
  observe(2.05, 2.05, std::numeric_limits<float>::quiet_NaN());
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::FREE_SPACE);
  observe(2.05, 2.05);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(2.05, 2.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, EnteringSelfFilterErasesHeldCellPermanently)
{
  configure(false, false, 10.0, false, 1, 0.45);
  observe(1.05, 0.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(1.05, 0.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  layer_->clearStaticObservations(true, false);
  map_->updateMap(1.0, 0, 0);
  EXPECT_EQ(cost(1.05, 0.05), nav2_costmap_2d::FREE_SPACE);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.05, 0.05), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, EnteringFootprintErasesHeldCellPermanently)
{
  configure(false, false, 10.0, true);
  observe(1.05, 0.05);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(1.05, 0.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  layer_->clearStaticObservations(true, false);
  map_->updateMap(1.0, 0, 0);
  EXPECT_EQ(cost(1.05, 0.05), nav2_costmap_2d::FREE_SPACE);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.05, 0.05), nav2_costmap_2d::FREE_SPACE);
}


TEST_F(IntensityVoxelLayerTest, RegisteredCloudMarksTorsoWithZeroIntensity)
{
  configure(false, false, 1.0, true, 2, 0.30, 0, true);
  // Captured return-run points: torso evidence above the old 0.8 m voxel ceiling.
  observe(1.05, 0.05, 0.8454, 0.0);
  observe(1.06, 0.06, 0.8788, 0.0);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.05, 0.05), nav2_costmap_2d::LETHAL_OBSTACLE);
  layer_->clearStaticObservations(true, false);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.05, 0.05), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, RegisteredCloudRejectsGroundCeilingAndSingleReturn)
{
  configure(false, false, 1.0, true, 2, 0.30, 0, true);
  for (int i = 0; i < 3; ++i) {
    observe(1.05, 0.05, 0.40, 0.0);
    observe(2.05, 0.05, 2.60, 0.0);
  }
  observe(3.05, 0.05, 0.85, 0.0);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.05, 0.05), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(2.05, 0.05), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(3.05, 0.05), nav2_costmap_2d::FREE_SPACE);
}


TEST_F(IntensityVoxelLayerTest, CapturedReturnCloudMarksObstacleAtOneMeterBeforeContact)
{
  configure(false, false, 1.0, true, 2, 0.30, 0, true, 0.05);
  std::ifstream input(std::string(TEST_DATA_DIR) + "/return_torso.csv");
  ASSERT_TRUE(input.good());
  std::string line;
  std::getline(input, line);
  while (std::getline(input, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream values(line);
    float x, y, z, intensity;
    ASSERT_TRUE(static_cast<bool>(values >> x >> y >> z >> intensity));
    observe(x, y, z, intensity);
  }
  map_->updateMap(0, 0, 0);
  unsigned int marked = 0;
  for (unsigned int y = 0; y < 200; ++y) {
    for (unsigned int x = 0; x < 200; ++x) {
      if (map_->getCostmap()->getCost(x, y) == nav2_costmap_2d::LETHAL_OBSTACLE) {
        ++marked;
      }
    }
  }
  // Recorded points were 1.3--1.6 m from the robot; the old terrain input
  // discarded their upper-body evidence. The direct source must retain it.
  EXPECT_GE(marked, 20U);
}


TEST_F(IntensityVoxelLayerTest, LowTerrainReturnUsesGroundHeightInsteadOfAbsoluteZ)
{
  configure(false, false, 1.0, true, 2, 0.30, 0, false, 0.05, 0.6, true);
  observe(1.01, 0.01, 0.10, 0.17);
  observe(1.02, 0.02, 0.11, 0.18);
  // Flat floor and an isolated low return must not become lethal.
  observe(2.01, 0.01, 0.10, 0.01);
  observe(2.02, 0.02, 0.11, 0.02);
  observe(3.01, 0.01, 0.15, 0.12);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.01, 0.01), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(cost(2.01, 0.01), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(3.01, 0.01), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, CapturedLowRegisteredReturnsAreMarkedWithWiderHeightWindow)
{
  configure(false, false, 1.0, true, 2, 0.30, 0, true, 0.05, 0.20);
  std::ifstream input(std::string(TEST_DATA_DIR) + "/chair_run_low_registered.csv");
  ASSERT_TRUE(input.good());
  std::string line;
  std::getline(input, line);
  while (std::getline(input, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream values(line);
    float x, y, z, intensity;
    ASSERT_TRUE(static_cast<bool>(values >> x >> y >> z >> intensity));
    observe(x, y, z, intensity);
  }
  map_->updateMap(0, 0, 0);
  unsigned int marked = 0;
  for (unsigned int y = 0; y < 200; ++y) {
    for (unsigned int x = 0; x < 200; ++x) {
      marked += map_->getCostmap()->getCost(x, y) == nav2_costmap_2d::LETHAL_OBSTACLE;
    }
  }
  EXPECT_GE(marked, 5U);
}

TEST_F(IntensityVoxelLayerTest, ShortObservationWindowConfirmsSparseReturnsAcrossScans)
{
  configure(false, false, 0.0, true, 2, 0.30, 0, true, 0.05, 0.20);
  auto cloud = [&](float x, float y) {
      sensor_msgs::msg::PointCloud2 result;
      result.header.frame_id = "map";
      result.header.stamp = node_->now();
      sensor_msgs::PointCloud2Modifier modifier(result);
      modifier.setPointCloud2Fields(
        4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
        "y", 1, sensor_msgs::msg::PointField::FLOAT32,
        "z", 1, sensor_msgs::msg::PointField::FLOAT32,
        "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
      modifier.resize(1);
      *sensor_msgs::PointCloud2Iterator<float>(result, "x") = x;
      *sensor_msgs::PointCloud2Iterator<float>(result, "y") = y;
      *sensor_msgs::PointCloud2Iterator<float>(result, "z") = 0.35F;
      *sensor_msgs::PointCloud2Iterator<float>(result, "intensity") = 0.0F;
      return result;
    };
  for (const double persistence : {0.0, 0.3}) {
    nav2_costmap_2d::ObservationBuffer buffer(
      node_, "registered_scan", persistence, 0.3, 0.2, 1.5,
      8.0, 0.1, 8.0, 0.1, *tf_, "map", "map", tf2::durationFromSec(0.1));
    auto apply = [&]() {
        layer_->clearStaticObservations(true, false);
        std::vector<nav2_costmap_2d::Observation> observations;
        buffer.getObservations(observations);
        for (auto & observation : observations) {
          layer_->addStaticObservation(observation, true, false);
        }
        map_->updateMap(0, 0, 0);
      };
    auto first = cloud(1.01F, 0.01F);
    buffer.bufferCloud(first);
    // Reusing one buffered scan in several map updates must not confirm a lone point.
    apply();
    apply();
    EXPECT_EQ(cost(1.01, 0.01), nav2_costmap_2d::FREE_SPACE);
    auto second = cloud(1.02F, 0.02F);
    buffer.bufferCloud(second);
    apply();
    EXPECT_EQ(cost(1.01, 0.01), persistence > 0.0 ?
      nav2_costmap_2d::LETHAL_OBSTACLE : nav2_costmap_2d::FREE_SPACE);
  }
}

TEST_F(IntensityVoxelLayerTest, LayerCanBeRecreatedOnExistingCostmapNode)
{
  configure(false, false, 0.0, true, 2, 0.30, 0, true, 0.05, 0.20);
  auto replacement = std::make_shared<srm27_nav_costmap::IntensityVoxelLayer>();
  map_->addPlugin(replacement);
  ASSERT_NO_THROW(replacement->initialize(
    map_.get(), "terrain", tf_.get(), node_,
    node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)));
  layer_ = replacement;
  observe(1.01, 0.01, 0.35, 0.0);
  observe(1.02, 0.02, 0.35, 0.0);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.01, 0.01), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, AdjacentSparseReturnsConfirmOnlyObservedCells)
{
  configure(false, false, 0.0, true, 2, 0.30, 0, true, 0.05, 0.20, false, 1);
  observe(1.01, 0.01, 0.35, 0.0);
  observe(1.06, 0.01, 0.36, 0.0);
  // A singleton and points separated by an empty cell remain unconfirmed.
  observe(2.01, 0.01, 0.35, 0.0);
  observe(3.01, 0.01, 0.35, 0.0);
  observe(3.11, 0.01, 0.35, 0.0);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.01, 0.01), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(cost(1.06, 0.01), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(cost(1.11, 0.01), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(2.01, 0.01), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(3.01, 0.01), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(3.06, 0.01), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(3.11, 0.01), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, NeighbourConfirmationPreservesHeightThreshold)
{
  configure(false, false, 0.0, true, 2, 0.30, 1, true, 0.05, 0.20, false, 1);
  observe(1.01, 0.01, 0.35, 0.0);
  observe(1.06, 0.01, 0.35, 0.0);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.01, 0.01), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(1.06, 0.01), nav2_costmap_2d::FREE_SPACE);
  observe(1.01, 0.01, 0.45, 0.0);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.01, 0.01), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(cost(1.06, 0.01), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, EmptyLaneGroundBiasDoesNotBecomeLowObstacle)
{
  configure(false, false, 0.0, true, 2, 0.30, 0, false, 0.05, 0.6, true);
  // Empty-lane capture: negative ground estimate inflated the apparent height.
  // Repeat the returns to ensure rejection is by height, not point sparsity.
  for (int i = 0; i < 3; ++i) {
    observe(1.01, 0.01, 0.0618, 0.098);
    observe(1.02, 0.02, 0.0784, 0.121);
    observe(1.03, 0.03, 0.1123, 0.1464);
  }
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(1.01, 0.01), nav2_costmap_2d::FREE_SPACE);
}
