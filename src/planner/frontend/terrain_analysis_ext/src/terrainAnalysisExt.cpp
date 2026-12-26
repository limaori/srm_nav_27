// Copyright 2024 Hongbiao Zhu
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
//
// Original work based on sensor_scan_generation package by Hongbiao Zhu.

#include <math.h>

#include "terrain_analysis/scan_pose_sync.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "terrain_analysis/ground_layers.hpp"
#include "terrain_analysis/ground_seed.hpp"
#include "terrain_analysis/scan_voxels.hpp"

double scanVoxelSize = 0.1;
double decayTime = 10.0;
double noDecayDis = 0;
double clearingDis = 30.0;
bool clearingCloud = false;
double vehicleHeight = 1.5;
int voxelPointUpdateThre = 100;
double voxelTimeUpdateThre = 2.0;
double lowerBoundZ = -1.5;
double upperBoundZ = 1.0;
double disRatioZ = 0.1;
double localTerrainMapRadius = 4.0;

// terrain voxel parameters
float terrainVoxelSize = 2.0;
int terrainVoxelShiftX = 0;
int terrainVoxelShiftY = 0;
const int terrainVoxelWidth = 41;
int terrainVoxelHalfWidth = (terrainVoxelWidth - 1) / 2;
constexpr int kTerrainVoxelNum = terrainVoxelWidth * terrainVoxelWidth;

// planar voxel parameters
float planarVoxelSize = 0.4;
const int planarVoxelWidth = 101;

pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudElev(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudLocal(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloud[kTerrainVoxelNum];

int terrainVoxelUpdateNum[kTerrainVoxelNum] = {0};
float terrainVoxelUpdateTime[kTerrainVoxelNum] = {0};
builtin_interfaces::msg::Time scanStamp;
builtin_interfaces::msg::Time localStamp;
bool haveLocal = false;
double laserCloudTime = 0;
bool newlaserCloud = false;

double systemInitTime = 0;
bool systemInited = false;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;

pcl::VoxelGrid<pcl::PointXYZI> downSizeFilter;
nav_msgs::msg::Odometry::ConstSharedPtr lidarOdometry;

// state estimation callback function
void odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odom)
{
  lidarOdometry = odom;
  double roll, pitch, yaw;
  geometry_msgs::msg::Quaternion geoQuat = odom->pose.pose.orientation;
  tf2::Matrix3x3(tf2::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w))
  .getRPY(roll, pitch, yaw);

  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  vehicleX = odom->pose.pose.position.x;
  vehicleY = odom->pose.pose.position.y;
  vehicleZ = odom->pose.pose.position.z;
}

// registered laser scan callback function
void laserCloudHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr laserCloud2)
{
  scanStamp = laserCloud2->header.stamp;
  laserCloudTime = rclcpp::Time(scanStamp).seconds();

  if (!systemInited) {
    systemInitTime = laserCloudTime;
    systemInited = true;
  }

  laserCloud->clear();
  pcl::fromROSMsg(*laserCloud2, *laserCloud);

  pcl::PointXYZI point;
  laserCloudCrop->clear();
  int laserCloudSize = laserCloud->points.size();
  for (int i = 0; i < laserCloudSize; i++) {
    point = laserCloud->points[i];

    float pointX = point.x;
    float pointY = point.y;
    float pointZ = point.z;

    float dis =
      sqrt((pointX - vehicleX) * (pointX - vehicleX) + (pointY - vehicleY) * (pointY - vehicleY));
    if (
      pointZ - vehicleZ > lowerBoundZ - disRatioZ * dis &&
      pointZ - vehicleZ < upperBoundZ + disRatioZ * dis &&
      dis < terrainVoxelSize * (terrainVoxelHalfWidth + 1))
    {
      point.x = pointX;
      point.y = pointY;
      point.z = pointZ;
      point.intensity = laserCloudTime - systemInitTime;
      laserCloudCrop->push_back(point);
    }
  }

  newlaserCloud = true;
}

// local terrain cloud callback function
void terrainCloudLocalHandler(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr terrainCloudLocal2)
{
  localStamp = terrainCloudLocal2->header.stamp;
  haveLocal = true;
  terrainCloudLocal->clear();
  pcl::fromROSMsg(*terrainCloudLocal2, *terrainCloudLocal);
}

// joystick callback function
void joystickHandler(const sensor_msgs::msg::Joy::ConstSharedPtr joy)
{
  if (joy->buttons[5] > 0.5) {
    clearingCloud = true;
  }
}

// cloud clearing callback function
void clearingHandler(const std_msgs::msg::Float32::ConstSharedPtr dis)
{
  clearingDis = dis->data;
  clearingCloud = true;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nh = rclcpp::Node::make_shared("terrainAnalysisExt");
  const double maxGroundSlope = nh->declare_parameter<double>("maxGroundSlopeDeg", 25.0);
  const float groundCellSize = nh->declare_parameter<double>("groundCellSize", 0.15);
  terrain_analysis::GroundLayers ground(
    groundCellSize, planarVoxelSize * planarVoxelWidth, maxGroundSlope,
    nh->declare_parameter<double>("groundMemorySec", 3.0));
  terrain_analysis::GroundSeed groundSeed(nh);

  nh->declare_parameter<double>("scanVoxelSize", scanVoxelSize);
  nh->declare_parameter<double>("decayTime", decayTime);
  nh->declare_parameter<double>("noDecayDis", noDecayDis);
  nh->declare_parameter<double>("clearingDis", clearingDis);
  nh->declare_parameter<double>("vehicleHeight", vehicleHeight);
  nh->declare_parameter<int>("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->declare_parameter<double>("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->declare_parameter<double>("lowerBoundZ", lowerBoundZ);
  nh->declare_parameter<double>("upperBoundZ", upperBoundZ);
  nh->declare_parameter<double>("disRatioZ", disRatioZ);
  nh->declare_parameter<double>("localTerrainMapRadius", localTerrainMapRadius);

  nh->get_parameter("scanVoxelSize", scanVoxelSize);
  nh->get_parameter("decayTime", decayTime);
  nh->get_parameter("noDecayDis", noDecayDis);
  nh->get_parameter("clearingDis", clearingDis);
  nh->get_parameter("vehicleHeight", vehicleHeight);
  const auto passage_profiles = srm27_passage::parsePassageProfiles(
    nh->declare_parameter<std::vector<double>>("passage_model", std::vector<double>{}),
    nh->declare_parameter<std::vector<double>>(
      "passage_surfaces",
      std::vector<double>{}), nh->declare_parameter<double>("passage_vehicle_height", vehicleHeight));
  const auto passage_obstacle_intensity =
    nh->declare_parameter<double>("passage_obstacle_intensity", 0.1);

  nh->get_parameter("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->get_parameter("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->get_parameter("lowerBoundZ", lowerBoundZ);
  nh->get_parameter("upperBoundZ", upperBoundZ);
  nh->get_parameter("disRatioZ", disRatioZ);
  nh->get_parameter("localTerrainMapRadius", localTerrainMapRadius);

  terrain_analysis::ScanPoseSync scanAndPose(
    [](nav_msgs::msg::Odometry::ConstSharedPtr odom,
       sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
      odometryHandler(odom);
      laserCloudHandler(cloud);
    });
  auto subOdometry = nh->create_subscription<nav_msgs::msg::Odometry>(
    "lidar_odometry", rclcpp::SensorDataQoS().keep_last(2),
    [&scanAndPose](nav_msgs::msg::Odometry::ConstSharedPtr pose) {
      scanAndPose.addPose(pose);
    });
  auto subLaserCloud = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
    "registered_scan", rclcpp::SensorDataQoS().keep_last(1),
    [&scanAndPose](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
      scanAndPose.addCloud(cloud);
    });

  auto subJoystick = nh->create_subscription<sensor_msgs::msg::Joy>("joy", 5, joystickHandler);

  auto subClearing =
    nh->create_subscription<std_msgs::msg::Float32>("cloud_clearing", 5, clearingHandler);

  auto subTerrainCloudLocal = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
    "terrain_map", rclcpp::SensorDataQoS().keep_last(1), terrainCloudLocalHandler);

  auto pubTerrainCloud = nh->create_publisher<sensor_msgs::msg::PointCloud2>(
    "terrain_map_ext", rclcpp::SensorDataQoS().keep_last(1));

  for (int i = 0; i < kTerrainVoxelNum; i++) {
    terrainVoxelCloud[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }

  // 高程分辨率单独设定，水平降采样后仍能比较支撑面与悬空物的净高。
  const double verticalVoxelSize = nh->declare_parameter<double>("scanVerticalVoxelSize", 0.008);
  if (!std::isfinite(verticalVoxelSize) || verticalVoxelSize <= 0.0) {
    throw std::invalid_argument("scanVerticalVoxelSize must be positive and finite");
  }
  downSizeFilter.setLeafSize(
    scanVoxelSize, scanVoxelSize, std::min(scanVoxelSize, verticalVoxelSize));

  std::vector<int> pointIdxNKNSearch;
  std::vector<float> pointNKNSquaredDistance;

  // 执行器随节点存活，循环中复用等待集，避免关停时重新创建守卫条件。
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh);
  rclcpp::Rate rate(100);
  while (rclcpp::ok()) {
    executor.spin_some();

    // A single outstanding scan is replaced on arrival of the next one.
    // Never re-stamp an earlier local cloud as part of a fresh global map.
    if (newlaserCloud && (decayTime != 0.0 || (haveLocal && localStamp == scanStamp))) {
      newlaserCloud = false;

      // terrain voxel roll over
      float terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      float terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;

      while (vehicleX - terrainVoxelCenX < -terrainVoxelSize) {
        for (int indY = 0; indY < terrainVoxelWidth; indY++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
            terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY];
          for (int indX = terrainVoxelWidth - 1; indX >= 1; indX--) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
              terrainVoxelCloud[terrainVoxelWidth * (indX - 1) + indY];
          }
          terrainVoxelCloud[indY] = terrainVoxelCloudPtr;
          terrainVoxelCloud[indY]->clear();
        }
        terrainVoxelShiftX--;
        terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      }

      while (vehicleX - terrainVoxelCenX > terrainVoxelSize) {
        for (int indY = 0; indY < terrainVoxelWidth; indY++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr = terrainVoxelCloud[indY];
          for (int indX = 0; indX < terrainVoxelWidth - 1; indX++) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
              terrainVoxelCloud[terrainVoxelWidth * (indX + 1) + indY];
          }
          terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY] =
            terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY]->clear();
        }
        terrainVoxelShiftX++;
        terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      }

      while (vehicleY - terrainVoxelCenY < -terrainVoxelSize) {
        for (int indX = 0; indX < terrainVoxelWidth; indX++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
            terrainVoxelCloud[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)];
          for (int indY = terrainVoxelWidth - 1; indY >= 1; indY--) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
              terrainVoxelCloud[terrainVoxelWidth * indX + (indY - 1)];
          }
          terrainVoxelCloud[terrainVoxelWidth * indX] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * indX]->clear();
        }
        terrainVoxelShiftY--;
        terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
      }

      while (vehicleY - terrainVoxelCenY > terrainVoxelSize) {
        for (int indX = 0; indX < terrainVoxelWidth; indX++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
            terrainVoxelCloud[terrainVoxelWidth * indX];
          for (int indY = 0; indY < terrainVoxelWidth - 1; indY++) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
              terrainVoxelCloud[terrainVoxelWidth * indX + (indY + 1)];
          }
          terrainVoxelCloud[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)] =
            terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)]->clear();
        }
        terrainVoxelShiftY++;
        terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
      }

      // Zero decay means one acquisition. Clear before insertion, including
      // unobserved cells and the noDecayDis region. Ground support is separate.
      const bool single_scan = decayTime == 0.0;
      if (single_scan) {
        for (int ind = 0; ind < kTerrainVoxelNum; ++ind) {
          terrainVoxelCloud[ind]->clear();
          terrainVoxelUpdateNum[ind] = 0;
        }
      }

      // 滚动体素保留回波的原始高程与观测时刻。
      pcl::PointXYZI point;
      int laserCloudCropSize = laserCloudCrop->points.size();
      for (int i = 0; i < laserCloudCropSize; i++) {
        point = laserCloudCrop->points[i];

        int indX =
          static_cast<int>((point.x - vehicleX + terrainVoxelSize / 2) / terrainVoxelSize) +
          terrainVoxelHalfWidth;
        int indY =
          static_cast<int>((point.y - vehicleY + terrainVoxelSize / 2) / terrainVoxelSize) +
          terrainVoxelHalfWidth;

        if (point.x - vehicleX + terrainVoxelSize / 2 < 0) {indX--;}
        if (point.y - vehicleY + terrainVoxelSize / 2 < 0) {indY--;}

        if (indX >= 0 && indX < terrainVoxelWidth && indY >= 0 && indY < terrainVoxelWidth) {
          terrainVoxelCloud[terrainVoxelWidth * indX + indY]->push_back(point);
          terrainVoxelUpdateNum[terrainVoxelWidth * indX + indY]++;
        }
      }

      for (int ind = 0; ind < kTerrainVoxelNum; ind++) {
        if (single_scan && terrainVoxelUpdateNum[ind] == 0) {continue;}
        if (
          single_scan || terrainVoxelUpdateNum[ind] >= voxelPointUpdateThre ||
          laserCloudTime - systemInitTime - terrainVoxelUpdateTime[ind] >= voxelTimeUpdateThre ||
          clearingCloud)
        {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr = terrainVoxelCloud[ind];

          laserCloudDwz->clear();
          terrain_analysis::sampleScanVoxels(downSizeFilter, terrainVoxelCloudPtr, *laserCloudDwz);

          terrainVoxelCloudPtr->clear();
          int laserCloudDwzSize = laserCloudDwz->points.size();
          for (int i = 0; i < laserCloudDwzSize; i++) {
            point = laserCloudDwz->points[i];
            float dis = sqrt(
              (point.x - vehicleX) * (point.x - vehicleX) +
              (point.y - vehicleY) * (point.y - vehicleY));
            if (
              point.z - vehicleZ > lowerBoundZ - disRatioZ * dis &&
              point.z - vehicleZ < upperBoundZ + disRatioZ * dis &&
              (single_scan || laserCloudTime - systemInitTime - point.intensity < decayTime ||
              dis < noDecayDis) &&
              !(dis < clearingDis && clearingCloud))
            {
              terrainVoxelCloudPtr->push_back(point);
            }
          }

          terrainVoxelUpdateNum[ind] = 0;
          terrainVoxelUpdateTime[ind] = laserCloudTime - systemInitTime;
        }
      }

      terrainCloud->clear();
      for (int indX = terrainVoxelHalfWidth - 10; indX <= terrainVoxelHalfWidth + 10; indX++) {
        for (int indY = terrainVoxelHalfWidth - 10; indY <= terrainVoxelHalfWidth + 10; indY++) {
          *terrainCloud += *terrainVoxelCloud[terrainVoxelWidth * indX + indY];
        }
      }

      const auto support = lidarOdometry ? groundSeed.contact(*lidarOdometry) :
        terrain_analysis::GroundContact{vehicleX, vehicleY,
        std::numeric_limits<float>::quiet_NaN()};
      auto passages = lidarOdometry ? groundSeed.passageReturns(
        passage_profiles, support,
        lidarOdometry->header.frame_id, laserCloudTime) : srm27_passage::PassageReturns{};
      // 优先用当前帧地面锚定，仅对尚未验证的远距通道回退使用滚动点云。
      passages.registerFloor(laserCloudCrop->points);
      passages.registerFloor(terrainCloud->points, true);
      using srm27_passage::PassageReturn;
      ground.reset(vehicleX, vehicleY, laserCloudTime);
      for (const auto & sample : terrainCloud->points) {
        float height;
        const auto layer = passages.classify(sample.x, sample.y, sample.z, height);
        if (layer == PassageReturn::general || layer == PassageReturn::floor) {
          ground.add(sample.x, sample.y, sample.z, systemInitTime + sample.intensity);
        }
      }
      ground.connect(support.x, support.y, vehicleZ, support.z, vehicleHeight);
      ground.rememberSupport(laserCloudCrop->points, support);
      passages.registerFloorFromSupport(ground);
      passages.observePortalObstacles(laserCloudCrop->points);

      // 近场由 terrain_analysis 提供；远场复用同样的分层支撑逻辑。
      terrainCloudElev->clear();
      for (auto sample : terrainCloud->points) {
        const float distance = std::hypot(sample.x - vehicleX, sample.y - vehicleY);
        float height;
        if (distance <= localTerrainMapRadius) {continue;}
        const double point_age = laserCloudTime - systemInitTime - sample.intensity;
        const auto layer = passages.classify(sample.x, sample.y, sample.z, height);
        if (layer == PassageReturn::obstacle) {
          // 门洞障碍只消费同帧新鲜扫描，避免下坡时历史帧 ZLIO 垂向抖动把旧横梁点误标成持续障碍。
          if (point_age <= 0.15) {
            sample.intensity = std::max<double>(height, passage_obstacle_intensity);
            terrainCloudElev->push_back(sample);
          }
          continue;
        }
        // 远场未验证洞口支撑面时无法在厘米余量内分辨横梁与障碍，不封死全局通道。
        if (layer != PassageReturn::general ||
          passages.inUnverifiedPortal(sample.x, sample.y) ||
          !ground.height(sample.x, sample.y, sample.z, height, systemInitTime + sample.intensity) ||
          height < 0.0f || height >= vehicleHeight)
        {
          continue;
        }
        sample.intensity = height;
        terrainCloudElev->push_back(sample);
      }

      // merge in local terrain map within localTerrainMapRadius
      int terrainCloudLocalSize = terrainCloudLocal->points.size();
      for (int i = 0; i < terrainCloudLocalSize; i++) {
        point = terrainCloudLocal->points[i];
        float dis = sqrt(
          (point.x - vehicleX) * (point.x - vehicleX) +
          (point.y - vehicleY) * (point.y - vehicleY));
        if (dis <= localTerrainMapRadius) {
          terrainCloudElev->push_back(point);
        }
      }

      clearingCloud = false;

      // publish points with elevation
      sensor_msgs::msg::PointCloud2 terrainCloud2;
      pcl::toROSMsg(*terrainCloudElev, terrainCloud2);
      terrainCloud2.header.stamp = scanStamp;
      terrainCloud2.header.frame_id = "odom";
      pubTerrainCloud->publish(terrainCloud2);
    }

    rate.sleep();
  }

  return 0;
}
