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

double scanVoxelSize = 0.05;
double decayTime = 2.0;
double noDecayDis = 4.0;
double clearingDis = 8.0;
bool clearingCloud = false;
bool considerDrop = false;
bool clearDyObs = false;
double minDyObsDis = 0.3;
double minDyObsAngle = 0;
double minDyObsRelZ = -0.5;
double absDyObsRelZThre = 0.2;
double minDyObsVFOV = -16.0;
double maxDyObsVFOV = 16.0;
int minDyObsPointNum = 1;
bool noDataObstacle = false;
int noDataBlockSkipNum = 0;
int minBlockPointNum = 10;
double vehicleHeight = 1.5;
int voxelPointUpdateThre = 100;
double voxelTimeUpdateThre = 2.0;
double minRelZ = -1.5;
double maxRelZ = 0.2;
double disRatioZ = 0.2;

// terrain voxel parameters
float terrainVoxelSize = 1.0;
int terrainVoxelShiftX = 0;
int terrainVoxelShiftY = 0;
const int terrainVoxelWidth = 21;
int terrainVoxelHalfWidth = (terrainVoxelWidth - 1) / 2;
constexpr int kTerrainVoxelNum = terrainVoxelWidth * terrainVoxelWidth;

// planar voxel parameters
float planarVoxelSize = 0.2;
const int planarVoxelWidth = 51;
int planarVoxelHalfWidth = (planarVoxelWidth - 1) / 2;
constexpr int kPlanarVoxelNum = planarVoxelWidth * planarVoxelWidth;

pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudElev(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloud[kTerrainVoxelNum];

int terrainVoxelUpdateNum[kTerrainVoxelNum] = {0};
float terrainVoxelUpdateTime[kTerrainVoxelNum] = {0};
int planarVoxelEdge[kPlanarVoxelNum] = {0};
int planarVoxelDyObs[kPlanarVoxelNum] = {0};
int planarPointCount[kPlanarVoxelNum] = {0};

builtin_interfaces::msg::Time scanStamp;
double laserCloudTime = 0;
bool newlaserCloud = false;

double systemInitTime = 0;
bool systemInited = false;
int noDataInited = 0;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;
float vehicleXRec = 0, vehicleYRec = 0;

float sinVehicleRoll = 0, cosVehicleRoll = 0;
float sinVehiclePitch = 0, cosVehiclePitch = 0;
float sinVehicleYaw = 0, cosVehicleYaw = 0;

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

  sinVehicleRoll = sin(vehicleRoll);
  cosVehicleRoll = cos(vehicleRoll);
  sinVehiclePitch = sin(vehiclePitch);
  cosVehiclePitch = cos(vehiclePitch);
  sinVehicleYaw = sin(vehicleYaw);
  cosVehicleYaw = cos(vehicleYaw);

  if (noDataInited == 0) {
    vehicleXRec = vehicleX;
    vehicleYRec = vehicleY;
    noDataInited = 1;
  }
  if (noDataInited == 1) {
    float dis = sqrt(
      (vehicleX - vehicleXRec) * (vehicleX - vehicleXRec) +
      (vehicleY - vehicleYRec) * (vehicleY - vehicleYRec));
    if (dis >= noDecayDis) {noDataInited = 2;}
  }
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
      pointZ - vehicleZ > minRelZ - disRatioZ * dis &&
      pointZ - vehicleZ < maxRelZ + disRatioZ * dis &&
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

// joystick callback function
void joystickHandler(const sensor_msgs::msg::Joy::ConstSharedPtr joy)
{
  if (joy->buttons[5] > 0.5) {
    noDataInited = 0;
    clearingCloud = true;
  }
}

// cloud clearing callback function
void clearingHandler(const std_msgs::msg::Float32::ConstSharedPtr dis)
{
  noDataInited = 0;
  clearingDis = dis->data;
  clearingCloud = true;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nh = rclcpp::Node::make_shared("terrainAnalysis");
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
  nh->declare_parameter<bool>("considerDrop", considerDrop);
  nh->declare_parameter<bool>("clearDyObs", clearDyObs);
  nh->declare_parameter<double>("minDyObsDis", minDyObsDis);
  nh->declare_parameter<double>("minDyObsAngle", minDyObsAngle);
  nh->declare_parameter<double>("minDyObsRelZ", minDyObsRelZ);
  nh->declare_parameter<double>("absDyObsRelZThre", absDyObsRelZThre);
  nh->declare_parameter<double>("minDyObsVFOV", minDyObsVFOV);
  nh->declare_parameter<double>("maxDyObsVFOV", maxDyObsVFOV);
  nh->declare_parameter<int>("minDyObsPointNum", minDyObsPointNum);
  nh->declare_parameter<bool>("noDataObstacle", noDataObstacle);
  nh->declare_parameter<int>("noDataBlockSkipNum", noDataBlockSkipNum);
  nh->declare_parameter<int>("minBlockPointNum", minBlockPointNum);
  nh->declare_parameter<double>("vehicleHeight", vehicleHeight);
  nh->declare_parameter<int>("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->declare_parameter<double>("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->declare_parameter<double>("minRelZ", minRelZ);
  nh->declare_parameter<double>("maxRelZ", maxRelZ);
  nh->declare_parameter<double>("disRatioZ", disRatioZ);

  nh->get_parameter("scanVoxelSize", scanVoxelSize);
  nh->get_parameter("decayTime", decayTime);
  nh->get_parameter("noDecayDis", noDecayDis);
  nh->get_parameter("clearingDis", clearingDis);
  nh->get_parameter("considerDrop", considerDrop);
  nh->get_parameter("clearDyObs", clearDyObs);
  nh->get_parameter("minDyObsDis", minDyObsDis);
  nh->get_parameter("minDyObsAngle", minDyObsAngle);
  nh->get_parameter("minDyObsRelZ", minDyObsRelZ);
  nh->get_parameter("absDyObsRelZThre", absDyObsRelZThre);
  nh->get_parameter("minDyObsVFOV", minDyObsVFOV);
  nh->get_parameter("maxDyObsVFOV", maxDyObsVFOV);
  nh->get_parameter("minDyObsPointNum", minDyObsPointNum);
  nh->get_parameter("noDataObstacle", noDataObstacle);
  nh->get_parameter("noDataBlockSkipNum", noDataBlockSkipNum);
  nh->get_parameter("minBlockPointNum", minBlockPointNum);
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
  nh->get_parameter("minRelZ", minRelZ);
  nh->get_parameter("maxRelZ", maxRelZ);
  nh->get_parameter("disRatioZ", disRatioZ);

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
    nh->create_subscription<std_msgs::msg::Float32>("map_clearing", 5, clearingHandler);

  auto pubLaserCloud = nh->create_publisher<sensor_msgs::msg::PointCloud2>(
    "terrain_map", rclcpp::SensorDataQoS().keep_last(1));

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

  // 执行器随节点存活，循环中复用等待集，避免关停时重新创建守卫条件。
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh);
  rclcpp::Rate rate(100);
  while (rclcpp::ok()) {
    executor.spin_some();
    if (newlaserCloud) {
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
              point.z - vehicleZ > minRelZ - disRatioZ * dis &&
              point.z - vehicleZ < maxRelZ + disRatioZ * dis &&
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
      for (int indX = terrainVoxelHalfWidth - 5; indX <= terrainVoxelHalfWidth + 5; indX++) {
        for (int indY = terrainVoxelHalfWidth - 5; indY <= terrainVoxelHalfWidth + 5; indY++) {
          *terrainCloud += *terrainVoxelCloud[terrainVoxelWidth * indX + indY];
        }
      }

      // 构建点云支撑层并保留已有的动态障碍清理。
      for (int i = 0; i < kPlanarVoxelNum; i++) {
        planarVoxelEdge[i] = 0;
        planarVoxelDyObs[i] = 0;
        planarPointCount[i] = 0;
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
      int terrainCloudSize = terrainCloud->points.size();
      for (int i = 0; i < terrainCloudSize; i++) {
        point = terrainCloud->points[i];
        float passage_height;
        const auto layer = passages.classify(point.x, point.y, point.z, passage_height);

        int indX = static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
          planarVoxelHalfWidth;
        int indY = static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
          planarVoxelHalfWidth;

        if (point.x - vehicleX + planarVoxelSize / 2 < 0) {indX--;}
        if (point.y - vehicleY + planarVoxelSize / 2 < 0) {indY--;}

        if (point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ) {
          if (layer == PassageReturn::general || layer == PassageReturn::floor) {
            ground.add(point.x, point.y, point.z, systemInitTime + point.intensity);
          }
          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 && indY < planarVoxelWidth) {
            ++planarPointCount[planarVoxelWidth * indX + indY];
          }
        }

        if (clearDyObs) {
          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 && indY < planarVoxelWidth) {
            float pointX1 = point.x - vehicleX;
            float pointY1 = point.y - vehicleY;
            float pointZ1 = point.z - vehicleZ;

            float dis1 = sqrt(pointX1 * pointX1 + pointY1 * pointY1);
            if (dis1 > minDyObsDis) {
              float angle1 = atan2(pointZ1 - minDyObsRelZ, dis1) * 180.0 / M_PI;
              if (angle1 > minDyObsAngle) {
                float pointX2 = pointX1 * cosVehicleYaw + pointY1 * sinVehicleYaw;
                float pointY2 = -pointX1 * sinVehicleYaw + pointY1 * cosVehicleYaw;
                float pointZ2 = pointZ1;

                float pointX3 = pointX2 * cosVehiclePitch - pointZ2 * sinVehiclePitch;
                float pointY3 = pointY2;
                float pointZ3 = pointX2 * sinVehiclePitch + pointZ2 * cosVehiclePitch;

                float pointX4 = pointX3;
                float pointY4 = pointY3 * cosVehicleRoll + pointZ3 * sinVehicleRoll;
                float pointZ4 = -pointY3 * sinVehicleRoll + pointZ3 * cosVehicleRoll;

                float dis4 = sqrt(pointX4 * pointX4 + pointY4 * pointY4);
                float angle4 = atan2(pointZ4, dis4) * 180.0 / M_PI;
                if (
                  (angle4 > minDyObsVFOV && angle4 < maxDyObsVFOV) ||
                  fabs(pointZ4) < absDyObsRelZThre)
                {
                  planarVoxelDyObs[planarVoxelWidth * indX + indY]++;
                }
              }
            } else {
              planarVoxelDyObs[planarVoxelWidth * indX + indY] += minDyObsPointNum;
            }
          }
        }
      }

      if (clearDyObs) {
        for (int i = 0; i < laserCloudCropSize; i++) {
          point = laserCloudCrop->points[i];

          int indX =
            static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
            planarVoxelHalfWidth;
          int indY =
            static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
            planarVoxelHalfWidth;

          if (point.x - vehicleX + planarVoxelSize / 2 < 0) {indX--;}
          if (point.y - vehicleY + planarVoxelSize / 2 < 0) {indY--;}

          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 && indY < planarVoxelWidth) {
            float pointX1 = point.x - vehicleX;
            float pointY1 = point.y - vehicleY;
            float pointZ1 = point.z - vehicleZ;

            float dis1 = sqrt(pointX1 * pointX1 + pointY1 * pointY1);
            float angle1 = atan2(pointZ1 - minDyObsRelZ, dis1) * 180.0 / M_PI;
            if (angle1 > minDyObsAngle) {
              planarVoxelDyObs[planarVoxelWidth * indX + indY] = 0;
            }
          }
        }
      }

      ground.connect(support.x, support.y, vehicleZ, support.z, vehicleHeight);
      ground.rememberSupport(laserCloudCrop->points, support);
      passages.registerFloorFromSupport(ground);
      passages.observePortalObstacles(laserCloudCrop->points);

      terrainCloudElev->clear();
      int terrainCloudElevSize = 0;
      for (int i = 0; i < terrainCloudSize; i++) {
        point = terrainCloud->points[i];
        if (point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ) {
          const double point_age = laserCloudTime - systemInitTime - point.intensity;
          float passage_height;
          const auto layer = passages.classify(point.x, point.y, point.z, passage_height);
          if (layer != PassageReturn::general) {
            // 门洞障碍只消费同帧新鲜扫描，避免下坡时历史帧 ZLIO 垂向抖动把旧横梁点误标成持续障碍。
            if (layer == PassageReturn::obstacle && point_age <= 0.15) {
              point.intensity = std::max<double>(passage_height, passage_obstacle_intensity);
              terrainCloudElev->push_back(point);
              ++terrainCloudElevSize;
            }
            continue;
          }
          // 隔墙相邻通道或远距尚未验证洞口支撑面时，不凭通用高度带把低矮门洞横梁误标封路。
          if (passages.inUnverifiedPortal(point.x, point.y, true)) {
            continue;
          }
          int indX =
            static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) / planarVoxelSize) +
            planarVoxelHalfWidth;
          int indY =
            static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) / planarVoxelSize) +
            planarVoxelHalfWidth;

          if (point.x - vehicleX + planarVoxelSize / 2 < 0) {indX--;}
          if (point.y - vehicleY + planarVoxelSize / 2 < 0) {indY--;}

          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 && indY < planarVoxelWidth) {
            if (
              planarVoxelDyObs[planarVoxelWidth * indX + indY] < minDyObsPointNum || !clearDyObs)
            {
              float disZ;
              const double observed = systemInitTime + point.intensity;
              if (!ground.height(point.x, point.y, point.z, disZ, observed)) {
                continue;
              }
              if (considerDrop) {disZ = fabs(disZ);}
              if (disZ >= 0 && disZ < vehicleHeight) {
                terrainCloudElev->push_back(point);
                terrainCloudElev->points[terrainCloudElevSize].intensity = disZ;

                terrainCloudElevSize++;
              }
            }
          }
        }
      }

      if (noDataObstacle && noDataInited == 2) {
        for (int i = 0; i < kPlanarVoxelNum; i++) {
          const int front = i / planarVoxelWidth - planarVoxelHalfWidth;
          const int left = i % planarVoxelWidth - planarVoxelHalfWidth;
          const bool body_shadow = std::isfinite(support.z) &&
            std::hypot(
            front * planarVoxelSize + vehicleX - support.x,
            left * planarVoxelSize + vehicleY - support.y) <= 0.32f;
          if (!body_shadow && planarPointCount[i] < minBlockPointNum) {
            planarVoxelEdge[i] = 1;
          }
        }

        for (int noDataBlockSkipCount = 0; noDataBlockSkipCount < noDataBlockSkipNum;
          noDataBlockSkipCount++)
        {
          for (int i = 0; i < kPlanarVoxelNum; i++) {
            if (planarVoxelEdge[i] >= 1) {
              int indX = static_cast<int>(i / planarVoxelWidth);
              int indY = i % planarVoxelWidth;
              bool edgeVoxel = false;
              for (int dX = -1; dX <= 1; dX++) {
                for (int dY = -1; dY <= 1; dY++) {
                  if (
                    indX + dX >= 0 && indX + dX < planarVoxelWidth && indY + dY >= 0 &&
                    indY + dY < planarVoxelWidth)
                  {
                    if (
                      planarVoxelEdge[planarVoxelWidth * (indX + dX) + indY + dY] <
                      planarVoxelEdge[i])
                    {
                      edgeVoxel = true;
                    }
                  }
                }
              }

              if (!edgeVoxel) {planarVoxelEdge[i]++;}
            }
          }
        }

        for (int i = 0; i < kPlanarVoxelNum; i++) {
          if (planarVoxelEdge[i] > noDataBlockSkipNum) {
            int indX = static_cast<int>(i / planarVoxelWidth);
            int indY = i % planarVoxelWidth;

            point.x = planarVoxelSize * (indX - planarVoxelHalfWidth) + vehicleX;
            point.y = planarVoxelSize * (indY - planarVoxelHalfWidth) + vehicleY;
            point.z = vehicleZ;
            point.intensity = vehicleHeight;

            point.x -= planarVoxelSize / 4.0;
            point.y -= planarVoxelSize / 4.0;
            terrainCloudElev->push_back(point);

            point.x += planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);

            point.y += planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);

            point.x -= planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);
          }
        }
      }

      clearingCloud = false;

      // publish points with elevation
      sensor_msgs::msg::PointCloud2 terrainCloud2;
      pcl::toROSMsg(*terrainCloudElev, terrainCloud2);
      terrainCloud2.header.stamp = scanStamp;
      terrainCloud2.header.frame_id = "odom";
      pubLaserCloud->publish(terrainCloud2);
    }

    rate.sleep();
  }

  return 0;
}
