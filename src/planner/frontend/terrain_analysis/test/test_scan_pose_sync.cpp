// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "terrain_analysis/scan_pose_sync.hpp"

namespace
{
template<class Message>
std::shared_ptr<Message> sample(int milliseconds, const std::string & frame = "odom")
{
  auto msg = std::make_shared<Message>();
  msg->header.stamp.sec = milliseconds / 1000;
  msg->header.stamp.nanosec = (milliseconds % 1000) * 1000000;
  msg->header.frame_id = frame;
  return msg;
}
using Sync = terrain_analysis::ScanPoseSync;
}

TEST(ScanPoseSync, DispatchesValidPairImmediately)
{
  int count = 0;
  Sync sync([&](auto, auto) {++count;});
  sync.addPose(sample<Sync::Pose>(1000));
  sync.addCloud(sample<Sync::Cloud>(1020));
  EXPECT_EQ(count, 1);
  sync.addPose(sample<Sync::Pose>(1040));
  EXPECT_EQ(count, 1);
}

TEST(ScanPoseSync, ReplacesPendingCloudAndRejectsStaleOrWrongFrame)
{
  int count = 0;
  Sync::Cloud::ConstSharedPtr dispatched;
  Sync sync([&](auto, auto cloud) {++count; dispatched = cloud;});
  sync.addPose(sample<Sync::Pose>(1000));
  sync.addCloud(sample<Sync::Cloud>(1100));
  auto latest = sample<Sync::Cloud>(1200);
  sync.addCloud(latest);
  sync.addPose(sample<Sync::Pose>(1200, "map"));
  EXPECT_EQ(count, 0);
  sync.addPose(sample<Sync::Pose>(1160));
  EXPECT_EQ(count, 1);
  EXPECT_EQ(dispatched, latest);
}

TEST(ScanPoseSync, ContinuesThroughDifferentInputRates)
{
  int count = 0;
  Sync sync([&](auto, auto) {++count;});
  for (int time = 1000; time < 3000; time += 10) {
    if (time % 20 == 0) {sync.addPose(sample<Sync::Pose>(time));}
    if (time % 50 == 0) {sync.addCloud(sample<Sync::Cloud>(time + 2));}
  }
  EXPECT_EQ(count, 40);
}
