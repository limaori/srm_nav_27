// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <initializer_list>
#include <utility>

#include "srm27_minco_controller/passage_preview.hpp"

namespace
{

using srm27_minco_controller::PassageLane;
using srm27_minco_controller::PassagePreview;
using srm27_minco_controller::previewPassage;

const std::vector<PassageLane> lanes{{1.0, 3.0, 1.0, 0.35}};

nav_msgs::msg::Path path(std::initializer_list<std::pair<double, double>> coordinates)
{
  nav_msgs::msg::Path out;
  for (const auto & [x, y] : coordinates) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    out.poses.push_back(pose);
  }
  return out;
}

TEST(PassagePreview, AlignsBeforeBothEntrances)
{
  const auto east = previewPassage(path({{0, 1}, {4, 1}}), lanes, 0, 1);
  ASSERT_TRUE(east);
  EXPECT_NEAR(east->distance, 1.0, 0.04);
  const auto west = previewPassage(path({{4, 1}, {0, 1}}), lanes, 4, 1);
  ASSERT_TRUE(west);
  EXPECT_NEAR(west->distance, 1.0, 0.04);
}

TEST(PassagePreview, SkipsTransversePathsAndNewDetours)
{
  EXPECT_FALSE(previewPassage(path({{0, 0.55}, {4, 0.55}}), lanes, 0, 0.55));
  EXPECT_FALSE(previewPassage(path({{2, 0}, {2, 2}}), lanes, 2, 0.5));
  EXPECT_FALSE(previewPassage(path({{0, 0.75}, {4, 0.75}}), lanes, 0, 0.75));
  EXPECT_FALSE(previewPassage(path({{1, 0}, {3, 2.5}}), lanes, 1, 0));
  const PassagePreview east{0.0, 0, 1};
  EXPECT_FALSE(previewPassage(path({{0.7, 1}, {0.8, 1}, {0.8, 0}, {4, 0}}), lanes, 0.7, 1, east));
  EXPECT_FALSE(previewPassage(path({{1.2, 1}, {0.6, 0.9}, {0, 0.2}, {4, 0}}), lanes, 1.2, 1, east));
}

TEST(PassagePreview, HoldsUntilRearClearsAndIgnoresTraversedSegments)
{
  const auto route = path({{0.0, 1.0}, {4.0, 1.0}});
  const PassagePreview east{0.0, 0, 1};
  EXPECT_TRUE(previewPassage(route, lanes, 3.20, 1.0, east));
  EXPECT_FALSE(previewPassage(route, lanes, 3.40, 1.0, east));
  EXPECT_FALSE(previewPassage(route, lanes, 3.40, 1.0));
}

}  // namespace
