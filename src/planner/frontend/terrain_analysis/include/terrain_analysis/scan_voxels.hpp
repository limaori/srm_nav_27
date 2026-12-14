// Copyright 2026 SRM
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the SRM nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef TERRAIN_ANALYSIS__SCAN_VOXELS_HPP_
#define TERRAIN_ANALYSIS__SCAN_VOXELS_HPP_

#include <limits>
#include <vector>

#include "pcl/common/point_tests.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl/point_types.h"

namespace terrain_analysis
{

// 滚动点云的 intensity 保存观测时刻。每格保留最新的真实回波，
// 同帧多点取距质心最近者，避免求均值生成不存在的坐标和时间。
inline void sampleScanVoxels(
  pcl::VoxelGrid<pcl::PointXYZI> & filter,
  const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & input,
  pcl::PointCloud<pcl::PointXYZI> & output)
{
  filter.setSaveLeafLayout(true);
  filter.setInputCloud(input);
  filter.filter(output);
  if (output.empty()) {return;}
  std::vector<const pcl::PointXYZI *> selected(output.size(), nullptr);
  std::vector<float> distance(output.size(), std::numeric_limits<float>::infinity());
  for (const auto & point : input->points) {
    if (!pcl::isFinite(point)) {continue;}
    const int i = filter.getCentroidIndexAt(filter.getGridCoordinates(point.x, point.y, point.z));
    if (i < 0) {continue;}
    const float squared_distance =
      (point.getVector3fMap() - output[i].getVector3fMap()).squaredNorm();
    if (!selected[i] || point.intensity > selected[i]->intensity ||
      (point.intensity == selected[i]->intensity && squared_distance < distance[i]))
    {
      selected[i] = &point;
      distance[i] = squared_distance;
    }
  }
  for (std::size_t i = 0; i < output.size(); ++i) {
    if (selected[i]) {output[i] = *selected[i];}
  }
}

}  // namespace terrain_analysis

#endif  // TERRAIN_ANALYSIS__SCAN_VOXELS_HPP_
