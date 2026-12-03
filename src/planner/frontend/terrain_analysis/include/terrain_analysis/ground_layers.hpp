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

#ifndef TERRAIN_ANALYSIS__GROUND_LAYERS_HPP_
#define TERRAIN_ANALYSIS__GROUND_LAYERS_HPP_

#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace terrain_analysis
{

struct GroundContact
{
  float x, y, z;
  double sx = 0.0, sy = 0.0;

  double height(float px, float py) const
  {
    return z + sx * (px - x) + sy * (py - y);
  }
};

// XY 只负责索引，同一列可以有多层；地面是从车底可连续行驶到达的实测支撑层。
class GroundLayers
{
public:
  GroundLayers(float cell_size, float extent, double max_slope_deg, double memory_seconds = 3.0)
  : cell_size_(cell_size), width_(grid_width(extent, cell_size)),
    gradient_(slope_gradient(max_slope_deg)), memory_seconds_(memory_seconds),
    columns_(static_cast<std::size_t>(width_) * width_)
  {
    if (!std::isfinite(memory_seconds_) || memory_seconds_ < 0.0) {
      throw std::invalid_argument("支撑面记忆时间必须为非负有限数");
    }
  }

  void reset(float x, float y, double stamp = 0.0)
  {
    if (stamp < stamp_) {
      memory_.clear();
      scans_.clear();
    }
    stamp_ = stamp;
    while (!scans_.empty() && stamp - scans_.front().stamp > memory_seconds_) {
      scans_.pop_front();
    }
    origin_x_ = std::floor(x / cell_size_) * cell_size_ - (width_ / 2) * cell_size_;
    origin_y_ = std::floor(y / cell_size_) * cell_size_ - (width_ / 2) * cell_size_;
    for (auto & column : columns_) {
      column.samples.clear();
      column.faces.clear();
      column.begin = column.end = 0;
      column.ground = -1;
    }
    layers_.clear();
    for (const auto & sample : memory_) {
      if (stamp - sample.stamp <= memory_seconds_) {
        add(sample.x, sample.y, sample.z, sample.stamp, false);
      }
    }
  }

  void add(float x, float y, float z, double stamp = 0.0, bool measured = true)
  {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      return;
    }
    const int cell = index(x, y);
    if (cell >= 0) {
      columns_[cell].samples.push_back({x, y, z, stamp, measured});
    }
  }

  void connect(
    float robot_x, float robot_y, float sensor_z, float expected_ground_z, float vehicle_height)
  {
    robot_x_ = robot_x;
    robot_y_ = robot_y;
    expected_ground_z_ = expected_ground_z;
    vehicle_height_ = vehicle_height;
    make_layers();
    for (auto & layer : layers_) {
      if (vertical_face(columns_[layer.cell], layer.x, layer.y, layer.z)) {
        continue;
      }
      // 使用回波实际位置验证平面有二维延伸。窄立面即使恰好跨过格线也不能成为斜坡。
      float first_x = 0.0f, first_y = 0.0f, first_z = 0.0f, first_distance = 0.0f;
      for_each_neighbour(
        layer, [&](int neighbour, float distance) {
          if (neighbour < 0 || layer.supported) {
            return;
          }
          const float dx = layers_[neighbour].x - layer.x;
          const float dy = layers_[neighbour].y - layer.y;
          const float dz = layers_[neighbour].z - layer.z;
          if (first_distance == 0.0f) {
            first_x = dx;
            first_y = dy;
            first_z = dz;
            first_distance = distance;
          } else {
            // 两条斜向边分别够缓，平面的实际最大坡度仍可能超过车体上限。
            const float area = std::abs(first_x * dy - first_y * dx);
            const float tolerance = kNoise * std::max(first_distance, distance);
            const float rise = std::hypot(first_z * dy - first_y * dz, first_x * dz - first_z * dx);
            layer.supported = area > tolerance && rise <= gradient_ * area + tolerance;
          }
        });
    }
    // 支撑面连通只取决于地面本身。净高在 height() 中检测；在这里用
    // 梁底高度删除地面，会失去判断同一根梁和梁后近地回波的高度基准。

    // 有机器人 TF 时以车底高度为锚，通过邻近可见回波选初始支撑层。
    int seed = -1;
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < layers_.size(); ++i) {
      const auto & layer = layers_[i];
      const float distance = std::hypot(layer.x - robot_x, layer.y - robot_y);
      const float offset = std::isfinite(expected_ground_z) ?
        std::abs(layer.z - expected_ground_z) : sensor_z - layer.z;
      if (!layer.supported || distance > kSeedRadius || layer.z >= sensor_z - kNoise ||
        (std::isfinite(expected_ground_z) && offset > maximum_rise(cell_size_ * std::sqrt(2.0f))))
      {
        continue;
      }
      const float score = distance + 2.0f * offset;
      if (score < best) {
        best = score;
        seed = static_cast<int>(i);
      }
    }
    if (seed < 0) {
      return;
    }

    using Entry = std::pair<float, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pending;
    layers_[seed].distance = 0.0f;
    pending.emplace(0.0f, seed);
    while (!pending.empty()) {
      const auto entry = pending.top();
      pending.pop();
      auto & layer = layers_[entry.second];
      if (entry.first != layer.distance) {
        continue;
      }
      auto & column = columns_[layer.cell];
      if (column.ground < 0) {
        column.ground = entry.second;
      }
      for_each_neighbour(
        layer, [&](int neighbour, float distance) {
          if (neighbour < 0) {
            return;
          }
          auto & next = layers_[neighbour];
          const float cost = layer.distance + distance + std::abs(layer.z - next.z);
          if (next.supported && cost < next.distance && nearest(next, layer.cell) == entry.second) {
            next.distance = cost;
            pending.emplace(cost, neighbour);
          }
        });
    }
    // 只保留沿实测点云连通的支撑面。遮挡期间可用既有观测，过期时不会被读回刷新。
    memory_.clear();
    for (const auto & layer : layers_) {
      if (std::isfinite(layer.distance) && stamp_ - layer.stamp <= memory_seconds_) {
        memory_.push_back({layer.x, layer.y, layer.z, layer.stamp});
      }
    }
  }

  template<typename PointRange>
  void rememberSupport(const PointRange & points, const GroundContact & contact)
  {
    if (!scans_.empty() && scans_.back().stamp == stamp_) {scans_.pop_back();}
    scans_.push_back({origin_x_, origin_y_, stamp_, contact, {}});
    auto & scan = scans_.back();
    // 支撑点与梁底必须保留同一帧的观测。滚动体素在后续扫描中会替换
    // 旧地面点，不能因此把已经留下的梁边回波改用另一帧的裸高程比较。
    for (const auto & point : points) {
      const int cell = index(point.x, point.y);
      if (cell < 0 || columns_[cell].ground < 0) {continue;}
      const auto & layer = layers_[columns_[cell].ground];
      if (std::abs(point.z - layer.z) < maximum_rise(cell_size_)) {
        scan.columns[cell].push_back({point.x, point.y, point.z, stamp_, true});
      }
    }
  }

  bool height(
    float x, float y, float z, float & above_ground,
    double observation_stamp = std::numeric_limits<double>::quiet_NaN()) const
  {
    const int cell = index(x, y);
    if (cell < 0) {
      return false;
    }
    if (!std::isfinite(observation_stamp)) {observation_stamp = stamp_;}
    const auto * face = vertical_face(columns_[cell], x, y, z);
    int selected = columns_[cell].ground;
    if (selected < 0) {
      float best = std::numeric_limits<float>::infinity();
      const int row = cell / width_, col = cell % width_;
      // 已观察到的立面遮住周围地面，可从更远的连通支撑点获取其高度参考。
      const int search = face ? kConnectionCells * 2 : kNeighbourCells;
      for (int dy = -search; dy <= search; ++dy) {
        for (int dx = -search; dx <= search; ++dx) {
          if (!inside(col + dx, row + dy)) {
            continue;
          }
          const int nearby = columns_[(row + dy) * width_ + col + dx].ground;
          if (nearby >= 0) {
            const auto & layer = layers_[nearby];
            const float distance = std::hypot(layer.x - x, layer.y - y);
            if (distance < best) {
              best = distance;
              selected = nearby;
            }
          }
        }
      }
    }
    if (selected < 0) {
      // 没有邻近支撑回波时，已确认的立面仍可阻挡车辆当前高度带。
      const bool intersects_vehicle = face && face->top > expected_ground_z_ + kNoise &&
        face->bottom < expected_ground_z_ + vehicle_height_;
      if (!std::isfinite(expected_ground_z_) ||
        (!intersects_vehicle && std::hypot(x - robot_x_, y - robot_y_) > kSeedRadius))
      {
        return false;
      }
    }
    const float support_z = selected >= 0 ? layers_[selected].z : expected_ground_z_;
    above_ground = z - support_z;
    const bool check_clearance =
      selected >= 0 && std::abs(above_ground - vehicle_height_) < 2 * kNoise;
    if (check_clearance) {
      // 梁前缘也是竖直面。先在正确的参考系中判净高，立面证据才参与障碍投影。
      above_ground = clearance_height(cell, selected, x, y, z, observation_stamp, face);
    }
    if (face && face->top > z - above_ground + kNoise) {
      // 高些的回波证实了竖直障碍；把同一立面上较低的可见点一起投影到平面。
      // 停车距离应从立面前缘算，不能等到雷达扫见物体背后的顶面。
      const float top = above_ground + (face->top - z);
      if (above_ground < vehicle_height_) {
        above_ground = std::max(above_ground, std::min(top, vehicle_height_ - kNoise));
      }
      return true;
    }
    if (!check_clearance && (std::abs(above_ground) <= kNoise ||
      (selected >= 0 && above_ground > kNoise &&
      is_supported_return(cell, x, y, z, layers_[selected]))))
    {
      above_ground = 0.0f;
    }
    return true;
  }

private:
  // 分层与连通容差按点云噪声和水平格距定义，独立于车高与场地坐标。
  static constexpr float kNoise = 0.025f;
  static constexpr float kSeedRadius = 0.9f;
  static constexpr int kNeighbourCells = 2;
  static constexpr int kConnectionCells = 3;

  struct Sample
  {
    float x, y, z;
    double stamp;
    bool measured = false;
  };
  struct SupportScan
  {
    float origin_x, origin_y;
    double stamp;
    GroundContact contact;
    std::unordered_map<int, std::vector<Sample>> columns;
  };
  struct Face
  {
    float bottom, top;
    double x, y, nx, ny;
    double min_tangent, max_tangent;
  };
  struct Column
  {
    std::vector<Sample> samples;
    std::vector<Face> faces;
    int begin = 0, end = 0, ground = -1;
  };
  struct Layer
  {
    float x, y, z;
    int cell;
    double stamp;
    bool supported = false;
    float distance = std::numeric_limits<float>::infinity();
  };

  static int grid_width(float extent, float cell_size)
  {
    if (!std::isfinite(extent) || extent <= 0.0f || !std::isfinite(cell_size) ||
      cell_size <= 0.0f || extent / cell_size > std::sqrt(std::numeric_limits<int>::max()))
    {
      throw std::invalid_argument("支撑层网格尺寸无效");
    }
    return static_cast<int>(std::ceil(extent / cell_size));
  }

  static double slope_gradient(double angle)
  {
    if (!std::isfinite(angle) || angle < 0.0 || angle >= 90.0) {
      throw std::invalid_argument("地面坡度必须位于 [0, 90) 度");
    }
    return std::tan(angle * std::acos(-1.0) / 180.0);
  }

  bool is_supported_return(int cell, float x, float y, float z, const Layer & active) const
  {
    const int row = cell / width_, col = cell % width_;
    const float extent = cell_size_ * std::sqrt(2.0f);
    const float within_layer = maximum_rise(extent);
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (!inside(col + dx, row + dy)) {
          continue;
        }
        const auto & column = columns_[(row + dy) * width_ + col + dx];
        for (int i = column.begin; i < column.end; ++i) {
          const auto & layer = layers_[i];
          const float gap = std::hypot(layer.x - x, layer.y - y);
          const bool same_level_as_robot = std::isfinite(expected_ground_z_) &&
            std::abs(layer.z - expected_ground_z_) + kNoise <
            std::abs(active.z - expected_ground_z_);
          // 稀疏回波可能暂时切断远处的上层通路。实测平面与车辆支撑层同高时，
          // 不能拿另一层的地面计算它的障碍高度。无平面证据的台阶边、墙和梁底保留。
          const bool same_deck = layer.supported && same_level_as_robot &&
            std::abs(layer.z - expected_ground_z_) <= within_layer &&
            layer.z - active.z > within_layer;
          const bool connected = std::isfinite(layer.distance) &&
            (same_level_as_robot || layer.distance <= active.distance + extent);
          if (gap <= extent && (connected || same_deck) &&
            std::abs(z - layer.z) <= kNoise + gradient_ * gap)
          {
            return true;
          }
        }
      }
    }
    return false;
  }

  bool inside(int col, int row) const
  {
    return col >= 0 && row >= 0 && col < width_ && row < width_;
  }

  int index(float x, float y) const
  {
    if (!std::isfinite(x) || !std::isfinite(y)) {
      return -1;
    }
    const int col = static_cast<int>(std::floor((x - origin_x_) / cell_size_));
    const int row = static_cast<int>(std::floor((y - origin_y_) / cell_size_));
    return inside(col, row) ? row * width_ + col : -1;
  }

  struct Plane
  {
    double x = 0.0, y = 0.0, z = 0.0;
    double sx = 0.0, sy = 0.0, offset = 0.0;
    bool valid = false;
    float nearest = std::numeric_limits<float>::infinity();

    float height(float px, float py) const
    {
      const double rise = offset + sx * (px - x) + sy * (py - y);
      return z + std::max<double>(-kNoise, std::min<double>(kNoise, rise));
    }
  };

  const SupportScan * support_scan(double stamp) const
  {
    const auto it = std::lower_bound(
      scans_.begin(), scans_.end(), stamp - 0.001,
      [](const SupportScan & scan, double time) {return scan.stamp < time;});
    return it != scans_.end() && std::abs(it->stamp - stamp) <= 0.001 ? &*it : nullptr;
  }

  static bool contact_matches_floor(
    const GroundContact & contact, const Plane & floor,
    float x, float y)
  {
    // 用同帧车底坐标系消除姿态误差，只在近场缺少直视地面回波、并且
    // 连通支撑层证实两处属于同一平面时使用。台阶和坡折仍按实测支撑面判定。
    return floor.valid && std::isfinite(contact.z) &&
           std::hypot(contact.x - x, contact.y - y) <= 2.0 &&
           std::hypot(floor.x - x, floor.y - y) <= 0.35 &&
           std::hypot(contact.sx - floor.sx, contact.sy - floor.sy) <= 0.05 &&
           std::abs(contact.height(x, y) - floor.height(x, y)) <= kNoise;
  }

  float clearance_height(
    int cell, int selected, float x, float y, float z, double stamp, const Face * face) const
  {
    const auto & support = layers_[selected];
    const auto history = ground_plane(support, stamp);
    auto same_scan = ground_plane(support, stamp, &history);
    const auto * recorded = support_scan(stamp);
    const bool contact_valid = recorded && contact_matches_floor(recorded->contact, history, x, y);
    if ((!same_scan.valid || same_scan.nearest > 0.18f) && contact_valid) {
      const auto & contact = recorded->contact;
      return (z - contact.height(x, y)) / std::hypot(1.0, std::hypot(contact.sx, contact.sy));
    }
    if (!same_scan.valid) {
      same_scan = ground_plane(support, stamp, &history, 8);
    }
    if (same_scan.valid) {
      return z - same_scan.height(x, y);
    }
    if (!face) {
      const auto & column = columns_[cell];
      for (int i = column.begin; i < column.end; ++i) {
        const auto & surface = layers_[i];
        // 有二维支撑证据的顶面以同层回波的均值判定，单帧孤点仍按实测高度处理。
        if (i != selected && surface.supported && std::abs(z - surface.z) <= 0.006f) {
          return surface.z - history.height(surface.x, surface.y);
        }
      }
    }
    return z - history.height(x, y);
  }

  struct PlaneFit
  {
    double sw = 0, sum_x = 0, sum_y = 0, sum_z = 0;
    double xx = 0, yy = 0, xy = 0, xz = 0, yz = 0;

    void add(double u, double v, double dz, double w)
    {
      sw += w;
      sum_x += w * u;
      sum_y += w * v;
      sum_z += w * dz;
      xx += w * u * u;
      yy += w * v * v;
      xy += w * u * v;
      xz += w * u * dz;
      yz += w * v * dz;
    }

    bool solve(Plane & plane, double minimum_determinant) const
    {
      if (sw == 0.0) {return false;}
      const double var_x = xx - sum_x * sum_x / sw;
      const double var_y = yy - sum_y * sum_y / sw;
      const double cov_xy = xy - sum_x * sum_y / sw;
      const double cov_xz = xz - sum_x * sum_z / sw;
      const double cov_yz = yz - sum_y * sum_z / sw;
      const double determinant = var_x * var_y - cov_xy * cov_xy;
      if (determinant <= minimum_determinant) {return false;}
      plane.sx = (var_y * cov_xz - cov_xy * cov_yz) / determinant;
      plane.sy = (var_x * cov_yz - cov_xy * cov_xz) / determinant;
      plane.offset = (sum_z - plane.sx * sum_x - plane.sy * sum_y) / sw;
      plane.valid = true;
      return true;
    }
  };

  // 同帧拟合只用和已连通支撑层一致的原始回波，排除立面和其他高程层。
  Plane ground_plane(
    const Layer & origin, double stamp, const Plane * history = nullptr,
    int search_cells = kConnectionCells) const
  {
    const int row = origin.cell / width_, col = origin.cell % width_;
    const auto * recorded = history ? support_scan(stamp) : nullptr;
    int offset_x = 0, offset_y = 0;
    if (recorded) {
      offset_x = std::lround((origin_x_ - recorded->origin_x) / cell_size_);
      offset_y = std::lround((origin_y_ - recorded->origin_y) / cell_size_);
    }
    PlaneFit fit;
    Plane plane{origin.x, origin.y, origin.z};
    int observed_columns = 0;
    for (int dy = -search_cells; dy <= search_cells; ++dy) {
      for (int dx = -search_cells; dx <= search_cells; ++dx) {
        if (!inside(col + dx, row + dy)) {continue;}
        const auto & column = columns_[(row + dy) * width_ + col + dx];
        const int index = column.ground;
        if (index < 0) {continue;}
        const auto & sample = layers_[index];
        const double u = sample.x - origin.x, v = sample.y - origin.y;
        const double dz = sample.z - origin.z;
        if (std::abs(dz) > gradient_ * std::hypot(u, v) + 0.010 ||
          (history && std::abs(dz - history->sx * u - history->sy * v) > kNoise))
        {
          continue;
        }
        const double weight = 1.0 / (1.0 + dx * dx + dy * dy);
        if (history) {
          // 各列等权，避免密集扫到的路沿支配拟合。
          double sx = 0.0, sy = 0.0, sz = 0.0;
          int count = 0;
          const auto * candidates = &column.samples;
          if (recorded) {
            const int sx = col + dx + offset_x, sy = row + dy + offset_y;
            if (!inside(sx, sy)) {continue;}
            const auto scan_column = recorded->columns.find(sy * width_ + sx);
            if (scan_column == recorded->columns.end()) {continue;}
            candidates = &scan_column->second;
          }
          for (const auto & point : *candidates) {
            if (!point.measured || std::abs(point.stamp - stamp) > 0.001 ||
              std::abs(point.z - history->height(point.x, point.y)) > 0.018f)
            {
              continue;
            }
            sx += point.x - origin.x;
            sy += point.y - origin.y;
            sz += point.z - origin.z;
            plane.nearest =
              std::min(plane.nearest, std::hypot(point.x - origin.x, point.y - origin.y));
            ++count;
          }
          if (count != 0) {
            fit.add(sx / count, sy / count, sz / count, weight);
            ++observed_columns;
          }
        } else {
          const double dt = std::abs(stamp - sample.stamp) / 0.20;
          fit.add(u, v, dz, weight / (1.0 + dt * dt));
        }
      }
    }
    if ((history && observed_columns < 5) || !fit.solve(plane, history ? 1e-5 : 1e-7) ||
      std::hypot(plane.sx, plane.sy) > gradient_)
    {
      return {origin.x, origin.y, origin.z};
    }
    return plane;
  }

  static const Face * vertical_face(const Column & column, float x, float y, float z)
  {
    for (const auto & face : column.faces) {
      const double dx = x - face.x, dy = y - face.y;
      const double tangent = dx * face.ny - dy * face.nx;
      // 相同的水平网格可能同时包含侧墙和悬空梁边，只关联到实际立面投影。
      if (z > face.bottom + kNoise && z <= face.top + kNoise &&
        std::abs(dx * face.nx + dy * face.ny) <= kNoise &&
        tangent >= face.min_tangent - kNoise && tangent <= face.max_tangent + kNoise)
      {
        return &face;
      }
    }
    return nullptr;
  }

  void find_vertical_faces(Column & column) const
  {
    const auto & samples = column.samples;
    for (std::size_t first = 0, last = 0; first < samples.size(); first = last + 1) {
      last = first;
      int levels = 1;
      float level_z = samples[first].z;
      while (last + 1 < samples.size() && samples[last + 1].z - samples[last].z <= cell_size_) {
        ++last;
        if (samples[last].z - level_z > kNoise) {
          level_z = samples[last].z;
          ++levels;
        }
      }
      // 真正立面有多个分开的高程样本，并在 XY 投影中沿法向成窄带。
      // 上下层平面与中间少量噪声在一列重叠时，仍具有明显的二维平面宽度。
      const auto & bottom = samples[first];
      const auto & top = samples[last];
      const float width = std::hypot(top.x - bottom.x, top.y - bottom.y);
      if (levels >= 4 && top.z - bottom.z > maximum_rise(width) + kNoise) {
        Face face{bottom.z, top.z, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        if (thin_projection(samples, first, last, face)) {column.faces.push_back(face);}
      }
    }
  }

  static bool thin_projection(
    const std::vector<Sample> & samples, std::size_t first, std::size_t last, Face & face)
  {
    double x = 0.0, y = 0.0, xx = 0.0, xy = 0.0, yy = 0.0;
    for (std::size_t i = first; i <= last; ++i) {
      const double dx = samples[i].x - samples[first].x;
      const double dy = samples[i].y - samples[first].y;
      x += dx;
      y += dy;
      xx += dx * dx;
      xy += dx * dy;
      yy += dy * dy;
    }
    const double count = last - first + 1;
    const double var_x = (xx - x * x / count) / count;
    const double var_y = (yy - y * y / count) / count;
    const double cov = (xy - x * y / count) / count;
    const double normal_variance = (var_x + var_y - std::hypot(var_x - var_y, 2.0 * cov)) / 2.0;
    if (normal_variance > kNoise * kNoise) {return false;}
    const double theta = 0.5 * std::atan2(2 * cov, var_x - var_y);
    face.x = samples[first].x + x / count;
    face.y = samples[first].y + y / count;
    face.nx = -std::sin(theta);
    face.ny = std::cos(theta);
    for (std::size_t i = first; i <= last; ++i) {
      const double tangent =
        (samples[i].x - face.x) * face.ny - (samples[i].y - face.y) * face.nx;
      face.min_tangent = std::min(face.min_tangent, tangent);
      face.max_tangent = std::max(face.max_tangent, tangent);
    }
    return true;
  }

  void make_layers()
  {
    const float layer_span = kNoise + gradient_ * cell_size_;
    for (std::size_t cell = 0; cell < columns_.size(); ++cell) {
      auto & column = columns_[cell];
      auto & samples = column.samples;
      std::sort(
        samples.begin(), samples.end(), [](const Sample & a, const Sample & b) {
          return a.z < b.z;
        });
      find_vertical_faces(column);
      column.begin = static_cast<int>(layers_.size());
      for (std::size_t start = 0; start < samples.size(); ) {
        std::size_t end = start;
        Sample sum{0.0f, 0.0f, 0.0f, -std::numeric_limits<double>::infinity()};
        while (end < samples.size() && samples[end].z <= samples[start].z + layer_span) {
          sum.x += samples[end].x;
          sum.y += samples[end].y;
          sum.z += samples[end].z;
          sum.stamp = std::max(sum.stamp, samples[end++].stamp);
        }
        const float count = end - start;
        layers_.push_back(
          {sum.x / count, sum.y / count, sum.z / count,
            static_cast<int>(cell), sum.stamp});
        start = end;
      }
      column.end = static_cast<int>(layers_.size());
    }
  }

  float maximum_rise(float distance) const
  {
    return kNoise + gradient_ * std::min(distance, cell_size_ * std::sqrt(2.0f));
  }

  int nearest(const Layer & from, int target) const
  {
    const auto & column = columns_[target];
    int result = -1;
    float best = std::numeric_limits<float>::infinity();
    for (int i = column.begin; i < column.end; ++i) {
      const auto & to = layers_[i];
      const float distance = std::hypot(to.x - from.x, to.y - from.y);
      const float height = std::abs(to.z - from.z);
      // 隔着较大的空洞只能合并同一高度带，跨高程的坡道需要中间回波。
      const float allowed_rise = distance <= cell_size_ * std::sqrt(2.0f) + kNoise ?
        maximum_rise(distance) : kNoise;
      if (height <= allowed_rise && height < best) {
        best = height;
        result = i;
      }
    }
    return result;
  }

  template<typename F>
  void for_each_neighbour(const Layer & layer, F callback) const
  {
    const int row = layer.cell / width_, col = layer.cell % width_;
    for (int dy = -kConnectionCells; dy <= kConnectionCells; ++dy) {
      for (int dx = -kConnectionCells; dx <= kConnectionCells; ++dx) {
        if ((dx == 0 && dy == 0) || !inside(col + dx, row + dy)) {
          continue;
        }
        const int target = (row + dy) * width_ + col + dx;
        const int neighbour = nearest(layer, target);
        if (neighbour >= 0) {
          const auto & point = layers_[neighbour];
          callback(neighbour, std::hypot(point.x - layer.x, point.y - layer.y));
        }
      }
    }
  }

  float cell_size_;
  int width_;
  float gradient_;
  double memory_seconds_;
  double stamp_ = 0.0;
  float robot_x_ = 0.0f, robot_y_ = 0.0f;
  float expected_ground_z_ = std::numeric_limits<float>::quiet_NaN();
  float vehicle_height_ = 0.0f;
  float origin_x_ = 0.0f, origin_y_ = 0.0f;
  std::vector<Column> columns_;
  std::vector<Layer> layers_;
  std::vector<Sample> memory_;
  std::deque<SupportScan> scans_;
};

}  // namespace terrain_analysis

#endif  // TERRAIN_ANALYSIS__GROUND_LAYERS_HPP_
