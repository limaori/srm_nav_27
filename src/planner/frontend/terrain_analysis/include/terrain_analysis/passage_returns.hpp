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

#pragma once

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "srm27_map_core/passage.hpp"

namespace terrain_analysis
{

enum class PassageReturn { general, floor, obstacle, overhead };

struct PassageProfile
{
  srm27_map_core::Passage lane;
  double cross_grade;
  double clearance;
  std::vector<Eigen::Vector2d> floor;

  double floorAt(double along) const
  {
    if (floor.empty()) {return 0.0;}
    auto end = std::upper_bound(
      floor.begin(), floor.end(), along,
      [](double position, const Eigen::Vector2d & knot) {return position < knot.x();});
    if (end == floor.begin()) {return floor.front().y();}
    if (end == floor.end()) {return floor.back().y();}
    const auto & start = *std::prev(end);
    return start.y() + (along - start.x()) * (end->y() - start.y()) / (end->x() - start.x());
  }
};

inline std::vector<PassageProfile> parsePassageProfiles(
  const std::vector<double> & model, const std::vector<double> & surfaces, double vehicle_height)
{
  const auto lanes = srm27_map_core::parsePassages(model);
  std::vector<PassageProfile> result;
  std::size_t offset = 0;
  for (const auto & lane : lanes) {
    if (surfaces.size() - offset < 3) {
      throw std::invalid_argument("每条通道需要标定横坡、净高和支撑面");
    }
    const double grade = surfaces[offset++], clearance = surfaces[offset++];
    const double count = surfaces[offset++];
    if (std::abs(grade) > 0.5 || !std::isfinite(grade) || !std::isfinite(clearance) ||
      clearance <= vehicle_height || clearance > 2.0 || !std::isfinite(count) ||
      count < 0.0 || count != std::floor(count) || count > (surfaces.size() - offset) / 2)
    {
      throw std::invalid_argument("通道横坡、标定净高或纵向地面点数无效");
    }
    PassageProfile profile{lane, grade, clearance, {}};
    for (std::size_t i = 0; i < static_cast<std::size_t>(count); ++i) {
      const double along = surfaces[offset++], z = surfaces[offset++];
      if (!std::isfinite(along) || !std::isfinite(z) ||
        (!profile.floor.empty() && along <= profile.floor.back().x()))
      {
        throw std::invalid_argument("通道纵向地面点必须沿通道轴严格递增");
      }
      profile.floor.emplace_back(along, z);
    }
    result.push_back(std::move(profile));
  }
  if (offset != surfaces.size()) {
    throw std::invalid_argument("通道和支撑面数量不一致");
  }
  return result;
}

struct PassageFloorAnchor
{
  double height{0.0};
  double along_grade{0.0};
  double cross_grade{0.0};

  double at(double along, double cross) const
  {
    return height + along * along_grade + cross * cross_grade;
  }
};

class PassageReturns
{
public:
  PassageReturns() = default;

  PassageReturns(
    const std::vector<PassageProfile> & profiles, const Eigen::Isometry2d & map_from_odom,
    const Eigen::Vector3d & body_contact,
    std::vector<std::optional<PassageFloorAnchor>> & vertical_origins,
    std::optional<Eigen::Vector2d> odom_grade = std::nullopt)
  {
    vertical_origins.resize(profiles.size());
    if (!body_contact.allFinite() || !map_from_odom.matrix().allFinite()) {return;}
    const Eigen::Vector2d body_map = map_from_odom * body_contact.head<2>();
    for (std::size_t i = 0; i < profiles.size(); ++i) {
      const auto & profile = profiles[i];
      const auto body = profile.lane.project(body_map);
      auto & origin = vertical_origins[i];
      // 车辆俯仰经过坡折时，车底中点会暂时偏离车轮接触面。入口标定后沿用同一里程计高程。
      if (std::abs(body.y()) > profile.lane.half_width ||
        body.x() < -0.65 || body.x() > profile.lane.length + 0.65)
      {
        origin.reset();
        // 车体处于雷达可扫到门洞的范围内但尚未对中时，先用洞口前后地面回波验证支撑面。
        // 缺少匹配证据时维持普通地形分类，以免在相邻的另一高度层误认梁底。
        const double portal_mid = 0.5 * (profile.lane.portal_begin + profile.lane.portal_end);
        if (std::hypot(body.x() - portal_mid, body.y()) <= kApproachRange) {
          const auto axis = map_from_odom.linear().transpose() * profile.lane.axis;
          const double clamped_along = std::clamp(body.x(), 0.0, profile.lane.length);
          const double offset = body_contact.z() - profile.floorAt(clamped_along);
          sections_.push_back(
            {body_contact.head<2>(), axis, body.x(), body.y(), {offset}, profile, false, false});
        }
        continue;
      }
      // 平直通道可持续用车底跟踪里程计的缓慢高程漂移，坡道采用入口锚点。
      // 洞外的均匀坡面可重新锚定里程计高程。坡折及梁下继续沿用入口锚点。
      const bool outside_wall = body.x() < profile.lane.wall_begin - profile.lane.half_width ||
        body.x() > profile.lane.wall_end + profile.lane.half_width;
      const bool uniform_floor = std::none_of(
        profile.floor.begin(), profile.floor.end(),
        [&](const Eigen::Vector2d & knot) {
          return std::abs(knot.x() - body.x()) < profile.lane.half_width;
        });
      if (!origin || profile.floor.empty() || (outside_wall && uniform_floor)) {
        PassageFloorAnchor anchor;
        if (!profile.floor.empty() && outside_wall && uniform_floor && odom_grade) {
          // 在均匀的入口坡面上，轮底平面的坡度与标定坡度之差表征里程计水平面的倾斜。
          // 坡折、梁下和姿态不符时不从车体俯仰估计坡面。
          const Eigen::Vector2d measured = map_from_odom.linear() * *odom_grade;
          const double surveyed = (profile.floorAt(body.x() + 0.1) -
            profile.floorAt(body.x() - 0.1)) / 0.2;
          const double along = measured.dot(profile.lane.axis) - surveyed;
          const double cross = measured.dot(profile.lane.normal()) - profile.cross_grade;
          if (std::hypot(along, cross) <= 0.07) {
            anchor.along_grade = along;
            anchor.cross_grade = cross;
          }
        }
        anchor.height = body_contact.z() - profile.floorAt(body.x()) -
          profile.cross_grade * body.y() - anchor.at(body.x(), body.y());
        origin = anchor;
      }
      const auto axis = map_from_odom.linear().transpose() * profile.lane.axis;
      sections_.push_back({body_contact.head<2>(), axis, body.x(), body.y(), *origin, profile});
    }
  }

  // 按梁前后已知支撑面校正本帧高度与纵向倾角基准。分段各取底面簇中值，避免杂波或低障碍主导。
  template<typename Points>
  void registerFloor(const Points & points, bool only_unverified = false)
  {
    constexpr double kHalfSpan = 2.5;
    constexpr double kBinSize = 0.25;
    constexpr std::size_t kBinCount = 20;
    for (auto & section : sections_) {
      if (section.floor_registered || (only_unverified && section.support_verified)) {
        continue;
      }
      const auto & profile = section.profile;
      const auto & lane = profile.lane;
      const double mid = 0.5 * (lane.portal_begin + lane.portal_end);
      // 内圈放宽至 0.12 m 以吸收高速下坡引起的 ZLIO 垂向漂移，同时只取底面簇防上层杂波拉偏。
      const double window = section.in_corridor ? 0.12 : kApproachVerticalWindow;
      std::array<std::vector<double>, kBinCount> samples;
      for (const auto & p : points) {
        const Eigen::Vector2d delta = Eigen::Vector2d(p.x, p.y) - section.body;
        const double along = section.along + section.axis.dot(delta);
        const double cross = section.lateral - section.axis.y() * delta.x() +
          section.axis.x() * delta.y();
        const double offset = along - mid + kHalfSpan;
        if (!(offset >= 0.0 && offset < 2.0 * kHalfSpan &&
          along >= -0.65 && along <= lane.length + 0.65 &&
          std::abs(cross) < lane.half_width - 0.04) ||
          (along >= lane.portal_begin - 0.08 && along <= lane.portal_end + 0.08))
        {
          continue;
        }
        const double residual = p.z - section.anchor.at(along, cross) - profile.floorAt(along) -
          profile.cross_grade * cross;
        if (std::abs(residual) <= window) {
          const auto bin_idx = static_cast<std::size_t>(offset / kBinSize);
          if (bin_idx < kBinCount) {
            samples[bin_idx].push_back(residual);
          }
        }
      }
      std::vector<std::pair<double, double>> bin_obs;
      for (std::size_t idx = 0; idx < kBinCount; ++idx) {
        auto & bin = samples[idx];
        if (bin.size() < 3) {
          continue;
        }
        // 每段只取最底层的连续地面簇，排除梁缘、侧壁边沿和低障碍顶面。
        std::sort(bin.begin(), bin.end());
        auto floor_end = std::upper_bound(bin.begin(), bin.end(), bin.front() + 0.030);
        const auto floor_count = static_cast<std::size_t>(std::distance(bin.begin(), floor_end));
        if (floor_count >= 3) {
          const double bin_along = mid - kHalfSpan + (static_cast<double>(idx) + 0.5) * kBinSize;
          bin_obs.emplace_back(bin_along, bin[floor_count / 2]);
        }
      }
      if (bin_obs.size() < 3) {
        continue;
      }
      // 跨度足够宽且覆盖梁前后两侧时，用 Theil-Sen 中值斜率插值吸收俯仰偏差，避免单侧坡道外推。
      const double span = bin_obs.back().first - bin_obs.front().first;
      const bool straddles_mid = (bin_obs.front().first < mid) && (bin_obs.back().first > mid);
      if (bin_obs.size() >= 4 && span >= 1.5 && straddles_mid) {
        std::vector<double> slopes;
        for (std::size_t i = 0; i < bin_obs.size(); ++i) {
          for (std::size_t j = i + 1; j < bin_obs.size(); ++j) {
            const double da = bin_obs[j].first - bin_obs[i].first;
            if (da >= 0.75) {
              slopes.push_back((bin_obs[j].second - bin_obs[i].second) / da);
            }
          }
        }
        if (!slopes.empty()) {
          std::sort(slopes.begin(), slopes.end());
          const double delta_slope = slopes[slopes.size() / 2];
          if (std::abs(delta_slope) <= 0.07 &&
            std::abs(section.anchor.along_grade + delta_slope) <= 0.07)
          {
            std::vector<double> intercepts;
            intercepts.reserve(bin_obs.size());
            for (const auto & obs : bin_obs) {
              intercepts.push_back(obs.second - delta_slope * (obs.first - mid));
            }
            std::sort(intercepts.begin(), intercepts.end());
            const double intercept = intercepts[intercepts.size() / 2];
            const auto agree = std::count_if(
              intercepts.begin(), intercepts.end(),
              [intercept](double v) {return std::abs(v - intercept) <= 0.015;});
            if (std::abs(intercept) <= window &&
              4 * agree >= 3 * static_cast<int>(intercepts.size()))
            {
              section.anchor.height += intercept - delta_slope * mid;
              section.anchor.along_grade += delta_slope;
              section.support_verified = true;
              section.floor_registered = true;
              continue;
            }
          }
        }
      }
      std::vector<double> offsets;
      offsets.reserve(bin_obs.size());
      for (const auto & obs : bin_obs) {
        offsets.push_back(obs.second);
      }
      std::sort(offsets.begin(), offsets.end());
      const double offset = offsets[offsets.size() / 2];
      const auto agree = std::count_if(
        offsets.begin(), offsets.end(),
        [offset](double v) {return std::abs(v - offset) <= 0.015;});
      if (4 * agree >= 3 * static_cast<int>(offsets.size())) {
        section.anchor.height += offset;
        section.support_verified = true;
        section.floor_registered = true;
      }
    }
  }

  // 当近处地面落入雷达下视盲区时，利用已与车底连通的支撑面网格（含遮挡记忆）校验洞口高程。
  template<typename SupportSource>
  void registerFloorFromSupport(const SupportSource & source)
  {
    constexpr double bin_size = 0.25;
    for (auto & section : sections_) {
      if (section.support_verified ||
        std::abs(section.lateral) > section.profile.lane.half_width + 0.35)
      {
        continue;
      }
      const auto & profile = section.profile;
      const auto & lane = profile.lane;
      const double mid = 0.5 * (lane.portal_begin + lane.portal_end);
      std::array<std::vector<double>, 12> samples;
      source.forEachConnectedSupport(
        [&](const auto & p) {
          const Eigen::Vector2d delta = Eigen::Vector2d(p.x, p.y) - section.body;
          const double along = section.along + section.axis.dot(delta);
          const double cross = section.lateral - section.axis.y() * delta.x() +
          section.axis.x() * delta.y();
          const double offset = along - mid + 1.5;
          const bool between_walls = along >= lane.wall_begin && along <= lane.wall_end;
          const double max_cross = between_walls ? lane.half_width - 0.04 : lane.half_width + 0.35;
          if (!(offset >= 0.0 && offset < 3.0 && std::abs(cross) < max_cross) ||
          (along >= lane.portal_begin - 0.08 && along <= lane.portal_end + 0.08))
          {
            return;
          }
          const double residual = p.z - section.anchor.at(along, cross) - profile.floorAt(along) -
          profile.cross_grade * cross;
          if (std::abs(residual) <= kApproachVerticalWindow) {
            samples[static_cast<std::size_t>(offset / bin_size)].push_back(residual);
          }
        });
      std::vector<double> offsets;
      for (auto & bin : samples) {
        if (bin.empty()) {
          continue;
        }
        std::sort(bin.begin(), bin.end());
        offsets.push_back(bin[bin.size() / 2]);
      }
      if (offsets.size() >= 3) {
        std::sort(offsets.begin(), offsets.end());
        const double offset = offsets[offsets.size() / 2];
        const auto agree = std::count_if(
          offsets.begin(), offsets.end(),
          [offset](double v) {return std::abs(v - offset) <= 0.015;});
        if (4 * agree >= 3 * static_cast<int>(offsets.size())) {
          section.anchor.height += offset;
          section.support_verified = true;
          section.floor_registered = true;
        }
      }
    }
  }

  // 用当前帧新鲜点云统计门洞内是否存在落地实体（低中层回波），区分悬空横梁抖动与真实遮挡物。
  template<typename Points>
  void observePortalObstacles(const Points & fresh_points)
  {
    ceiling_guard_active_ = true;
    for (auto & section : sections_) {
      section.has_grounded_obstacle = false;
      if (!section.support_verified) {continue;}
      const auto & profile = section.profile;
      const auto & lane = profile.lane;
      const double inner_half_width = std::max(0.05, lane.half_width - 0.05);
      const double upper_band = profile.clearance - kCeilingGuardBand;
      int grounded_count = 0;
      for (const auto & p : fresh_points) {
        const Eigen::Vector2d delta = Eigen::Vector2d(p.x, p.y) - section.body;
        const Eigen::Vector2d normal(-section.axis.y(), section.axis.x());
        const double along = section.along + section.axis.dot(delta);
        const double cross = section.lateral + normal.dot(delta);
        if (std::abs(cross) > inner_half_width ||
          along < lane.portal_begin - kRegistrationMargin ||
          along > lane.portal_end + kRegistrationMargin)
        {
          continue;
        }
        const double h = p.z -
          section.anchor.at(along, cross) - profile.floorAt(along) - profile.cross_grade * cross;
        if (h >= 0.05 && h < upper_band) {
          if (++grounded_count >= 3) {
            section.has_grounded_obstacle = true;
            break;
          }
        }
      }
    }
  }

  PassageReturn classify(float x, float y, float z, float & height) const
  {
    for (const auto & section : sections_) {
      if (!section.support_verified) {continue;}
      const auto & profile = section.profile;
      const auto & lane = profile.lane;
      const Eigen::Vector2d delta = Eigen::Vector2d(x, y) - section.body;
      const Eigen::Vector2d normal(-section.axis.y(), section.axis.x());
      const double lateral = normal.dot(delta);
      const double along = section.along + section.axis.dot(delta);
      const double cross = section.lateral + lateral;
      if (std::abs(cross) > lane.half_width + kRegistrationMargin) {
        continue;
      }
      if (along >= lane.portal_begin - kRegistrationMargin &&
        along <= lane.portal_end + kRegistrationMargin)
      {
        height = z -
          section.anchor.at(along, cross) - profile.floorAt(along) - profile.cross_grade * cross;
        // 无落地实体支撑时，梁下 5 cm 内的悬空回波按横梁抖动处理；存在落地障碍则收紧回标定公差。
        const double overhead_floor =
          (ceiling_guard_active_ && !section.has_grounded_obstacle) ?
          (profile.clearance - kCeilingGuardBand) :
          (profile.clearance - kHeightTolerance);
        if (height >= overhead_floor) {
          return PassageReturn::overhead;
        }
        // 梁缘外侧 10 cm 配准带仅吸收横梁回波；低障仍限门洞截面，防误标坡面。
        if (along >= lane.portal_begin && along <= lane.portal_end &&
          std::abs(cross) <= lane.half_width)
        {
          return height >= 0.03f ? PassageReturn::obstacle : PassageReturn::floor;
        }
        continue;
      }
      // 已验证通道在标定路面区间（含纵坡节点）内且贴合标定高程的回波直接归为地面，防跨遮挡坡道误报。
      const double floor_begin =
        profile.floor.empty() ? 0.0 : std::min(0.0, profile.floor.front().x());
      const double floor_end =
        profile.floor.empty() ? lane.length : std::max(lane.length, profile.floor.back().x());
      if (along >= floor_begin && along <= floor_end && std::abs(cross) <= lane.half_width) {
        height = z -
          section.anchor.at(along, cross) - profile.floorAt(along) - profile.cross_grade * cross;
        if (std::abs(height) <= 0.03f) {
          return PassageReturn::floor;
        }
      }
    }
    return PassageReturn::general;
  }

  bool inUnverifiedPortal(float x, float y, bool only_non_approach = false) const
  {
    for (const auto & section : sections_) {
      if (section.support_verified) {continue;}
      const auto & lane = section.profile.lane;
      const Eigen::Vector2d delta = Eigen::Vector2d(x, y) - section.body;
      const Eigen::Vector2d normal(-section.axis.y(), section.axis.x());
      const double along = section.along + section.axis.dot(delta);
      const double cross = section.lateral + normal.dot(delta);
      if (std::abs(cross) <= lane.half_width + kRegistrationMargin &&
        along >= lane.portal_begin - kRegistrationMargin &&
        along <= lane.portal_end + kRegistrationMargin)
      {
        if (only_non_approach &&
          std::abs(section.lateral) <= lane.half_width + 0.35 &&
          delta.norm() <= 2.0)
        {
          continue;
        }
        return true;
      }
    }
    return false;
  }

private:
  // 梁缘归属预留平面位姿误差及栅格离散误差。低层障碍保留原通道截面。
  static constexpr double kRegistrationMargin = 0.10;
  static constexpr double kHeightTolerance = 0.020;
  // 无低中层落地实体时，吸收坡道与隔墙观测下 ±5 cm 的横梁垂向抖动。
  static constexpr double kCeilingGuardBand = 0.050;
  // 覆盖远场地形图探测半径，使斜向与远距接近通道时均可提前锚定洞口地面。
  static constexpr double kApproachRange = 12.0;
  // 允许跨坡道/高台接近洞口的高程差，同时排除明显不同的建筑楼层。
  static constexpr double kApproachVerticalWindow = 0.45;

  struct Section
  {
    Eigen::Vector2d body;
    Eigen::Vector2d axis;
    double along;
    double lateral;
    PassageFloorAnchor anchor;
    PassageProfile profile;
    bool support_verified{true};
    bool in_corridor{true};
    bool floor_registered{false};
    bool has_grounded_obstacle{false};
  };
  bool ceiling_guard_active_{false};
  std::vector<Section> sections_;
};

}  // namespace terrain_analysis
