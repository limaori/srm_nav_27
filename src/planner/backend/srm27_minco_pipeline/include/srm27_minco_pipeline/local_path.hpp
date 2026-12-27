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

#ifndef SRM27_MINCO_PIPELINE__LOCAL_PATH_HPP_
#define SRM27_MINCO_PIPELINE__LOCAL_PATH_HPP_

#include <Eigen/Core>
#include <cstdint>
#include <vector>

#include "srm27_map_core/esdf_2d.hpp"

namespace srm27_minco_pipeline
{

enum class LocalPathEnd { kInvalid, kGlobalGoal, kHorizon, kMapBoundary, kBlocked, kPathEnd };

const char * toString(LocalPathEnd _end);

/// Geometry identity excludes message timestamps and speed-limit versions.
std::uint64_t pathGeometryId(const std::vector<Eigen::Vector2d> & path);

/// Track arc-length progress in a local window, including on self-crossing routes.
/// New routes start near their first point. Existing routes advance only near
/// the previous progress, with a window based on measured robot displacement.
class PathProgressTracker
{
public:
  std::vector<Eigen::Vector2d> update(
    const std::vector<Eigen::Vector2d> & path, const Eigen::Vector2d & position,
    std::uint64_t path_id, std::uint64_t goal_id);
  void reset();
  double progress() const {return progress_;}

private:
  bool initialized_{false};
  std::uint64_t path_id_{0};
  std::uint64_t goal_id_{0};
  double progress_{0.0};
  Eigen::Vector2d previous_position_{Eigen::Vector2d::Zero()};
};

/// Crop to the upcoming route and a surrounding margin, retaining every cell
/// in the selected rectangle. The resulting map boundary remains unknown.
bool cropPlanningSnapshot(
  const srm27_map_core::GridSnapshot & map, const std::vector<Eigen::Vector2d> & path,
  const Eigen::Vector2d & position, double horizon, double margin,
  srm27_map_core::GridSnapshot & result);

/// Crop an already ordered suffix without projecting onto later route branches.
bool cropUpcomingPlanningSnapshot(
  const srm27_map_core::GridSnapshot & map, const std::vector<Eigen::Vector2d> & path,
  const Eigen::Vector2d & position, double horizon, double margin,
  srm27_map_core::GridSnapshot & result);

/// Move interior reference points toward greater local ESDF clearance within
/// a bounded distance. Stop at the target clearance or the ESDF ridge.
/// Endpoints
/// stay fixed; this is only an optimizer seed, and clipping plus independent
/// trajectory validation remain mandatory.
std::vector<Eigen::Vector2d> improvePathClearance(
  const std::vector<Eigen::Vector2d> & _path, const srm27_map_core::Esdf2D & _esdf,
  double _target_clearance, double _max_displacement);

/// Direction toward the forward endpoint of the nearest path segment; keeps
/// upcoming corners instead of steering directly toward a distant global goal.
Eigen::Vector2d forwardPathDirection(
  const std::vector<Eigen::Vector2d> & _path, const Eigen::Vector2d & _position);

/// Recovery direction from the head of a progress-tracked suffix.
Eigen::Vector2d upcomingPathDirection(
  const std::vector<Eigen::Vector2d> & path, const Eigen::Vector2d & position);

struct LocalPathConfig
{
  double horizon{3.0};
  double required_clearance{0.38};
  double terminal_speed{0.0};
  double max_speed{1.5};
  double braking_deceleration{3.0};
  double reaction_latency{0.1};
  bool path_starts_at_progress{false};
};

struct LocalPathResult
{
  std::vector<Eigen::Vector2d> points{};
  LocalPathEnd end{LocalPathEnd::kInvalid};
  // Only a length-limited horizon with a checked braking continuation may retain speed.
  double terminal_speed{0.0};
};

/// Project onto path segments, preserve upcoming corners and check every clipped segment.
/// This produces a planning reference, never an executable trajectory.
LocalPathResult extractLocalPath(
  const std::vector<Eigen::Vector2d> & _path, const Eigen::Vector2d & _position,
  const srm27_map_core::Esdf2D & _esdf, const LocalPathConfig & _config, bool _path_ends_at_goal);

}  // namespace srm27_minco_pipeline

#endif  // SRM27_MINCO_PIPELINE__LOCAL_PATH_HPP_
