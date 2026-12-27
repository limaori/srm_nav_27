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

#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "srm27_map_core/esdf_2d.hpp"
#include "srm27_map_core/grid_snapshot.hpp"
#include "srm27_minco_core/recovery_decider.hpp"

namespace minco = srm27_minco_core;

namespace
{
using srm27_map_core::CellState;
using srm27_map_core::Esdf2D;
using srm27_map_core::EsdfQueryResult;
using srm27_map_core::GridSnapshot;

/// \brief 测试地图：200x200，分辨率 0.05 m，左下角在原点，覆盖 [0,10]^2。
constexpr int kSizeX = 200;
constexpr int kSizeY = 200;
constexpr double kResolution = 0.05;

/// \brief 构造一张只有指定障碍块的地图。
/// \param _block 是否放置障碍，并给出矩形（格坐标，含端点）。
minco::Esdf2D MakeEsdf(bool _put_block, int _x0 = 0, int _y0 = 0, int _x1 = 0, int _y1 = 0)
{
  std::vector<minco::CellState> cells(
    static_cast<std::size_t>(kSizeX) * static_cast<std::size_t>(kSizeY), minco::CellState::kFree);
  if (_put_block) {
    for (int my = _y0; my <= _y1; ++my) {
      for (int mx = _x0; mx <= _x1; ++mx) {
        cells
          [static_cast<std::size_t>(my) * static_cast<std::size_t>(kSizeX) +
           static_cast<std::size_t>(mx)] = minco::CellState::kOccupied;
      }
    }
  }
  minco::GridSnapshot snapshot;
  EXPECT_TRUE(
    snapshot.reset(0.0, 0.0, kResolution, kSizeX, kSizeY, cells, /*map_version=*/3u, 10.0));
  minco::Esdf2D esdf;
  minco::Esdf2D::Config config;
  config.unknown_is_seed = false;
  EXPECT_TRUE(esdf.build(snapshot, config));
  return esdf;
}

/// \brief 默认参数下、门限为 3 的决策器。
minco::RecoveryDecider MakeDecider(int _fail_threshold = 3)
{
  minco::RecoveryDecider decider;
  minco::RecoveryConfig config;
  config.fail_threshold = _fail_threshold;
  decider.configure(config);
  return decider;
}

/// \brief 环形搜索用例里机器人的位置（开阔区正中心）。
const Eigen::Vector2d kOpenPosition(5.0, 5.0);

// -----------------------------------------------------------------------------
// 1) 脱困判定
// -----------------------------------------------------------------------------

TEST(RecoveryDecider, PrefersRouteWhenClearanceIncreasesAlongEntireCorridor)
{
  const auto esdf = MakeEsdf(true, 100, 106, 100, 106);
  minco::RecoveryConfig config;
  Eigen::Vector2d direction;
  double clearance = 0;
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(5.2, 5.0), config, &direction, &clearance, false, Eigen::Vector2d(1, 0)));
  EXPECT_NEAR(direction.x(), 1, 1e-9);
  EXPECT_NEAR(direction.y(), 0, 1e-9);
  EXPECT_GT(clearance, esdf.distanceAt(5.2, 5.0) + .01);
}

TEST(RecoveryDecider, RejectsPreferredRouteTowardObstacleEvenWhenEndpointBeyondWallIsFree)
{
  const auto esdf = MakeEsdf(true, 104, 90, 104, 110);
  minco::RecoveryConfig config;
  Eigen::Vector2d direction;
  double clearance = 0;
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(5.0, 5.0), config, &direction, &clearance, false, Eigen::Vector2d(1, 0)));
  EXPECT_LT(direction.x(), -.9);
}

TEST(RecoveryDecider, PreferredRouteCannotLeaveMap)
{
  const auto esdf = MakeEsdf(true, 180, 0, 183, kSizeY - 1);
  minco::RecoveryConfig config;
  Eigen::Vector2d direction;
  double clearance = 0;
  const Eigen::Vector2d preferred(1, .5);
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(9.4, 5), config, &direction, &clearance, false, preferred));
  EXPECT_LT(direction.dot(preferred.normalized()), .99);
}

TEST(RecoveryDecider, RejectsUnknownCellsInPreferredCorridor)
{
  std::vector<minco::CellState> cells(kSizeX * kSizeY, minco::CellState::kFree);
  for (int y = 90; y <= 110; ++y) {
    cells[y * kSizeX + 104] = minco::CellState::kUnknown;
  }
  minco::GridSnapshot snapshot;
  ASSERT_TRUE(snapshot.reset(0, 0, kResolution, kSizeX, kSizeY, cells, 1, 0));
  minco::Esdf2D esdf;
  ASSERT_TRUE(esdf.build(snapshot));
  Eigen::Vector2d direction;
  double clearance;
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(5.0, 5.0), minco::RecoveryConfig{}, &direction, &clearance, false,
    Eigen::Vector2d(1, 0)));
  EXPECT_LT(direction.x(), -.9);
}

TEST(RecoveryDecider, TestsIntermediateClearanceRatherThanOnlyEscapeEndpoint)
{
  std::vector<minco::CellState> cells(kSizeX * kSizeY, minco::CellState::kFree);
  for (int y = 0; y < kSizeY; ++y) {
    cells[y * kSizeX + 99] = minco::CellState::kOccupied;
  }
  for (int y = 90; y <= 110; ++y) {
    cells[y * kSizeX + 105] = minco::CellState::kOccupied;
  }
  minco::GridSnapshot snapshot;
  ASSERT_TRUE(snapshot.reset(0, 0, kResolution, kSizeX, kSizeY, cells, 1, 0));
  minco::Esdf2D esdf;
  ASSERT_TRUE(esdf.build(snapshot));
  const Eigen::Vector2d position(5.075, 5.0);
  ASSERT_GT(
    esdf.distanceAt(position.x() + .4, position.y()),
    esdf.distanceAt(position.x(), position.y()) + .01);
  Eigen::Vector2d direction;
  double clearance;
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, position, minco::RecoveryConfig{}, &direction, &clearance, false, Eigen::Vector2d(1, 0)));
  // The preferred corridor is rejected because its middle crosses the wall even
  // though the endpoint beyond the wall is free. After the merge, the gradient
  // direction is rejected as well (its segment crosses the same wall via
  // isEscapeSegmentSafe), so the ring search must return a wall-avoiding
  // direction whose reported clearance is the sampled one, not the endpoint.
  EXPECT_FALSE(direction.isApprox(Eigen::Vector2d::UnitX(), 1e-6));
  EXPECT_TRUE(
    minco::RecoveryDecider::isEscapeSegmentSafe(esdf, position, position + .4 * direction, 0.0));
  EXPECT_GT(clearance, esdf.distanceAt(position.x(), position.y()));
}

TEST(RecoveryDecider, PathPreferencePersistsDuringRecoveryAndResetsForNewGoal)
{
  const auto esdf = MakeEsdf(true, 0, 0, 3, kSizeY - 1);
  auto decider = MakeDecider(1);
  const Eigen::Vector2d preferred = Eigen::Vector2d(1, .5).normalized();
  decider.setPreferredDirection(preferred);
  decider.onPlanningFailure(1.0);
  Eigen::Vector2d velocity;
  ASSERT_EQ(
    decider.decide(1.0, Eigen::Vector2d(.4, 5), esdf, &velocity), minco::RecoveryDecision::kEscape);
  EXPECT_GT(velocity.normalized().dot(preferred), .999);
  EXPECT_EQ(decider.lastTrigger(), "path_aligned");
  EXPECT_EQ(
    decider.updateRecovery(1.1, Eigen::Vector2d(.45, 5.025), esdf, .2, &velocity, false),
    minco::RecoveryExit::kNone);
  EXPECT_GT(velocity.normalized().dot(preferred), .999);
  decider.reset();
  EXPECT_TRUE(decider.preferredDirection().isZero());
}

TEST(RecoveryDecider, ConfigureClampsIllegalValues)
{
  minco::RecoveryDecider decider;
  minco::RecoveryConfig config;
  config.fail_threshold = 0;
  config.cooldown_sec = -5.0;
  config.window_sec = 0.0;
  config.escape_speed = -1.0;
  config.search_samples = 0;
  config.search_radius = -1.0;
  decider.configure(config);

  EXPECT_EQ(decider.config().fail_threshold, 1);
  EXPECT_DOUBLE_EQ(decider.config().cooldown_sec, 0.0);
  EXPECT_GT(decider.config().window_sec, 0.0);
  EXPECT_GT(decider.config().escape_speed, 0.0);
  EXPECT_GT(decider.config().search_samples, 0);
  EXPECT_GT(decider.config().search_radius, 0.0);
}

TEST(RecoveryDecider, EscapedClearanceIsForcedAboveStuckClearance)
{
  // 若允许两者相等，脱困会一进一出高频振荡；configure 必须强行拉开间隔。
  minco::RecoveryDecider decider;
  minco::RecoveryConfig config;
  config.stuck_clearance = 0.5;
  config.escaped_clearance = 0.5;
  decider.configure(config);
  EXPECT_GT(decider.config().escaped_clearance, decider.config().stuck_clearance);
}

TEST(RecoveryDecider, FailureCountGatesRecovery)
{
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryDecider decider = MakeDecider(3);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();

  // 开阔地图里净空很大、梯度接近 0 -> 走环形搜索分支，方向一定可解。
  EXPECT_EQ(
    decider.decide(1.0, Eigen::Vector2d(5.0, 5.0), esdf, &escape), minco::RecoveryDecision::kNone);
  EXPECT_EQ(decider.consecutiveFailures(), 1);
  EXPECT_EQ(
    decider.decide(1.1, Eigen::Vector2d(5.0, 5.0), esdf, &escape), minco::RecoveryDecision::kNone);
  EXPECT_EQ(decider.consecutiveFailures(), 2);

  // 第 3 次跨过门限。
  EXPECT_EQ(
    decider.decide(1.2, Eigen::Vector2d(5.0, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);
  EXPECT_TRUE(decider.isRecovering());
  EXPECT_NEAR(escape.norm(), decider.config().escape_speed, 1e-9);
}

TEST(RecoveryDecider, InvalidTimeNeverTriggers)
{
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();

  EXPECT_EQ(
    decider.decide(
      std::numeric_limits<double>::quiet_NaN(), Eigen::Vector2d(5.0, 5.0), esdf, &escape),
    minco::RecoveryDecision::kNone);
  EXPECT_EQ(decider.consecutiveFailures(), 0);
  EXPECT_EQ(
    decider.decide(-1.0, Eigen::Vector2d(5.0, 5.0), esdf, &escape), minco::RecoveryDecision::kNone);
  EXPECT_EQ(decider.consecutiveFailures(), 0);
}

TEST(RecoveryDecider, PlanningSuccessClearsFailures)
{
  minco::RecoveryDecider decider = MakeDecider(3);
  EXPECT_FALSE(decider.onPlanningFailure(1.0));
  EXPECT_FALSE(decider.onPlanningFailure(1.1));
  EXPECT_EQ(decider.consecutiveFailures(), 2);
  decider.onPlanningSuccess();
  EXPECT_EQ(decider.consecutiveFailures(), 0);
  // 复位后需要重新累计到门限。
  EXPECT_FALSE(decider.onPlanningFailure(1.2));
  EXPECT_EQ(decider.consecutiveFailures(), 1);
}

TEST(RecoveryDecider, CooldownBlocksImmediateReentry)
{
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();

  EXPECT_EQ(
    decider.decide(10.0, Eigen::Vector2d(5.0, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);
  // 超时结束（净空仍远低于成功阈值），记录结束时刻。
  const double end_sec = 10.0 + decider.config().window_sec + 0.1;
  Eigen::Vector2d out = Eigen::Vector2d::Zero();
  EXPECT_EQ(
    decider.updateRecovery(end_sec, kOpenPosition, esdf, 0.30, &out),
    minco::RecoveryExit::kTimeout);
  EXPECT_FALSE(decider.isRecovering());

  // 冷却未到：即使计数立刻回来也不能再进。
  EXPECT_FALSE(decider.onPlanningFailure(end_sec + 0.01));
  EXPECT_FALSE(decider.shouldStartRecovery(end_sec + 0.01));
  // 冷却已过：允许再进。
  const double after_cooldown = end_sec + decider.config().cooldown_sec + 0.01;
  EXPECT_TRUE(decider.shouldStartRecovery(after_cooldown));
}

TEST(RecoveryDecider, NoEscapeDirectionDoesNotLockRecoveryActive)
{
  // 参考实现在"算不出方向"时会留下 recovery_active_ = true 且从不复位，
  // 导致之后 shouldTryRecovery 恒为 false（永久无法再脱困）。本实现必须自愈，
  // 并且失败计数要保持在门限之上，冷却一过就能立刻重试。
  minco::RecoveryDecider decider = MakeDecider(1);
  minco::Esdf2D empty;  // 未 build 的距离场
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();

  EXPECT_EQ(
    decider.decide(1.0, Eigen::Vector2d(5.0, 5.0), empty, &escape),
    minco::RecoveryDecision::kNoEscapeDirection);
  EXPECT_FALSE(decider.isRecovering());
  EXPECT_EQ(decider.consecutiveFailures(), 1);
  // 冷却过后必须还能再来一次（不需要重新累计 fail_threshold 次失败）。
  EXPECT_TRUE(decider.shouldStartRecovery(1.0 + decider.config().cooldown_sec + 0.01));
}

TEST(RecoveryDecider, EsdfWithoutSeedsStillReportsFiniteClearance)
{
  // no_obstacle_distance 兜底值必须被当作"实时净空"正常使用：
  // 它在阈值以上，于是脱困会在下一个周期立刻判成功退出，而不是空转到超时。
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  ASSERT_EQ(
    decider.decide(1.0, Eigen::Vector2d(5.0, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);
  Eigen::Vector2d out = Eigen::Vector2d::Zero();
  EXPECT_EQ(
    decider.updateRecovery(1.01, kOpenPosition, esdf, esdf.distanceAt(5.0, 5.0), &out),
    minco::RecoveryExit::kEscaped);
}

// -----------------------------------------------------------------------------
// 2) 脱困方向规划
// -----------------------------------------------------------------------------

TEST(RecoveryDecider, EscapeDirectionFollowsAnalyticGradient)
{
  // 一堵竖墙放在 x ∈ [0, 2.5) 格（世界 x ∈ [0, 0.125)）。机器人放在墙右侧，
  // 梯度应指向 +x（远离墙）。
  const minco::Esdf2D esdf = MakeEsdf(true, 0, 0, 49, kSizeY - 1);
  minco::RecoveryConfig config;
  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  double clearance = 0.0;
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(2.8, 5.0), config, &direction, &clearance));
  EXPECT_GT(direction.x(), 0.9);
  EXPECT_NEAR(direction.norm(), 1.0, 1e-9);
}

TEST(RecoveryDecider, EscapeDirectionFallsBackToCircularSearchOnFlatGradient)
{
  // 空旷地图（无任何障碍种子）：解析梯度恒为 0 -> 必须走环形搜索并给出一个单位向量，
  // 且选取依据是 `no_obstacle_distance` 兜底值（有限、很大），不能判失败。
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryConfig config;
  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  double clearance = 0.0;
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(5.0, 5.0), config, &direction, &clearance));
  EXPECT_NEAR(direction.norm(), 1.0, 1e-9);
  EXPECT_TRUE(std::isfinite(clearance));
  EXPECT_GT(clearance, config.escaped_clearance);
}

TEST(RecoveryDecider, CircularSearchPrefersTheOnlyOpenGap)
{
  // 机器人被三面墙围住，只在 +y 方向留一个缺口。环形搜索必须选到 +y。
  // 墙体构造成一个 U 形：左右两侧竖墙 + 下方横墙。
  std::vector<minco::CellState> cells(
    static_cast<std::size_t>(kSizeX) * static_cast<std::size_t>(kSizeY), minco::CellState::kFree);
  const auto set_block = [&cells](int _x0, int _y0, int _x1, int _y1) {
    for (int my = _y0; my <= _y1; ++my) {
      for (int mx = _x0; mx <= _x1; ++mx) {
        cells
          [static_cast<std::size_t>(my) * static_cast<std::size_t>(kSizeX) +
           static_cast<std::size_t>(mx)] = minco::CellState::kOccupied;
      }
    }
  };
  // 机器人位于格 (100,100) => 世界 (5.0, 5.0)。缺口留在 +y。
  set_block(70, 85, 70, 130);    // 左墙
  set_block(130, 85, 130, 130);  // 右墙
  set_block(70, 85, 130, 85);    // 下墙
  minco::GridSnapshot snapshot;
  ASSERT_TRUE(
    snapshot.reset(0.0, 0.0, kResolution, kSizeX, kSizeY, cells, /*map_version=*/5u, 20.0));
  minco::Esdf2D esdf;
  minco::Esdf2D::Config esdf_config;
  esdf_config.unknown_is_seed = false;
  ASSERT_TRUE(esdf.build(snapshot, esdf_config));

  minco::RecoveryConfig config;
  config.search_radius = 0.4;  // 8 格，仍落在口袋内部
  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  double clearance = 0.0;
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(5.0, 5.0), config, &direction, &clearance));
  EXPECT_GT(direction.y(), 0.9) << "环形搜索没有选到唯一的开口方向";
  EXPECT_NEAR(direction.norm(), 1.0, 1e-9);
}

TEST(RecoveryDecider, EscapeDirectionFailsOutsideMap)
{
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryConfig config;
  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  double clearance = 0.0;
  // 完全在地图之外 -> 查询无效 -> 不得给出方向（否则会朝未知方向盲冲）。
  EXPECT_FALSE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(-100.0, -100.0), config, &direction, &clearance));
}

TEST(RecoveryDecider, EscapeDirectionRejectsInvalidEsdf)
{
  minco::Esdf2D empty;
  minco::RecoveryConfig config;
  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  double clearance = 0.0;
  EXPECT_FALSE(minco::RecoveryDecider::planEscapeDirection(
    empty, Eigen::Vector2d(5.0, 5.0), config, &direction, &clearance));
}

TEST(RecoveryDecider, GradientBranchIgnoresSingleSampleOfZeroGradientAtWall)
{
  // 紧贴墙面（墙右侧一格）时仍需给出远离墙的方向，而不是退化到随机环形方向。
  const minco::Esdf2D esdf = MakeEsdf(true, 0, 0, 49, kSizeY - 1);
  minco::RecoveryConfig config;
  Eigen::Vector2d direction = Eigen::Vector2d::Zero();
  double clearance = 0.0;
  ASSERT_TRUE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(2.54, 5.0), config, &direction, &clearance));
  EXPECT_GT(direction.x(), 0.5);
}

// -----------------------------------------------------------------------------
// 3) 脱困成功判定
// -----------------------------------------------------------------------------

TEST(RecoveryDecider, UpdateRecoveryReportsEscapedWhenClearanceRecovers)
{
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  ASSERT_EQ(
    decider.decide(100.0, Eigen::Vector2d(5.0, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);

  Eigen::Vector2d out = Eigen::Vector2d::Zero();
  // 净空仍在阈值以下：继续脱困，速度被回填。
  EXPECT_EQ(
    decider.updateRecovery(100.01, kOpenPosition, esdf, 0.30, &out), minco::RecoveryExit::kNone);
  EXPECT_NEAR(out.norm(), decider.config().escape_speed, 1e-9);

  // 净空恢复：判成功，速度清零。
  out = Eigen::Vector2d(1.0, 1.0);
  EXPECT_EQ(
    decider.updateRecovery(100.02, kOpenPosition, esdf, 0.45, &out), minco::RecoveryExit::kEscaped);
  EXPECT_FALSE(decider.isRecovering());
  EXPECT_NEAR(out.norm(), 0.0, 1e-12);
  EXPECT_EQ(decider.consecutiveFailures(), 0);
}

TEST(RecoveryDecider, UpdateRecoveryTimesOutInsideWindowBoundary)
{
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  ASSERT_EQ(
    decider.decide(200.0, Eigen::Vector2d(5.0, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);
  const double window = decider.config().window_sec;

  Eigen::Vector2d out = Eigen::Vector2d::Zero();
  // 恰好在窗口边界上仍算在窗口内。
  EXPECT_EQ(
    decider.updateRecovery(200.0 + window, kOpenPosition, esdf, 0.30, &out),
    minco::RecoveryExit::kNone);
  // 超出窗口 -> 超时。
  EXPECT_EQ(
    decider.updateRecovery(200.0 + window + 1e-6, kOpenPosition, esdf, 0.30, &out),
    minco::RecoveryExit::kTimeout);
  EXPECT_FALSE(decider.isRecovering());
}

TEST(RecoveryDecider, NonFiniteClearanceNeverCountsAsSuccess)
{
  // NaN（TF 失败 / 查询失败）不得判成功；只按时间推进。
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  ASSERT_EQ(
    decider.decide(300.0, Eigen::Vector2d(5.0, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);
  Eigen::Vector2d out = Eigen::Vector2d::Zero();
  EXPECT_EQ(
    decider.updateRecovery(
      300.01, kOpenPosition, esdf, std::numeric_limits<double>::quiet_NaN(), &out),
    minco::RecoveryExit::kNone);
  EXPECT_TRUE(decider.isRecovering());
}

TEST(RecoveryDecider, UpdateRecoveryRecomputesDirectionFromCurrentPosition)
{
  // 回归测试：方向必须随车移动而更新，不能沿用进入脱困时的那一个。
  //
  // 场景：一堵竖墙在世界 x ∈ [4.75, 5.25)（格 95..104）。机器人先在墙右侧，
  // 脱困方向应为 +x（远离墙）；同一个脱困会话中把它移到墙左侧，方向必须翻成 -x。
  // 若实现把方向冻结在进入时刻，本用例会失败 —— 现场表现就是"车被推着贴死墙面"。
  const minco::Esdf2D esdf = MakeEsdf(true, 95, 0, 104, kSizeY - 1);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();

  ASSERT_EQ(
    decider.decide(10.0, Eigen::Vector2d(5.6, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);
  ASSERT_GT(escape.x(), 0.0);

  // 车被推到墙左侧：下一个周期方向必须翻成 -x。
  Eigen::Vector2d out = Eigen::Vector2d::Zero();
  ASSERT_EQ(
    decider.updateRecovery(10.01, Eigen::Vector2d(4.4, 5.0), esdf, 0.30, &out),
    minco::RecoveryExit::kNone);
  EXPECT_LT(out.x(), 0.0) << "脱困方向被冻结在进入时刻，没有按当前位置重算";
  EXPECT_NEAR(out.norm(), decider.config().escape_speed, 1e-9);
}

TEST(RecoveryDecider, UpdateRecoveryWithoutEsdfStopsAndEndsSession)
{
  // 失去可信地图后不能继续执行上一周期速度。
  const minco::Esdf2D esdf = MakeEsdf(true, 95, 0, 104, kSizeY - 1);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  ASSERT_EQ(
    decider.decide(10.0, Eigen::Vector2d(5.6, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);
  ASSERT_GT(escape.norm(), 0.0);

  minco::Esdf2D empty;
  Eigen::Vector2d out = Eigen::Vector2d::Zero();
  EXPECT_EQ(
    decider.updateRecovery(10.01, Eigen::Vector2d(5.6, 5.0), empty, 0.30, &out),
    minco::RecoveryExit::kNoDirection);
  EXPECT_DOUBLE_EQ(out.norm(), 0.0);
  EXPECT_FALSE(decider.isRecovering());
}

// -----------------------------------------------------------------------------
// 2b) 脱困路径（可视化用的绿线）
// -----------------------------------------------------------------------------

TEST(RecoveryDecider, TraceEscapePathMovesAwayFromWall)
{
  // 竖墙在世界 x ∈ [4.75, 5.25)。起点在墙右侧：整条路径的 x 必须单调不减、
  // 且总体朝 +x 走。
  const minco::Esdf2D esdf = MakeEsdf(true, 95, 0, 104, kSizeY - 1);
  minco::RecoveryConfig config;
  std::vector<Eigen::Vector2d> path;
  const Eigen::Vector2d start(5.5, 5.0);
  ASSERT_TRUE(minco::RecoveryDecider::traceEscapePath(esdf, start, config, 0.1, 64, &path));
  ASSERT_GE(path.size(), 2u);
  EXPECT_NEAR(path.front().x(), start.x(), 1e-12);
  EXPECT_NEAR(path.front().y(), start.y(), 1e-12);
  EXPECT_GT(path.back().x(), start.x()) << "路径没有远离墙";

  double previous_x = path.front().x();
  for (const Eigen::Vector2d & point : path) {
    EXPECT_GE(point.x(), previous_x - 1e-9) << "路径出现回退";
    previous_x = point.x();
  }
}

TEST(RecoveryDecider, TraceEscapePathStopsOnceOutOfTheStuckZone)
{
  const minco::Esdf2D esdf = MakeEsdf(true, 95, 0, 104, kSizeY - 1);
  minco::RecoveryConfig config;
  std::vector<Eigen::Vector2d> path;
  ASSERT_TRUE(minco::RecoveryDecider::traceEscapePath(
    esdf, Eigen::Vector2d(5.5, 5.0), config, 0.1, 64, &path));
  // 末点净空必须已经超过成功阈值：否则可视化会在卡死区里画出一条悬空的线，
  // 现场会误读成"脱困路径无效"。
  EXPECT_GT(esdf.distanceAt(path.back().x(), path.back().y()), config.escaped_clearance);
}

TEST(RecoveryDecider, TraceEscapePathRespectsStepBudget)
{
  // 步数上限必须被严格遵守，否则可视化会在每个控制周期画出任意长的线。
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryConfig config;
  std::vector<Eigen::Vector2d> path;
  minco::RecoveryDecider::traceEscapePath(esdf, kOpenPosition, config, 0.1, 5, &path);
  EXPECT_LE(path.size(), 6u);  // 起点 + 最多 5 步
}

TEST(RecoveryDecider, TraceEscapePathWithInvalidEsdfYieldsNoPath)
{
  minco::Esdf2D empty;
  minco::RecoveryConfig config;
  std::vector<Eigen::Vector2d> path;
  EXPECT_FALSE(
    minco::RecoveryDecider::traceEscapePath(empty, kOpenPosition, config, 0.1, 10, &path));
  EXPECT_TRUE(path.empty());
}

TEST(RecoveryDecider, TraceEscapePathRejectsNullOutput)
{
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryConfig config;
  EXPECT_FALSE(
    minco::RecoveryDecider::traceEscapePath(esdf, kOpenPosition, config, 0.1, 10, nullptr));
}

TEST(RecoveryDecider, ResetClearsEverything)
{
  const minco::Esdf2D esdf = MakeEsdf(false);
  minco::RecoveryDecider decider = MakeDecider(1);
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  ASSERT_EQ(
    decider.decide(1.0, Eigen::Vector2d(5.0, 5.0), esdf, &escape),
    minco::RecoveryDecision::kEscape);
  decider.reset();
  EXPECT_FALSE(decider.isRecovering());
  EXPECT_EQ(decider.consecutiveFailures(), 0);
  EXPECT_LT(decider.lastRecoveryStartSec(), 0.0);
  EXPECT_LT(decider.lastRecoveryEndSec(), 0.0);
  EXPECT_FALSE(decider.hasLastSessionAnchor());
}

// -----------------------------------------------------------------------------
// 5) 重复进入抑制（2026-11-03 窄带振荡的回归）
//
// 现场形态：车夹在净空 0.4~0.5 m 的窄带里，26 s 内进 4 次脱困，方向成对相反
// （-51.9° ↔ 168.8°、-35.7° ↔ 161.2°），每次"成功"都停在几乎同一位置，净位移≈0。
// 判据：**距上次会话结束点 < repeat_guard_radius** 且 **新方向与上次方向夹角
// >= repeat_guard_angle_deg** -> 不开会话（判为原地来回荡，交回重规划）。
// -----------------------------------------------------------------------------

namespace
{

/// \brief 让决策器跑完一次完整会话（进入 + 窗口超时退出），留下抑制基准。
/// \return 进入时的逃逸方向（单位向量）。
Eigen::Vector2d RunOneSession(
  minco::RecoveryDecider & _decider, const minco::Esdf2D & _esdf, const Eigen::Vector2d & _position,
  double _start_sec)
{
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  EXPECT_EQ(
    _decider.decide(_start_sec, _position, _esdf, &escape), minco::RecoveryDecision::kEscape);
  // 净空始终低于成功阈值 -> 走窗口超时分支，会话在 _start_sec + window 之后结束。
  Eigen::Vector2d out = Eigen::Vector2d::Zero();
  const double end_sec = _start_sec + _decider.config().window_sec + 0.05;
  for (double t = _start_sec; t <= end_sec; t += 0.1) {
    _decider.updateRecovery(t, _position, _esdf, 0.30, &out);
  }
  EXPECT_FALSE(_decider.isRecovering());
  return escape;
}

/// \brief 把窗口/冷却压短的决策器，避免测试里推进太久。
minco::RecoveryDecider MakeShortWindowDecider(double _guard_radius = 0.35)
{
  minco::RecoveryDecider decider = MakeDecider(1);
  minco::RecoveryConfig config = decider.config();
  config.window_sec = 0.5;
  config.cooldown_sec = 0.1;
  config.repeat_guard_radius = _guard_radius;
  decider.configure(config);
  return decider;
}

/// \brief 墙在 -x 侧（0~0.15 m）：车在其右侧时梯度指向 +x。
const Eigen::Vector2d kWallSpot(0.6, 5.0);
/// \brief 同一位置但距离场换成"墙在 +x 侧"：梯度翻向 -x，模拟现场的方向反转。
minco::Esdf2D MakeWallOnPositiveX() { return MakeEsdf(true, 196, 0, kSizeX - 1, kSizeY - 1); }

}  // namespace

TEST(RecoveryDecider, RepeatSuppressedWhenSameSpotAndOppositeDirection)
{
  const minco::Esdf2D wall_negative_x = MakeEsdf(true, 0, 0, 3, kSizeY - 1);
  minco::RecoveryDecider decider = MakeShortWindowDecider();

  const Eigen::Vector2d first_direction = RunOneSession(decider, wall_negative_x, kWallSpot, 1.0);
  ASSERT_GT(first_direction.x(), 0.0) << "第一次应当朝 +x 逃离墙";
  ASSERT_TRUE(decider.hasLastSessionAnchor());
  ASSERT_EQ(decider.repeatSuppressedCount(), 0u);

  // 同一处（偏移 5 cm < 0.35 m）、方向相反 -> 抑制。
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  const double after_cooldown =
    1.0 + decider.config().window_sec + decider.config().cooldown_sec + 0.05;
  EXPECT_EQ(
    decider.decide(
      after_cooldown, kWallSpot + Eigen::Vector2d(0.05, 0.0), MakeWallOnPositiveX(), &escape),
    minco::RecoveryDecision::kRepeatSuppressed);
  EXPECT_FALSE(decider.isRecovering()) << "抑制不得开启会话";
  EXPECT_EQ(decider.repeatSuppressedCount(), 1u);
  EXPECT_EQ(decider.lastTrigger(), std::string("repeat_suppressed"));
  EXPECT_TRUE(escape.isZero()) << "抑制时不得输出逃逸速度";
  EXPECT_EQ(
    minco::toString(minco::RecoveryDecision::kRepeatSuppressed), std::string("repeat_suppressed"));
}

TEST(RecoveryDecider, RepeatAllowedWhenRobotMovedAway)
{
  const minco::Esdf2D wall_negative_x = MakeEsdf(true, 0, 0, 3, kSizeY - 1);
  minco::RecoveryDecider decider = MakeShortWindowDecider();
  RunOneSession(decider, wall_negative_x, kWallSpot, 1.0);

  // 行为树的 backup 把车推走了 1 m（> repeat_guard_radius）：属于新处境，允许脱困。
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  const double after_cooldown =
    1.0 + decider.config().window_sec + decider.config().cooldown_sec + 0.05;
  ASSERT_EQ(
    decider.decide(
      after_cooldown, kWallSpot + Eigen::Vector2d(1.0, 0.0), MakeWallOnPositiveX(), &escape),
    minco::RecoveryDecision::kEscape);
  EXPECT_TRUE(decider.isRecovering());
  EXPECT_EQ(decider.repeatSuppressedCount(), 0u);
}

TEST(RecoveryDecider, RepeatAllowedWhenDirectionAgrees)
{
  // 方向一致（继续沿梯度的弧线收敛）不是"来回荡"，不能拦。
  const minco::Esdf2D wall_negative_x = MakeEsdf(true, 0, 0, 3, kSizeY - 1);
  minco::RecoveryDecider decider = MakeShortWindowDecider();
  RunOneSession(decider, wall_negative_x, kWallSpot, 1.0);

  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  const double after_cooldown =
    1.0 + decider.config().window_sec + decider.config().cooldown_sec + 0.05;
  ASSERT_EQ(
    decider.decide(after_cooldown, kWallSpot, wall_negative_x, &escape),
    minco::RecoveryDecision::kEscape);
  EXPECT_EQ(decider.repeatSuppressedCount(), 0u);
}

TEST(RecoveryDecider, RepeatGuardDisabledByZeroRadius)
{
  const minco::Esdf2D wall_negative_x = MakeEsdf(true, 0, 0, 3, kSizeY - 1);
  minco::RecoveryDecider decider = MakeShortWindowDecider(/*_guard_radius=*/0.0);
  RunOneSession(decider, wall_negative_x, kWallSpot, 1.0);

  // 判据被关掉：同一处 + 相反方向也照样脱困。
  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  const double after_cooldown =
    1.0 + decider.config().window_sec + decider.config().cooldown_sec + 0.05;
  EXPECT_EQ(
    decider.decide(after_cooldown, kWallSpot, MakeWallOnPositiveX(), &escape),
    minco::RecoveryDecision::kEscape);
  EXPECT_EQ(decider.repeatSuppressedCount(), 0u);
}

TEST(RecoveryDecider, SuppressionKeepsFailureCountAndCooldownBehaviour)
{
  // 抑制之后失败计数不能被清零，也不能把会话留在"进行中"——否则冷却一过就再也进不来。
  const minco::Esdf2D wall_negative_x = MakeEsdf(true, 0, 0, 3, kSizeY - 1);
  minco::RecoveryDecider decider = MakeShortWindowDecider();
  RunOneSession(decider, wall_negative_x, kWallSpot, 1.0);

  Eigen::Vector2d escape = Eigen::Vector2d::Zero();
  const double suppressed_at =
    1.0 + decider.config().window_sec + decider.config().cooldown_sec + 0.05;
  ASSERT_EQ(
    decider.decide(suppressed_at, kWallSpot, MakeWallOnPositiveX(), &escape),
    minco::RecoveryDecision::kRepeatSuppressed);
  EXPECT_FALSE(decider.isRecovering());
  EXPECT_GE(decider.consecutiveFailures(), 1) << "抑制不得清掉失败计数";
  // 冷却以"抑制时刻"为基准继续生效。
  EXPECT_FALSE(decider.shouldStartRecovery(suppressed_at + 0.01));
  EXPECT_TRUE(decider.shouldStartRecovery(suppressed_at + decider.config().cooldown_sec + 0.01));
}

}  // namespace

TEST(RecoveryDecider, EnclosingWallCannotBeCrossedForAnOpenEndpoint)
{
  std::vector<minco::CellState> cells(kSizeX * kSizeY, minco::CellState::kFree);
  for (int y = 94; y <= 105; ++y) {
    for (int x = 94; x <= 105; ++x) {
      if (x == 94 || x == 105 || y == 94 || y == 105) {
        cells[y * kSizeX + x] = minco::CellState::kOccupied;
      }
    }
  }
  minco::GridSnapshot grid;
  ASSERT_TRUE(grid.reset(0, 0, kResolution, kSizeX, kSizeY, cells, 1, 10));
  minco::Esdf2D esdf;
  ASSERT_TRUE(esdf.build(grid));
  Eigen::Vector2d direction;
  double clearance;
  EXPECT_FALSE(minco::RecoveryDecider::planEscapeDirection(
    esdf, Eigen::Vector2d(5, 5), minco::RecoveryConfig{}, &direction, &clearance, false));
  EXPECT_DOUBLE_EQ(direction.norm(), 0.0);
}

TEST(RecoveryDecider, EscapeMayLeaveAnInsufficientClearanceButCannotApproachAnotherWall)
{
  const auto esdf = MakeEsdf(true, 95, 0, 104, kSizeY - 1);
  EXPECT_TRUE(minco::RecoveryDecider::isEscapeSegmentSafe(esdf, {5.35, 5}, {5.75, 5}, 0.4));
  EXPECT_FALSE(minco::RecoveryDecider::isEscapeSegmentSafe(esdf, {5.75, 5}, {5.35, 5}, 0.4));
  EXPECT_FALSE(minco::RecoveryDecider::isEscapeSegmentSafe(esdf, {5.75, 5}, {4.25, 5}, 0.4));
  EXPECT_FALSE(minco::RecoveryDecider::isEscapeSegmentSafe(esdf, {5.75, 5}, {11, 5}, 0.4));
}

TEST(RecoveryDecider, ExpiredSessionCannotBecomeSuccessfulFromALateClearanceSample)
{
  const auto esdf = MakeEsdf(true, 95, 0, 104, kSizeY - 1);
  auto decider = MakeDecider(1);
  Eigen::Vector2d velocity;
  ASSERT_EQ(decider.decide(10, {5.35, 5}, esdf, &velocity), minco::RecoveryDecision::kEscape);
  EXPECT_EQ(
    decider.updateRecovery(20, {5.75, 5}, esdf, 1.0, &velocity), minco::RecoveryExit::kTimeout);
  EXPECT_DOUBLE_EQ(velocity.norm(), 0.0);
}
