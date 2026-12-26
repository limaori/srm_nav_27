// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <string>

#include "srm27_minco_pipeline/localization_gate.hpp"

namespace
{
using Gate = srm27_minco_pipeline::LocalizationGate;
using Phase = Gate::Phase;

std::string state(int ms, std::string status = "NORMAL", int epoch = 1, int revision = 1)
{
  return "status=" + status + ";pose_trusted=true;tf_frozen=false;tf_published=" +
         (ms ? "true" : "false") + ";epoch=" + std::to_string(epoch) +
         ";generation=4;pose_revision=" + std::to_string(revision) +
         ";stamp_ns=" + std::to_string(ms * 1000000LL) + ";reason=ok";
}

Gate::Decision ready(Gate & gate, int start = 1000, int epoch = 1)
{
  for (int i = 0; i <= 4; ++i) {
    const int ms = start + i * 100;
    const double t = ms / 1000.;
    gate.observe(state(ms, "NORMAL", epoch), t, t, "a");
    EXPECT_FALSE(gate.tick(t, t, t, 0, 1).canPlan());
  }
  const double t = (start + 450) / 1000.;
  return gate.tick(t, t, t, 0, t);
}

TEST(LocalizationGate, SlowSimulationPreservesFreshProjectionsAndDetectsClockStalls)
{
  Gate gate(Gate::ClockPolicy::Simulated);
  gate.observe(state(1000), 1., 1., "a");
  gate.observe(state(1050), 1.05, 1.34, "a");
  const auto current = gate.tickForReplan(1.05, 1.35, false);
  ASSERT_EQ(current.phase, Phase::Running);
  EXPECT_TRUE(gate.permit(current.execution_epoch, 1.09, 1.67, false));
  EXPECT_FALSE(gate.permit(current.execution_epoch, 1.09, 1.85, false));
  gate.observe(state(1100), 1.1, 1.9, "a");
  gate.observe(state(1150), 1.15, 2.2, "a");
  ASSERT_TRUE(gate.tickForReplan(1.15, 2.21, false).canPlan());
  EXPECT_FALSE(gate.current(1.41, 2.48).canPlan());

  Gate realtime;
  realtime.observe(state(1000), 1., 1., "a");
  realtime.observe(state(1050), 1.05, 1.34, "a");
  EXPECT_FALSE(realtime.tickForReplan(1.05, 1.35, false).canPlan());
}

TEST(LocalizationGate, WaypointGapsWithFreshProjectionsDoNotBlockEscape)
{
  Gate gate;
  gate.observe(state(1000), 1., 1., "a");
  gate.observe(state(1050), 1.05, 1.05, "a");
  const auto initial = gate.tickForReplan(1.05, 1.05, false);
  ASSERT_EQ(initial.phase, Gate::Phase::Running);
  for (int ms = 1100; ms <= 2100; ms += 100) {
    gate.observe(state(ms), ms * .001, ms * .001, "a");
  }
  const auto next = gate.tickForReplan(2.1, 2.1, false);
  EXPECT_EQ(next.phase, Gate::Phase::Running);
  EXPECT_EQ(next.execution_epoch, initial.execution_epoch);
  EXPECT_FALSE(gate.tickForReplan(2.11, 2.11, true).canPlan());
  EXPECT_NE(gate.current(2.11, 2.11).execution_epoch, next.execution_epoch);
}

TEST(LocalizationGate, PassageReplanRejectsStaleSolverEvenIfLossFitsBetweenTicks)
{
  Gate gate;
  gate.observe(state(1000), 1., 1., "a");
  EXPECT_FALSE(gate.tickForReplan(1., 1., false).canPlan());
  gate.observe(state(1050), 1.05, 1.05, "a");
  const auto first = gate.tickForReplan(1.05, 1.05, false);
  ASSERT_TRUE(first.canPlan());
  ASSERT_TRUE(gate.permit(first.execution_epoch, 1.05, 1.05, true));
  gate.observe(state(1100, "LOST"), 1.10, 1.10, "a");
  gate.observe(state(1150, "NORMAL", 2), 1.15, 1.15, "a");
  EXPECT_FALSE(gate.tickForReplan(1.15, 1.15, false).canPlan());
  gate.observe(state(1200, "NORMAL", 2), 1.20, 1.20, "a");
  const auto fresh = gate.tickForReplan(1.20, 1.20, false);
  EXPECT_NE(first.execution_epoch, fresh.execution_epoch);
  EXPECT_FALSE(gate.permit(first.execution_epoch, 1.20, 1.20, true));
  EXPECT_FALSE(gate.permit(fresh.execution_epoch, 1.20, 1.20, false));
  EXPECT_TRUE(gate.permit(fresh.execution_epoch, 1.20, 1.20, true));
  EXPECT_FALSE(gate.tickForReplan(1.51, 1.51, false).canPlan());
}

TEST(LocalizationGate, RequiresStopFreshRouteAndValidatedResult)
{
  Gate gate;
  EXPECT_FALSE(gate.tick(0.9, 0.9, 0.9, 0, 0.9).canPlan());
  auto d = ready(gate);
  ASSERT_EQ(d.phase, Phase::Planning);
  EXPECT_FALSE(gate.permit(d.execution_epoch, 1.45, 1.45, false));
  EXPECT_TRUE(gate.permit(d.execution_epoch, 1.45, 1.45, true));
  gate.observe(state(1500, "OBS_DEGRADED", 1, 2), 1.5, 1.5, "a");
  EXPECT_TRUE(gate.permit(d.execution_epoch, 1.5, 1.5, false));
  gate.observe(state(0, "LOST", 1, 3), 1.51, 1.51, "a");
  EXPECT_FALSE(gate.permit(d.execution_epoch, 1.51, 1.51, true));
}

TEST(LocalizationGate, SameGoalOldResultsAndRepeatedLoss)
{
  for (const auto & status : {"SUSPECT", "LOST", "INITIALIZING", "bad"}) {
    Gate gate;
    auto old = ready(gate);
    for (int k = 0; k < 3; ++k) {gate.observe(state(0, status), 1.5, 1.5, "a");}
    gate.observe(state(1550, "OBS_DEGRADED"), 1.55, 1.55, "a");
    EXPECT_FALSE(gate.tick(1.55, 1.55, 1.55, 0, 1.55).canPlan());
    const auto current = ready(gate, 1600);
    ASSERT_EQ(current.execution_epoch, old.execution_epoch + 1);
    EXPECT_FALSE(gate.permit(old.execution_epoch, 2.05, 2.05, true));
    EXPECT_TRUE(gate.permit(current.execution_epoch, 2.05, 2.05, true));
    gate.cancel();
    EXPECT_FALSE(gate.permit(current.execution_epoch, 2.05, 2.05, true));
  }
}

TEST(LocalizationGate, ZeroStampDuplicateAndSilentStreamCannotRenew)
{
  for (const bool paused : {true, false}) {
    Gate gate;
    auto d = ready(gate);
    gate.observe(state(0), 1.5, 1.5, "a");
    gate.observe(state(1400), 1.5, 1.5, "a");
    EXPECT_FALSE(gate.permit(d.execution_epoch, paused ? 1.5 : 1.8, paused ? 1.8 : 1.5, true));
  }
}

TEST(LocalizationGate, BadMessagesAndSessionBreaksRevoke)
{
  for (const auto & msg : {state(1500) + ";epoch=3", state(1500) + ";bad", state(900),
      state(1500, "NORMAL", 2), state(1800), state(1500, "NORMAL", 1, 0), std::string()})
  {
    Gate gate;
    auto d = ready(gate);
    gate.observe(msg, 1.5, 1.5, "a");
    EXPECT_FALSE(gate.permit(d.execution_epoch, 1.5, 1.5, true));
  }
  Gate gate;
  const auto d = ready(gate);
  gate.observe(state(1500), 1.5, 1.5, "b");
  EXPECT_FALSE(gate.permit(d.execution_epoch, 1.5, 1.5, true));
  EXPECT_FALSE(ready(gate, 1600).canPlan());
}

TEST(LocalizationGate, OdomResetOrClockRewindRequiresNewPermission)
{
  Gate gate;
  const auto old = ready(gate);
  EXPECT_FALSE(gate.tick(1.5, 1.5, 1.5, 0, 1.5, true).canPlan());
  EXPECT_FALSE(gate.permit(old.execution_epoch, 1.5, 1.5, true));
  const auto d = ready(gate, 1600);
  ASSERT_TRUE(d.canPlan());
  EXPECT_FALSE(gate.permit(d.execution_epoch, 1, 2.1, true));
}

TEST(LocalizationGate, CancelAndTimeoutCannotSelfResume)
{
  Gate gate;
  auto d = ready(gate);
  ASSERT_TRUE(gate.permit(d.execution_epoch, 1.5, 1.5, true));
  gate.cancel();
  EXPECT_FALSE(ready(gate, 1600).canPlan());
  gate.beginGoal();
  ASSERT_TRUE(ready(gate, 2200).canPlan());
  gate.observe(state(0, "LOST"), 2.7, 2.7, "a");
  auto failed = gate.tick(35., 35., 35., 0., 35.);
  EXPECT_STREQ(failed.reason, "recovery_timeout");
  EXPECT_FALSE(ready(gate, 35100).canPlan());
}

TEST(LocalizationGate, StaleGlobalPathRevokesEvenIfGeometryIsUnchanged)
{
  Gate gate;
  const auto d = ready(gate);
  ASSERT_TRUE(gate.permit(d.execution_epoch, 1.5, 1.5, true));
  EXPECT_FALSE(gate.tick(1.51, 1.51, 1.51, .1, 1.).canPlan());
  EXPECT_FALSE(gate.permit(d.execution_epoch, 1.52, 1.52, true));
}

TEST(LocalizationGate, NoStabilityFromReusedOdomOrMotion)
{
  Gate gate;
  for (int i = 0; i < 12; ++i) {
    double t = 1.0 + i * 0.1;
    gate.observe(state(1000 + i * 100), t, t, "a");
    const auto d = gate.tick(t, t, i < 8 ? t : 1.8, i < 8 ? 0.2 : 0, t);
    EXPECT_EQ(d.phase, Phase::Hold);
  }
}
}  // namespace
