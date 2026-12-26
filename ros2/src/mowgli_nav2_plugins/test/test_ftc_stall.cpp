// Copyright 2026 Mowgli Project
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Unit tests for FTC's anti-wheelspin stall decision. Pure logic, no ROS.

#include <algorithm>

#include "mowgli_nav2_plugins/ftc_stall.hpp"
#include <gtest/gtest.h>

namespace mnp = mowgli_nav2_plugins;

TEST(StallDecision, DisabledWhenRatioIsZero)
{
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;
  cfg.stall_speed_ratio = 0.0;  // disabled

  // Even a total stall (measured=0 while commanding 0.5) must pass through
  // unmodified when the feature is off.
  const auto out = mnp::StallDecision(
      /*target_speed=*/0.5, /*cmd_speed=*/0.5, /*measured_fwd=*/0.0, /*dt=*/1.0, cfg, stall_time);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.5);
  EXPECT_FALSE(out.in_stall);
  EXPECT_DOUBLE_EQ(stall_time, 0.0);
}

TEST(StallDecision, GoodTractionNeverAccumulatesStallTime)
{
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;  // defaults: ratio 0.35, grace 0.6 s, crawl 0.08.

  // Measured forward speed tracks the commanded speed closely — no slip.
  const auto out = mnp::StallDecision(0.5, 0.5, 0.48, 0.1, cfg, stall_time);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.5);
  EXPECT_FALSE(out.in_stall);
  EXPECT_DOUBLE_EQ(stall_time, 0.0);
}

TEST(StallDecision, BriefStallUnderGraceDoesNotEaseSpeed)
{
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;

  // Wheels slipping (measured << commanded), but only 0.3 s so far — below
  // the 0.6 s grace period.
  const auto out = mnp::StallDecision(0.5, 0.5, 0.05, 0.3, cfg, stall_time);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.5);
  EXPECT_FALSE(out.in_stall);
  EXPECT_DOUBLE_EQ(stall_time, 0.3);
}

TEST(StallDecision, SustainedStallPastGraceEasesToCrawlSpeed)
{
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;

  // Two ticks accumulate 0.35 + 0.35 = 0.7 s > 0.6 s grace — the second
  // call must clamp target_speed down to stall_crawl_speed.
  mnp::StallDecision(0.5, 0.5, 0.05, 0.35, cfg, stall_time);
  EXPECT_DOUBLE_EQ(stall_time, 0.35);
  const auto out = mnp::StallDecision(0.5, 0.5, 0.05, 0.35, cfg, stall_time);
  EXPECT_DOUBLE_EQ(out.target_speed, cfg.stall_crawl_speed);
  EXPECT_TRUE(out.in_stall);
  EXPECT_NEAR(stall_time, 0.7, 1e-9);
}

TEST(StallDecision, TractionRecoveryResetsStallTimeImmediately)
{
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;

  // Build up past the grace period...
  mnp::StallDecision(0.5, 0.5, 0.05, 0.7, cfg, stall_time);
  ASSERT_GT(stall_time, cfg.stall_grace_s);

  // ...then traction returns for one tick: stall_time must reset to 0, not
  // decay gradually, so the crawl clamp lifts as soon as the wheels grip
  // again.
  const auto out = mnp::StallDecision(0.5, 0.5, 0.48, 0.1, cfg, stall_time);
  EXPECT_DOUBLE_EQ(stall_time, 0.0);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.5);
  EXPECT_FALSE(out.in_stall);
}

TEST(StallDecision, EasedSpeedNeverExceedsRequestedTarget)
{
  // If the path-derived target_speed is already below stall_crawl_speed
  // (e.g. speed_slow < crawl), easing must not RAISE it — min(), not
  // assign.
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;
  cfg.stall_crawl_speed = 0.08;

  mnp::StallDecision(0.05, 0.5, 0.05, 0.7, cfg, stall_time);
  const auto out = mnp::StallDecision(0.05, 0.5, 0.05, 0.1, cfg, stall_time);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.05);  // min(0.05, 0.08) == 0.05, not clamped up.
  EXPECT_TRUE(out.in_stall);  // still blocked — caller must still cap the output.
}

TEST(StallDecision, LowCommandedSpeedNeverCountsAsStall)
{
  // cmd_speed <= stall_crawl_speed: the robot is already crawling on
  // purpose (e.g. final approach), so a low measured speed is expected,
  // not a stall. Must never accumulate stall_time.
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;

  const auto out = mnp::StallDecision(0.08, 0.08, 0.0, 1.0, cfg, stall_time);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.08);
  EXPECT_FALSE(out.in_stall);
  EXPECT_DOUBLE_EQ(stall_time, 0.0);
}

TEST(StallDecision, ExactlyAtGraceBoundaryDoesNotEaseYet)
{
  // stall_time == stall_grace_s exactly must NOT ease (strict > only,
  // mirrors GpsJumpImplausible's strict boundary convention).
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;

  const auto out = mnp::StallDecision(0.5, 0.5, 0.05, cfg.stall_grace_s, cfg, stall_time);
  EXPECT_DOUBLE_EQ(stall_time, cfg.stall_grace_s);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.5);
  EXPECT_FALSE(out.in_stall);
}

// The in_stall flag is what the controller uses to (a) cap the commanded
// velocity at stall_crawl_speed instead of flooring it up to min_speed_mps,
// and (b) freeze the carrot so lon_error can't run away ahead of a blocked
// robot. These tests pin that flag for the scenarios that drove the
// hole-digging regression fix.

TEST(StallDecision, BlockedRobotFlagsStallSoOutputIsCappedNotFloored)
{
  // A robot pushing hard into an obstacle: commanding 0.30 m/s but the odom
  // reads ~0. Once past the grace period in_stall must be true so the caller
  // caps cmd_vel at the 0.08 crawl and BYPASSES the 0.15 min_speed_mps floor
  // (flooring here is what dug holes in soft turf).
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;

  const auto out = mnp::StallDecision(0.30, 0.30, 0.0, 0.7, cfg, stall_time);
  EXPECT_TRUE(out.in_stall);
  EXPECT_DOUBLE_EQ(out.target_speed, cfg.stall_crawl_speed);  // 0.08, below the 0.15 floor.
}

TEST(StallDecision, NormalDrivingDoesNotFlagStallSoFloorStillApplies)
{
  // Healthy traction: in_stall stays false so the caller keeps the normal
  // min_speed_mps floor behaviour for smooth driving.
  double stall_time = 0.0;
  mnp::FtcStallCfg cfg;

  for (int i = 0; i < 10; ++i)
  {
    const auto out = mnp::StallDecision(0.30, 0.30, 0.29, 0.1, cfg, stall_time);
    EXPECT_FALSE(out.in_stall);
    EXPECT_DOUBLE_EQ(out.target_speed, 0.30);
  }
  EXPECT_DOUBLE_EQ(stall_time, 0.0);
}

TEST(ForwardSpeedRamp, ObstacleRestartDoesNotJumpToMinimumSpeed)
{
  // At 0.20 m/s² and 10 Hz, the first ramp step after a hard obstacle hold is
  // 0.02 m/s. The old unconditional floor changed it directly to 0.15 m/s.
  EXPECT_DOUBLE_EQ(mnp::ClampForwardToMovementRamp(0.30, 0.02, 0.15), 0.02);
}

TEST(ForwardSpeedRamp, MinimumSpeedFloorReturnsGradually)
{
  EXPECT_DOUBLE_EQ(mnp::ClampForwardToMovementRamp(0.30, 0.10, 0.15), 0.10);
  EXPECT_DOUBLE_EQ(mnp::ClampForwardToMovementRamp(0.30, 0.15, 0.15), 0.15);
  EXPECT_DOUBLE_EQ(mnp::ClampForwardToMovementRamp(0.05, 0.20, 0.15), 0.15);
}

TEST(ForwardSpeedRamp, HonorsMovementCapAndLeavesNonPositiveCommandsUnchanged)
{
  EXPECT_DOUBLE_EQ(mnp::ClampForwardToMovementRamp(0.12, 0.20, 0.0), 0.12);
  EXPECT_DOUBLE_EQ(mnp::ClampForwardToMovementRamp(0.30, 0.18, 0.15), 0.18);
  EXPECT_DOUBLE_EQ(mnp::ClampForwardToMovementRamp(0.0, 0.20, 0.15), 0.0);
  EXPECT_DOUBLE_EQ(mnp::ClampForwardToMovementRamp(-0.05, 0.20, 0.15), -0.05);
}

// The controller ramps its commanded speed down to exactly the crawl speed
// once the stall latches. With wheels that stay blocked the latch must hold:
// re-testing "command above the crawl" released it on the next tick, sent the
// target back to speed_fast and pushed 0.08 -> 0.20 m/s into the obstruction
// every grace period.
TEST(StallDecision, BlockedWheelsStayLatchedAtTheCrawlSpeed)
{
  mnp::FtcStallCfg cfg;  // ratio 0.35, grace 0.6 s, crawl 0.08
  const double dt = 0.1;
  const double acceleration = 0.2;  // nav2_params_base.yaml
  double stall_time = 0.0;
  double cmd = 0.20;
  int released_ticks = 0;
  for (int tick = 0; tick < 100; ++tick)
  {
    const auto out = mnp::StallDecision(0.20, cmd, /*measured=*/0.0, dt, cfg, stall_time);
    if (tick > 7 && !out.in_stall)
    {
      ++released_ticks;
    }
    // The controller's acceleration-limited ramp towards the eased target.
    cmd = out.target_speed < cmd ? std::max(out.target_speed, cmd - acceleration * dt)
                                 : std::min(out.target_speed, cmd + acceleration * dt);
  }
  EXPECT_EQ(released_ticks, 0);
  EXPECT_DOUBLE_EQ(cmd, cfg.stall_crawl_speed);
}

TEST(StallDecision, LatchedStallReleasesWhenTractionReturnsAtTheCrawl)
{
  mnp::FtcStallCfg cfg;
  double stall_time = 1.0;  // latched, past the grace
  ASSERT_TRUE(mnp::StallDecision(0.20, 0.08, 0.0, 0.1, cfg, stall_time).in_stall);
  // The robot now really moves at the crawl speed.
  const auto out = mnp::StallDecision(0.20, 0.08, 0.08, 0.1, cfg, stall_time);
  EXPECT_FALSE(out.in_stall);
  EXPECT_DOUBLE_EQ(out.target_speed, 0.20);
  EXPECT_DOUBLE_EQ(stall_time, 0.0);
}

// A robot that latched a stall while the carrot was not ahead of it (a slow
// wheel spin-up after a pivot) is commanded kp_lon * lead = 0, so it can never
// move fast enough to release the latch. The carrot must still build the lead
// that asks for the crawl speed.
TEST(StallDecision, LatchedStallWithNoCarrotLeadStillDrivesAndReleases)
{
  mnp::FtcStallCfg cfg;
  const double dt = 0.1, kp_lon = 1.0, acceleration = 0.2;
  double stall_time = 1.0;  // latched
  double cmd = cfg.stall_crawl_speed, lead = 0.0, measured = 0.0;
  bool released = false;
  for (int tick = 0; tick < 100 && !released; ++tick)
  {
    const auto out = mnp::StallDecision(0.20, cmd, measured, dt, cfg, stall_time);
    released = !out.in_stall;
    cmd = out.target_speed < cmd ? std::max(out.target_speed, cmd - acceleration * dt)
                                 : std::min(out.target_speed, cmd + acceleration * dt);
    if (!mnp::StallFreezesCarrot(out.in_stall, lead, cfg.stall_crawl_speed, kp_lon))
    {
      lead += cmd * dt;
    }
    measured = std::min(kp_lon * lead, cfg.stall_crawl_speed);  // healthy wheels
    lead -= measured * dt;
  }
  EXPECT_TRUE(released);
}

// Blocked wheels: the carrot stops at the crawl lead and cannot run away.
TEST(StallDecision, BlockedRobotCarrotLeadStaysAtTheCrawlLead)
{
  double lead = 0.0;
  for (int tick = 0; tick < 100; ++tick)
  {
    if (!mnp::StallFreezesCarrot(true, lead, 0.08, 1.0))
    {
      lead += 0.008;
    }
  }
  EXPECT_NEAR(lead, 0.08, 0.009);
}

TEST(StallDecision, AnUnlatchedCrawlCommandIsStillNotAStall)
{
  mnp::FtcStallCfg cfg;
  double stall_time = 0.0;
  for (int i = 0; i < 20; ++i)
  {
    EXPECT_FALSE(mnp::StallDecision(0.08, 0.08, 0.0, 0.1, cfg, stall_time).in_stall);
  }
  EXPECT_DOUBLE_EQ(stall_time, 0.0);
}
