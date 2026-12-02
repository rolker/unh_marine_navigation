// Unit tests for StallMonitor (stall_monitor.hpp), the follower's ROS-free
// stall detector. The incident it exists for (2026-10-22 demo): boats sat on a
// running FollowPath goal with a zero command for 5+ minutes while a current
// drifted them, and nothing aborted.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "marine_nav_crabbing_path_follower/stall_monitor.hpp"

using marine_nav_crabbing_path_follower::StallConfig;
using marine_nav_crabbing_path_follower::StallInput;
using marine_nav_crabbing_path_follower::StallMonitor;
using marine_nav_crabbing_path_follower::StallRule;
using marine_nav_crabbing_path_follower::StallVerdict;

namespace
{

constexpr double kDt = 0.2;  // a 5 Hz controller_server

StallInput cycle(double t, double to_go, double speed, bool at_goal = false, bool avoiding = false)
{
  StallInput in;
  in.now_s = t;
  in.distance_to_go_m = to_go;
  in.command_speed = speed;
  in.at_goal = at_goal;
  in.avoiding = avoiding;
  return in;
}

// Run the monitor from t0 for `seconds` with a distance to go that changes at
// `rate` m/s from `to_go`, commanding `speed`. Returns the first verdict (or
// none) and leaves `t` at the time of the last update.
StallVerdict run(
  StallMonitor & m, const StallConfig & c, double & t, double seconds, double & to_go,
  double rate, double speed, bool at_goal = false, bool avoiding = false)
{
  const double end = t + seconds;
  while (t < end - 1e-9) {
    t += kDt;
    to_go += rate * kDt;
    const StallVerdict v = m.update(cycle(t, to_go, speed, at_goal, avoiding), c);
    if (v.stalled()) {
      return v;
    }
  }
  return StallVerdict();
}

}  // namespace

TEST(StallMonitor, SteadyProgressNeverTrips)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 2000.0;
  m.update(cycle(t, to_go, 1.8), c);
  // A field echoboat at 1.8 m/s for 10 minutes.
  EXPECT_FALSE(run(m, c, t, 600.0, to_go, -1.8, 1.8).stalled());
}

TEST(StallMonitor, ProgressResetsTheWindow)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 500.0;
  m.update(cycle(t, to_go, 1.0), c);
  // 25 s of nothing, then 11 m of progress, then 25 s of nothing: the window
  // (30 s) restarted at the progress, so no verdict.
  EXPECT_FALSE(run(m, c, t, 25.0, to_go, 0.0, 1.0).stalled());
  EXPECT_FALSE(run(m, c, t, 2.0, to_go, -5.5, 1.0).stalled());
  EXPECT_FALSE(run(m, c, t, 25.0, to_go, 0.0, 1.0).stalled());
  // ... and it does trip once the new window runs out.
  const StallVerdict v = run(m, c, t, 10.0, to_go, 0.0, 1.0);
  EXPECT_EQ(v.rule, StallRule::kNoProgress);
}

TEST(StallMonitor, DriftWithoutGainTripsRule1)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 300.0;
  m.update(cycle(t, to_go, 2.0), c);
  // Commanding speed but pushed sideways/backwards: the distance to go creeps
  // up. Rule 1 fires at the window.
  const StallVerdict v = run(m, c, t, 60.0, to_go, 0.05, 2.0);
  ASSERT_EQ(v.rule, StallRule::kNoProgress);
  EXPECT_TRUE(v.first);
  EXPECT_NEAR(v.elapsed_s, 30.0, kDt + 1e-9);
  EXPECT_NEAR(t, 30.0, kDt + 1e-9);
  EXPECT_DOUBLE_EQ(v.window_s, 30.0);
  EXPECT_DOUBLE_EQ(v.best_m, 300.0);
  EXPECT_GT(v.current_m, 300.0);
  const std::string text = v.describe();
  EXPECT_NE(text.find("rule 1"), std::string::npos) << text;
  EXPECT_NE(text.find("window 30.0 s"), std::string::npos) << text;
  EXPECT_NE(text.find("best 300.0 m"), std::string::npos) << text;
}

TEST(StallMonitor, SlowButSufficientProgressDoesNotTrip)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 300.0;
  m.update(cycle(t, to_go, 2.0), c);
  // 0.4 m/s of progress beats 10 m / 30 s.
  EXPECT_FALSE(run(m, c, t, 300.0, to_go, -0.4, 2.0).stalled());
}

TEST(StallMonitor, DetourThatLengthensThenShortensDoesNotTrip)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 400.0;
  m.update(cycle(t, to_go, 1.8), c);
  EXPECT_FALSE(run(m, c, t, 20.0, to_go, -1.8, 1.8).stalled());
  // The decorator reshapes: the path ahead gets 25 m longer in one cycle, and
  // the boat then drives the detour at 1.8 m/s (the avoiding flag is set while
  // it deviates).
  to_go += 25.0;
  EXPECT_FALSE(run(m, c, t, 30.0, to_go, -1.8, 1.8, false, true).stalled());
  // Back on the nominal line.
  EXPECT_FALSE(run(m, c, t, 120.0, to_go, -1.8, 1.8).stalled());
}

TEST(StallMonitor, DetourWithoutTheAvoidingFlagStillRecovers)
{
  // Even without the flag (a primary not wrapped by the decorator, or a
  // reshape below the flag's threshold) a short detour is absorbed by the
  // window: +15 m, then 1.8 m/s.
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 400.0;
  m.update(cycle(t, to_go, 1.8), c);
  to_go += 15.0;
  EXPECT_FALSE(run(m, c, t, 120.0, to_go, -1.8, 1.8).stalled());
}

TEST(StallMonitor, ShortZeroCommandIsFineLongerTripsRule2)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 1.0), c);
  EXPECT_FALSE(run(m, c, t, 4.0, to_go, -1.0, 0.0).stalled());
  // A command again resets the zero timer.
  EXPECT_FALSE(run(m, c, t, 1.0, to_go, -1.0, 1.0).stalled());
  EXPECT_FALSE(run(m, c, t, 4.0, to_go, -1.0, 0.01).stalled());
  const StallVerdict v = run(m, c, t, 5.0, to_go, 0.0, 0.0);
  ASSERT_EQ(v.rule, StallRule::kZeroCommand);
  EXPECT_NEAR(v.elapsed_s, 5.0, kDt + 1e-9);
  EXPECT_DOUBLE_EQ(v.limit_s, 5.0);
  EXPECT_NE(v.describe().find("rule 2"), std::string::npos);
}

TEST(StallMonitor, CommandAtTheThresholdCountsAsZero)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 1.0), c);
  EXPECT_EQ(run(m, c, t, 6.0, to_go, -0.5, c.min_command_speed).rule, StallRule::kZeroCommand);
}

TEST(StallMonitor, AvoidingPausesBothRulesAndTripsAtTheCap)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 1.0), c);
  // Holding (zero command, no progress) while avoiding: nothing for 120 s ...
  EXPECT_FALSE(run(m, c, t, 119.0, to_go, 0.0, 0.0, false, true).stalled());
  // ... then Rule 3.
  const StallVerdict v = run(m, c, t, 5.0, to_go, 0.0, 0.0, false, true);
  ASSERT_EQ(v.rule, StallRule::kAvoidHold);
  EXPECT_DOUBLE_EQ(v.limit_s, 120.0);
  EXPECT_NE(v.describe().find("rule 3"), std::string::npos);
}

TEST(StallMonitor, AvoidancePausesRatherThanRestartsTheTimers)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 1.0), c);
  // 3 s of zero command, a 10 s hold, 3 s more of zero command: 6 s in all
  // outside the hold, so Rule 2 fires (the hold paused, did not reset, it).
  EXPECT_FALSE(run(m, c, t, 3.0, to_go, 0.0, 0.0).stalled());
  EXPECT_FALSE(run(m, c, t, 10.0, to_go, 0.0, 0.0, false, true).stalled());
  EXPECT_EQ(run(m, c, t, 3.0, to_go, 0.0, 0.0).rule, StallRule::kZeroCommand);
}

TEST(StallMonitor, ACommandDuringAnAvoidanceHoldClearsTheZeroCommandTime)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 1.0), c);
  // 4.8 s of zero command, then a 10 s hold in which the controller commands
  // speed: the zero-command time from before the hold is stale, so 1 s of
  // zero command after the hold is not 5 s of it.
  EXPECT_FALSE(run(m, c, t, 4.8, to_go, 0.0, 0.0).stalled());
  EXPECT_FALSE(run(m, c, t, 10.0, to_go, 0.0, 1.0, false, true).stalled());
  EXPECT_FALSE(run(m, c, t, 1.0, to_go, 0.0, 0.0).stalled());
}

TEST(StallMonitor, ACommandWhileAtTheGoalClearsTheZeroCommandTime)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 1.0), c);
  EXPECT_FALSE(run(m, c, t, 4.8, to_go, 0.0, 0.0).stalled());
  EXPECT_FALSE(run(m, c, t, 10.0, to_go, 0.0, 1.0, true).stalled());
  EXPECT_FALSE(run(m, c, t, 1.0, to_go, 0.0, 0.0).stalled());
}

TEST(StallMonitor, FlickeringHoldsCannotDodgeTheCap)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 1.0), c);
  // Holds of 10 s with one cycle of no hold in between, commanding speed but
  // making no progress: the hold time accumulates since the last progress.
  StallVerdict v;
  for (int i = 0; i < 20 && !v.stalled(); ++i) {
    v = run(m, c, t, 10.0, to_go, 0.0, 1.0, false, true);
    if (!v.stalled()) {
      v = run(m, c, t, kDt, to_go, 0.0, 1.0);
    }
  }
  EXPECT_EQ(v.rule, StallRule::kAvoidHold);
  EXPECT_LT(t, 140.0);
}

TEST(StallMonitor, AtGoalPausesTheRulesUpToItsCap)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 3.0;
  m.update(cycle(t, to_go, 0.0, true), c);
  // At the goal with a zero command: the goal checker normally ends the goal
  // on this very cycle. Not a stall for at_goal_timeout_s ...
  EXPECT_FALSE(run(m, c, t, 29.0, to_go, 0.0, 0.0, true).stalled());
  // ... after which a goal checker that never accepts is reported.
  EXPECT_EQ(run(m, c, t, 5.0, to_go, 0.0, 0.0, true).rule, StallRule::kAtGoalHold);
}

TEST(StallMonitor, VerdictLatchesUntilReset)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 0.0), c);
  const StallVerdict v = run(m, c, t, 10.0, to_go, 0.0, 0.0);
  ASSERT_EQ(v.rule, StallRule::kZeroCommand);
  ASSERT_TRUE(v.first);
  EXPECT_TRUE(m.latched());
  // Even with a command and progress, the verdict is re-reported (not first).
  // (In Nav2 Jazzy the first FailedToMakeProgress already ends the goal;
  // failure_tolerance applies to NoValidControl only.)
  t += kDt;
  const StallVerdict again = m.update(cycle(t, 50.0, 2.0), c);
  EXPECT_EQ(again.rule, StallRule::kZeroCommand);
  EXPECT_FALSE(again.first);
  // A new goal resets it.
  m.reset();
  EXPECT_FALSE(m.latched());
  t += kDt;
  EXPECT_FALSE(m.update(cycle(t, 50.0, 0.0), c).stalled());
}

TEST(StallMonitor, RestartGapClearsTheLatchAndStartsClean)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 0.0), c);
  ASSERT_TRUE(run(m, c, t, 10.0, to_go, 0.0, 0.0).stalled());
  // The behavior tree's recovery waits 5 s before retrying the same goal.
  t += 5.0;
  EXPECT_FALSE(m.update(cycle(t, to_go, 0.0), c).stalled());
  EXPECT_FALSE(m.latched());
  // The retry gets the full timeout again.
  EXPECT_FALSE(run(m, c, t, 4.0, to_go, 0.0, 0.0).stalled());
  EXPECT_TRUE(run(m, c, t, 2.0, to_go, 0.0, 0.0).stalled());
}

TEST(StallMonitor, OldStateDoesNotLeakIntoALaterGoal)
{
  // A goal completed normally (no verdict), then the same line is re-run much
  // later: the first cycle must not see minutes of "no progress".
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 1.0), c);
  EXPECT_FALSE(run(m, c, t, 20.0, to_go, 0.0, 1.0).stalled());
  t += 600.0;
  EXPECT_FALSE(m.update(cycle(t, to_go, 1.0), c).stalled());
  EXPECT_FALSE(run(m, c, t, 20.0, to_go, 0.0, 1.0).stalled());
}

TEST(StallMonitor, ClockRunningBackwardsRestarts)
{
  StallMonitor m;
  StallConfig c;
  double t = 100.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 0.0), c);
  EXPECT_FALSE(run(m, c, t, 4.0, to_go, 0.0, 0.0).stalled());
  t = 50.0;  // sim time reset
  EXPECT_FALSE(m.update(cycle(t, to_go, 0.0), c).stalled());
  EXPECT_FALSE(run(m, c, t, 4.0, to_go, 0.0, 0.0).stalled());
}

TEST(StallMonitor, ANonFiniteTimeDoesNotClearALatchedVerdict)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 0.0), c);
  ASSERT_EQ(run(m, c, t, 10.0, to_go, 0.0, 0.0).rule, StallRule::kZeroCommand);
  EXPECT_EQ(m.update(cycle(std::nan(""), to_go, 0.0), c).rule, StallRule::kZeroCommand);
  EXPECT_TRUE(m.latched());
  t += kDt;
  EXPECT_EQ(m.update(cycle(t, to_go, 0.0), c).rule, StallRule::kZeroCommand);
}

TEST(StallMonitor, ANonFiniteTimeChangesNothing)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 100.0;
  m.update(cycle(t, to_go, 0.0), c);
  EXPECT_FALSE(run(m, c, t, 4.0, to_go, 0.0, 0.0).stalled());
  // Bad times are ignored: they neither restart the monitor nor put a NaN
  // into its timers, so the zero-command run goes on counting.
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(m.update(cycle(inf, to_go, 0.0), c).stalled());
  EXPECT_FALSE(m.update(cycle(inf, to_go, 0.0), c).stalled());
  EXPECT_FALSE(m.update(cycle(std::nan(""), to_go, 0.0), c).stalled());
  EXPECT_EQ(run(m, c, t, 2.0, to_go, 0.0, 0.0).rule, StallRule::kZeroCommand);
}

TEST(StallMonitor, TheLastMetresStillCountAsProgress)
{
  // With 12 m to go, a full 10 m drop would need the boat to reach 2 m; half of
  // what is left counts instead, so a boat finishing slowly is not flagged.
  // At 0.25 m/s it drops 7.5 m per 30 s window, less than 10 m, but each half
  // of what is left (6 m, 3 m, 1.5 m...) within the window: 45 s, past the
  // window, with no verdict.
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  double to_go = 12.0;
  m.update(cycle(t, to_go, 0.5), c);
  EXPECT_FALSE(run(m, c, t, 45.0, to_go, -0.25, 0.5).stalled());
  EXPECT_GT(t, c.progress_window_s);
  EXPECT_GT(to_go, 0.0);
}

TEST(StallMonitor, DisabledNeverTripsAndForgets)
{
  StallMonitor m;
  StallConfig c;
  c.enabled = false;
  double t = 0.0;
  double to_go = 100.0;
  EXPECT_FALSE(run(m, c, t, 600.0, to_go, 0.0, 0.0).stalled());
  // Re-enabled: starts clean.
  c.enabled = true;
  EXPECT_FALSE(run(m, c, t, 4.0, to_go, 0.0, 0.0).stalled());
  EXPECT_TRUE(run(m, c, t, 2.0, to_go, 0.0, 0.0).stalled());
}

TEST(StallMonitor, NonFiniteDistanceIsNotProgress)
{
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  m.update(cycle(t, 100.0, 1.0), c);
  StallVerdict v;
  while (!v.stalled() && t < 60.0) {
    t += kDt;
    v = m.update(cycle(t, std::nan(""), 1.0), c);
  }
  EXPECT_EQ(v.rule, StallRule::kNoProgress);
}

TEST(StallMonitor, NonFiniteFirstDistanceDoesNotDisableProgress)
{
  // A NaN distance on the cycle that starts the monitor used to seed the
  // progress reference with 0, after which no finite distance could ever
  // count as progress (half of 0 is required), so a boat making steady
  // progress tripped rule 1 at the window. The first finite distance now
  // seeds the reference instead.
  StallMonitor m;
  StallConfig c;
  double t = 0.0;
  m.update(cycle(t, std::nan(""), 1.8), c);
  double to_go = 500.0;
  EXPECT_FALSE(run(m, c, t, 120.0, to_go, -1.8, 1.8).stalled());
  // ... and with no progress after the seed it still trips at the window.
  const StallVerdict v = run(m, c, t, 60.0, to_go, 0.0, 1.8);
  EXPECT_EQ(v.rule, StallRule::kNoProgress);
  EXPECT_NEAR(v.best_m, to_go, 1e-9);
}
