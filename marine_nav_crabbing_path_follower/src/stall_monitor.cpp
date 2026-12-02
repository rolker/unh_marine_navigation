#include "marine_nav_crabbing_path_follower/stall_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace marine_nav_crabbing_path_follower
{

const char * stallRuleName(StallRule rule)
{
  switch (rule) {
    case StallRule::kNoProgress:
      return "no progress";
    case StallRule::kZeroCommand:
      return "zero command";
    case StallRule::kAvoidHold:
      return "avoidance hold cap";
    case StallRule::kAtGoalHold:
      return "at goal, not accepted";
    case StallRule::kNone:
    default:
      return "none";
  }
}

std::string StallVerdict::describe() const
{
  char buffer[512];
  switch (rule) {
    case StallRule::kNoProgress:
      std::snprintf(
        buffer, sizeof(buffer),
        "stall rule 1 (%s): distance to go not reduced for %.1f s (window %.1f s); "
        "best %.1f m, current %.1f m, last progress at %.1f m",
        stallRuleName(rule), elapsed_s, window_s, best_m, current_m, reference_m);
      break;
    case StallRule::kZeroCommand:
      std::snprintf(
        buffer, sizeof(buffer),
        "stall rule 2 (%s): commanded speed %.3f m/s at or below the zero threshold for "
        "%.1f s (limit %.1f s) with the goal not reached; best %.1f m, current %.1f m "
        "to go (progress window %.1f s)",
        stallRuleName(rule), command_speed, elapsed_s, limit_s, best_m, current_m, window_s);
      break;
    case StallRule::kAvoidHold:
      std::snprintf(
        buffer, sizeof(buffer),
        "stall rule 3 (%s): avoidance hold %.1f s since the last progress (cap %.1f s); "
        "best %.1f m, current %.1f m to go (progress window %.1f s)",
        stallRuleName(rule), elapsed_s, limit_s, best_m, current_m, window_s);
      break;
    case StallRule::kAtGoalHold:
      std::snprintf(
        buffer, sizeof(buffer),
        "stall (%s): inside the goal checker's xy tolerance for %.1f s (limit %.1f s) "
        "without the goal being reached; best %.1f m, current %.1f m to go "
        "(progress window %.1f s)",
        stallRuleName(rule), elapsed_s, limit_s, best_m, current_m, window_s);
      break;
    case StallRule::kNone:
    default:
      return "no stall";
  }
  return std::string(buffer);
}

void StallMonitor::reset()
{
  *this = StallMonitor();
}

void StallMonitor::restart(const StallInput & input)
{
  reset();
  started_ = true;
  last_now_s_ = input.now_s;
  // A non-finite first distance leaves the reference unseeded; the first
  // finite one seeds it in update(). Seeding 0 here would make every later
  // drop count for nothing (half of 0 is required) and trip rule 1.
  const double d = input.distance_to_go_m;
  have_reference_ = std::isfinite(d);
  reference_m_ = have_reference_ ? d : 0.0;
  best_m_ = reference_m_;
  current_m_ = reference_m_;
}

StallVerdict StallMonitor::raise(
  StallRule rule, double elapsed_s, double limit_s, const StallInput & input,
  const StallConfig & config)
{
  StallVerdict v;
  v.rule = rule;
  v.first = true;
  v.elapsed_s = elapsed_s;
  v.limit_s = limit_s;
  v.window_s = config.progress_window_s;
  v.reference_m = reference_m_;
  v.best_m = best_m_;
  v.current_m = current_m_;
  v.command_speed = input.command_speed;
  latched_ = true;
  verdict_ = v;
  verdict_.first = false;
  return v;
}

StallVerdict StallMonitor::update(const StallInput & input, const StallConfig & config)
{
  if (!config.enabled) {
    reset();
    return StallVerdict();
  }

  // A non-finite time carries no information: change nothing (a NaN would
  // otherwise read as a restart gap and clear a latched verdict, and repeated
  // +Inf would give a NaN dt).
  if (!std::isfinite(input.now_s)) {
    return latched_ ? verdict_ : StallVerdict();
  }

  // A long gap (or time running backwards) is a new or resumed goal, not a
  // stall: restart, which also clears a latched verdict.
  const bool gap = started_ &&
    (!(input.now_s >= last_now_s_) || input.now_s - last_now_s_ > config.restart_gap_s);
  if (!started_ || gap) {
    restart(input);
    return StallVerdict();
  }

  const double dt = input.now_s - last_now_s_;
  last_now_s_ = input.now_s;

  if (latched_) {
    return verdict_;
  }

  // Rule 1 bookkeeping: progress is a drop of the distance to go below the
  // last counted reference by min_progress_m, or by half the reference when
  // less than 2 * min_progress_m is left (so the end of a line still counts).
  // A non-finite distance carries no information: nothing is counted.
  const double d = input.distance_to_go_m;
  if (std::isfinite(d) && !have_reference_) {
    // First finite distance of this goal: seed, count nothing.
    have_reference_ = true;
    reference_m_ = d;
    best_m_ = d;
    current_m_ = d;
  } else if (std::isfinite(d)) {
    current_m_ = d;
    best_m_ = std::min(best_m_, d);
    const double required =
      std::min(config.min_progress_m, 0.5 * std::max(reference_m_, 0.0));
    if (required > 0.0 && d <= reference_m_ - required) {
      reference_m_ = d;
      no_progress_s_ = 0.0;
      hold_s_ = 0.0;
      at_goal_s_ = 0.0;
    }
  }

  // A command clears rule 2's zero-command time even during a hold below, so
  // time from before a hold in which the controller was trying is not stale.
  if (input.command_speed > config.min_command_speed) {
    zero_command_s_ = 0.0;
  }

  // Rule 3: an avoidance hold pauses rules 1 and 2, up to its cap.
  if (input.avoiding) {
    hold_s_ += dt;
    if (hold_s_ > config.max_avoid_hold_s) {
      return raise(StallRule::kAvoidHold, hold_s_, config.max_avoid_hold_s, input, config);
    }
    return StallVerdict();
  }

  // At the goal: paused as well, up to its own cap (see the header).
  if (input.at_goal) {
    at_goal_s_ += dt;
    if (at_goal_s_ > config.at_goal_timeout_s) {
      return raise(StallRule::kAtGoalHold, at_goal_s_, config.at_goal_timeout_s, input, config);
    }
    return StallVerdict();
  }

  // Rule 2: the controller is not trying.
  if (!(input.command_speed > config.min_command_speed)) {
    zero_command_s_ += dt;
  } else {
    zero_command_s_ = 0.0;
  }
  if (zero_command_s_ >= config.zero_command_timeout_s) {
    return raise(
      StallRule::kZeroCommand, zero_command_s_, config.zero_command_timeout_s, input, config);
  }

  // Rule 1: no progress along the followed path.
  no_progress_s_ += dt;
  if (no_progress_s_ >= config.progress_window_s) {
    return raise(StallRule::kNoProgress, no_progress_s_, config.progress_window_s, input, config);
  }

  return StallVerdict();
}

}  // namespace marine_nav_crabbing_path_follower
