#ifndef MARINE_NAV_CRABBING_PATH_FOLLOWER__STALL_MONITOR_HPP_
#define MARINE_NAV_CRABBING_PATH_FOLLOWER__STALL_MONITOR_HPP_

#include <string>

namespace marine_nav_crabbing_path_follower
{

// Stall detection for the crabbing path follower (ROS-free; time is passed in).
//
// Incident 2026-10-22: every demo boat sat on a running FollowPath goal with a
// zero cmd_vel for 5+ minutes while the current drifted it at 1-4 m/s. The
// follower returned zero because the boat was past the end of the path, the
// goal checker was not satisfied, and nav2's SimpleProgressChecker measures
// displacement, which the current supplied. Nothing aborted. The progress
// checker only sees the pose, so a check that understands the path and the
// controller's intent has to live in the controller: this monitor.
//
// It is fed once per control cycle and applies three rules:
//
//   Rule 1 (no progress): the distance to go has not dropped by
//     min_progress_m (or by half of what is left, whichever is smaller, so the
//     last metres can still count) within progress_window_s.
//   Rule 2 (zero command): the commanded speed has been at or below
//     min_command_speed for zero_command_timeout_s with the goal not reached.
//   Rule 3 (avoidance hold): while the avoidance decorator is deviating, rules
//     1 and 2 are paused, up to max_avoid_hold_s of hold since the last
//     progress; past that the hold itself is the verdict.
//
// While the boat is at the goal (inside the goal checker's xy tolerance) rules
// 1 and 2 are paused as well, up to at_goal_timeout_s since the last
// progress: the controller_server normally ends the goal on that same cycle,
// so a boat that sits at the goal that long is waiting on a goal checker
// condition it cannot meet (a yaw or "stopped" check against a current).
//
// The distance to go is the remaining arc length from the boat's projection to
// the path end PLUS the boat's cross-track distance from the current segment
// (the distance to the final pose once the boat is past the end), so closing a
// large cross-track offset at a steep crab counts as progress and a sideways
// drift does not.
//
// The timers accumulate only the time between consecutive updates, so a pause
// really pauses them. A gap between updates longer than restart_gap_s (or a
// clock running backwards) restarts the monitor: that is a new FollowPath goal
// (for example the behavior tree's retry after its Wait) or a resumed one, not
// a stall.
//
// A verdict LATCHES: every later update returns the same verdict until reset()
// or a restart gap. The controller_server tolerates controller exceptions for
// failure_tolerance seconds since the last valid command before it aborts the
// goal; if one exception were followed by a valid command the abort would
// never come. reset() is called on a genuinely new goal.
struct StallConfig
{
  bool enabled = true;
  double progress_window_s = 30.0;
  double min_progress_m = 10.0;
  double zero_command_timeout_s = 5.0;
  double min_command_speed = 0.05;
  double max_avoid_hold_s = 120.0;
  double at_goal_timeout_s = 30.0;
  double restart_gap_s = 2.0;
};

struct StallInput
{
  double now_s = 0.0;             ///< monotonic-enough time of this cycle (s)
  double distance_to_go_m = 0.0;  ///< see the class comment (m)
  double command_speed = 0.0;     ///< |commanded planar velocity| this cycle (m/s)
  bool at_goal = false;           ///< inside the goal checker's xy tolerance
  bool avoiding = false;          ///< the avoidance decorator is deviating
};

enum class StallRule
{
  kNone,
  kNoProgress,      ///< Rule 1
  kZeroCommand,     ///< Rule 2
  kAvoidHold,       ///< Rule 3: an avoidance hold outlasted its cap
  kAtGoalHold,      ///< at the goal but the goal checker never accepted it
};

struct StallVerdict
{
  StallRule rule = StallRule::kNone;
  bool first = false;          ///< true only on the update that raised it
  double elapsed_s = 0.0;      ///< how long the rule's condition held
  double limit_s = 0.0;        ///< the rule's limit
  double window_s = 0.0;       ///< progress_window_s at the verdict
  double reference_m = 0.0;    ///< distance to go at the last counted progress
  double best_m = 0.0;         ///< smallest distance to go seen for this goal
  double current_m = 0.0;      ///< distance to go at the verdict
  double command_speed = 0.0;  ///< commanded speed at the verdict

  bool stalled() const {return rule != StallRule::kNone;}

  /// "stall rule N (name): ..." with the numbers.
  std::string describe() const;
};

/// Short name of a rule, for logs ("no progress", "zero command", ...).
const char * stallRuleName(StallRule rule);

class StallMonitor
{
public:
  /// Forget everything (a genuinely new goal, or after a verdict was acted on).
  void reset();

  /// Feed one control cycle. Returns kNone, or the (latched) verdict.
  StallVerdict update(const StallInput & input, const StallConfig & config);

  bool latched() const {return latched_;}

private:
  void restart(const StallInput & input);
  StallVerdict raise(
    StallRule rule, double elapsed_s, double limit_s, const StallInput & input,
    const StallConfig & config);

  bool started_ = false;
  double last_now_s_ = 0.0;
  bool have_reference_ = false;  ///< a finite distance to go has been seen
  double reference_m_ = 0.0;
  double best_m_ = 0.0;
  double current_m_ = 0.0;
  double no_progress_s_ = 0.0;
  double zero_command_s_ = 0.0;
  double hold_s_ = 0.0;
  double at_goal_s_ = 0.0;
  bool latched_ = false;
  StallVerdict verdict_;
};

}  // namespace marine_nav_crabbing_path_follower

#endif  // MARINE_NAV_CRABBING_PATH_FOLLOWER__STALL_MONITOR_HPP_
