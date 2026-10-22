# marine_nav_crabbing_path_follower

Nav2 plugins for marine path following:

| Plugin type | Base class | What it does |
|---|---|---|
| `marine_nav_crabbing_path_follower::CrabbingPathFollower` | `nav2_core::Controller` | Follows a path while crabbing into wind and current; detects stalls (below) |
| `marine_nav_crabbing_path_follower::EndGateGoalChecker` | `nav2_core::GoalChecker` | Survey-line end gate: an overshoot past the line's end completes the line |

This README covers stall detection, the end-of-path behaviour and the end-gate
goal checker. The follower's other parameters (speed, PID, look-ahead,
turn-speed regulation, marine_control panel) are documented where they are
declared, in `src/crabbing_path_follower.cpp` and
`include/marine_nav_crabbing_path_follower/crabbing_path_follower.h`.

## End of the path

The controller_server ends a FollowPath goal only when its goal checker
accepts the boat. When the boat projects past the end of the last segment and
the goal checker has not accepted it (it overshot the end outside the goal
tolerance), the follower steers back to the path's final pose and keeps
driving there until the goal checker succeeds, the way nav2's pure-pursuit
controllers clamp their look-ahead to the final pose. Before this, the
follower commanded zero there, and the stall monitor's rule 2 aborted the goal
5 s later: on 2026-10-22 that failed survey lines whose lead-in transit
overshot its end in the U-turn onto the line (10 m/s, a 35 m hull, the next
line 60 m to the side).

Past the end (`path_geometry.hpp`, `pastEndSteering`):

- **Heading**: the bearing from the boat to the final pose (the line of
  sight), through the same heading loop as on the path:
  `angular.z = clamp(heading_rate_gain * heading_error, ±max_yaw_rate)`. There
  is no crab angle: the cross-track PID corrects the offset from a segment,
  and on the line of sight that offset is zero by construction. A current is
  absorbed by re-aiming at the final pose every cycle. The PID is not run past
  the end and keeps its state for the path; a past-end spell longer than
  `pid.reset_threshold_seconds` restarts it, like any other pause.
- **Speed**: `linear.x = path speed * max(floor, past_end_speed_factor *
  cos(heading_error))`, with `floor = min(past_end_min_speed_factor,
  past_end_speed_factor)`. The path speed is what the last segment would get:
  `default_speed` under the controller_server's speed limit (or the avoidance
  decorator's `avoid_speed`), or the last segment's trajectory speed when its
  poses are stamped. Pointing at the final pose the boat runs at
  `past_end_speed_factor` of it; with the final pose abeam or behind it slows
  to the floor, which shrinks its turning circle (speed / yaw rate) so it can
  turn back onto a point it has overshot. The turn-speed regulators,
  look-ahead and crab-angle division do not apply.
- **Not a latch**: every cycle re-checks the last segment. A boat that comes
  back alongside the path (it projects onto the last segment again) follows
  the path normally on that cycle.
- **Ending it**: the goal ends when the goal checker accepts the boat (the
  general goal checker's xy tolerance, or the end gate below for survey
  lines). A boat that circles or wanders without closing on the final pose is
  ended by stall rule 1: past the end the distance to go is the straight
  distance to the final pose, which an approach shrinks and an orbit does not.
  Rule 2 normally does not fire past the end any more, since the command is
  not zero.
- **Logs**: one INFO (throttled to 5 s) when the boat goes past the end, with
  its distance and heading error to the final pose and the commanded speed,
  and one when it is back alongside the path.

### Parameters

Under `<plugin name>.`, in the follower's live tunable family: declared with a
`FloatingPointRange` descriptor (a startup `<name>_range` override, like the
other tunables', may narrow it but not raise its ceiling above 1), validated
by the parameter callback, live (`ros2 param set`), and on the marine_control
panel (group `speed`). A startup value above 1 fails bring-up loudly.

| Parameter | Default | Range | Validation | Meaning |
|---|---|---|---|---|
| `past_end_speed_factor` | `0.5` | [0, 1] | >= 0, <= 1 | fraction of the path speed when pointing at the final pose; `0` switches past-end steering off (the zero command of before 2026-10-22) |
| `past_end_min_speed_factor` | `0.25` | [0, 1] | > 0, <= 1 | fraction of the path speed with the final pose abeam or behind (capped at `past_end_speed_factor`) |

The defaults are fractions, so they scale with the boat's speed:

| Boat | Path speed | Pointing at the end | Turning back | Turning circle at the floor |
|---|---|---|---|---|
| demo hull (35 m, `max_yaw_rate` 0.52 rad/s) | 10 m/s | 5 m/s | 2.5 m/s | 4.8 m radius |
| echoboat (velocity_smoother yaw limit 1.0-1.5 rad/s) | 1.8 m/s | 0.9 m/s | 0.45 m/s | under 0.5 m radius |

Both turning circles are well inside the 10 m (demo) and 4.5 m (echoboat) goal
tolerances, so an overshoot converges instead of orbiting. The floor is above
the stall monitor's zero-command threshold (`stall.min_command_speed`, 0.05
m/s) for any path speed above 0.2 m/s.

## Stall detection

The 2026-10-22 demo had every boat sitting on a running FollowPath goal with a
zero `cmd_vel` for 5+ minutes while the current drifted them at 1-4 m/s. The
goal checker was not satisfied, and nav2's `SimpleProgressChecker` measures
displacement, which the current supplied, so nothing aborted. A progress
checker only sees the pose; the follower knows the path and what it is
commanding, so the check lives there (`StallMonitor`,
`include/marine_nav_crabbing_path_follower/stall_monitor.hpp`).

It is fed once per control cycle with the **distance to go**: the remaining arc
length from the boat's projection on its current segment to the path end, plus
the boat's distance from that projection (its cross-track distance; once past
the end, the straight distance to the final pose). Closing a large cross-track
offset at a steep crab counts as progress; being pushed sideways does not.

| Rule | Fires when |
|---|---|
| 1, no progress | the distance to go has not dropped by `stall.min_progress_m` (or by half of what is left, when less than twice that remains) within `stall.progress_window_s` |
| 2, zero command | the commanded planar speed has been at or below `stall.min_command_speed` for `stall.zero_command_timeout_s`, with the boat not at the goal |
| 3, avoidance hold | the avoidance decorator has been deviating for more than `stall.max_avoid_hold_s` in total since the last progress. While it deviates, rules 1 and 2 are paused |
| at goal, not accepted | the boat has been inside the goal checker's xy tolerance for more than `stall.at_goal_timeout_s` since the last progress without the goal ending. While it is inside, rules 1 and 2 are paused |

Details:

- "At the goal" is a geometric test: the distance from the boat to the final
  plan pose against the xy tolerance the goal checker reports through
  `getTolerances()`. The follower never calls `isGoalReached()`:
  `nav2_controller::SimpleGoalChecker` is stateful (`stateful: true`, the
  default, stops re-checking xy once xy has been reached), so an extra call
  would change the controller_server's own decision. No goal checker, or no
  valid xy tolerance, means "not at the goal".
- The avoidance flag comes from `marine_nav_avoidance_controller`, through
  `marine_nav_utilities::AvoidanceStateSink` (the follower implements it). A
  bare follower never holds.
- The timers count only the time between consecutive cycles, so a pause
  pauses them. A gap between cycles longer than `stall.restart_gap_s` (or the
  clock running backwards) restarts the monitor: that is a new or resumed
  goal, such as the behavior tree's retry after its 5 s Wait.
- The monitor restarts on a genuinely new goal: the final pose moved more than
  `new_plan_goal_tolerance`, the same test that resets the cursor. The
  avoidance decorator's same-goal re-issues (every cycle) do not restart it.
- A verdict logs ONE `ERROR` naming the rule and its numbers (elapsed time and
  limit, the progress window, the best and current distance to go, the
  distance at the last counted progress, the cursor and the plan size), then
  throws `nav2_core::FailedToMakeProgress` with the same text.
- The verdict latches: it is thrown again on every cycle until a new goal or a
  restart gap. The controller_server tolerates controller exceptions for
  `failure_tolerance` seconds since the last valid command before it aborts,
  so a single exception followed by a valid command would never abort.

### What the behavior tree sees

The controller_server aborts the FollowPath action. Its error code depends on
the controller_server's `failure_tolerance` (nav2 jazzy):

| `failure_tolerance` | Result |
|---|---|
| `0.0` | aborted at once, `FAILED_TO_MAKE_PROGRESS` (105) |
| `> 0` (the project configs use `0.3`) | zero velocity is published while the exceptions persist; after `failure_tolerance` s, aborted with `PATIENCE_EXCEEDED` (104), "Controller patience exceeded" |
| `-1` | never aborted: stall detection cannot end the goal |

In `run_tasks.xml` the SurveyLine `RecoveryNode` treats any FollowPath failure
alike: Wait 5 s, retry, up to 3 retries, then the line is recorded failed
(`SetTaskFailed`) and the mission moves on. The 5 s Wait is longer than the
default `stall.restart_gap_s`, so each retry starts with a clean monitor.

### Parameters

All under `<plugin name>.` (for example `FollowPath.stall.enabled`). Doubles
are declared with a `FloatingPointRange` descriptor and dynamic typing, so an
integer YAML value is accepted and coerced. They are live (`ros2 param set`),
validated by the follower's parameter callback, and not on the marine_control
panel. A value the callback rejects at startup fails loudly at declare time,
like the follower's other tunables.

| Parameter | Default | Range | Validation | Meaning |
|---|---|---|---|---|
| `stall.enabled` | `true` | bool | bool | master switch (false clears the monitor) |
| `stall.progress_window_s` | `30.0` | [0, 3600] | > 0 | rule 1 window (s) |
| `stall.min_progress_m` | `10.0` | [0, 1000] | > 0 | rule 1 required drop of the distance to go (m) |
| `stall.zero_command_timeout_s` | `5.0` | [0, 600] | > 0 | rule 2 timeout (s) |
| `stall.min_command_speed` | `0.05` | [0, 5] | >= 0 | rule 2: a commanded speed at or below this is zero (m/s) |
| `stall.max_avoid_hold_s` | `120.0` | [0, 3600] | > 0 | rule 3 cap (s) |
| `stall.at_goal_timeout_s` | `30.0` | [0, 3600] | > 0 | at-goal pause cap (s) |
| `stall.restart_gap_s` | `2.0` | [0, 600] | > 0 | a longer gap between cycles restarts the monitor (s) |

10 m in 30 s is 0.33 m/s of average progress. A field echoboat runs at about
1.8 m/s and the demo surveys at 10 m/s, so both clear it by far. Keep
`stall.restart_gap_s` above the control period (5 Hz is 0.2 s) and below the
behavior tree's retry Wait (5 s).

### What a boat sees

- A boat that overshoots the end of a path, outside the goal tolerance, turns
  back to the final pose at the reduced past-end speed (see End of the path),
  and the goal ends when the goal checker accepts it. For a survey line the
  end-gate goal checker (below) usually makes the overshoot a completed line
  at once.
- A boat that turns back too slowly to close on the final pose within
  `stall.progress_window_s` of its last progress (a turn far wider than the
  goal tolerance, or a current stronger than the past-end speed) is aborted
  by rule 1, then the tree's Wait and retry. Each retry starts past the end
  again and steers back again.
- With `past_end_speed_factor` 0, an overshoot outside the goal tolerance sits
  on a zero command and loses about `stall.zero_command_timeout_s` plus
  `failure_tolerance` per attempt; with the stock goal checker the line ends up
  failed after the first attempt and 3 retries (35-40 s), and the next line
  starts.
- A boat that cannot make headway (pinned by current or wind, or blocked)
  aborts after `stall.progress_window_s`.

## EndGateGoalChecker

MOOS "slip radius" style arrival for the end of a straight survey line. The
goal is reached when the boat is

- within `xy_goal_tolerance` of the goal pose, or
- on or past the gate, the line through the goal pose perpendicular to the
  goal pose's yaw, and within `corridor_half_width` of the line's extension.

A boat past the gate but farther than `corridor_half_width` from the line is
not done (it is too far off the line for the end to count); the follower then
steers it back to the line's final pose (see End of the path), and the goal
ends when it comes within `corridor_half_width` of the line while still on or
past the gate, or within `xy_goal_tolerance` of the goal pose. If it does not
close on the final pose, the stall monitor ends the goal. A goal orientation that is not a usable quaternion (all
zero) disables the gate and leaves the radius. The checker is stateless, and
`getTolerances()` reports `xy_goal_tolerance`.

The `nav2_core::GoalChecker` interface sees only the query pose, the goal pose
and the velocity, never the path. So, by design:

- **The goal pose's orientation must point along the line at its end.**
  `mission_manager` sets it for CAMP TrackLines (`camp_interface.alignPoses`:
  the last pose takes the last segment's yaw). The behavior tree passes task
  poses through unchanged (`SetPathFromTask`). A producer that leaves the
  orientation at identity gives an east-pointing gate.
- **Use it for straight (two-pose) lines.** On a multi-leg or closed pattern
  (racetrack, expanding box) an earlier leg can pass through the corridor
  beyond the gate and end the line early.

| Parameter | Default | Range | Meaning |
|---|---|---|---|
| `<checker id>.corridor_half_width` | `20.0` | [0, 1000] | gate half-width (m); 0 disables the gate |
| `<checker id>.xy_goal_tolerance` | `5.0` | [0, 1000] | radius also accepted as reached (m); 0 disables it |

Both are live and validated (finite, >= 0); an integer YAML value is coerced;
a non-numeric startup value is warned and replaced by the default.

### Selecting it for survey lines only

The FollowPath nodes in `marine_nav_bt_task_navigator/behavior_trees/run_tasks.xml`
take their goal checker id from the navigator's parameters (see that package's
README): `survey_line_goal_checker_id` for survey lines, and
`transit_goal_checker_id` for transits and gotos. Both default to empty, which
keeps the controller_server's only goal checker, so a configuration that lists
one goal checker is unchanged.

With two goal checkers loaded, the controller_server rejects an empty id
(nav2 jazzy aborts the FollowPath goal: "Terminating action, invalid goal
checker"), so set both ids:

```yaml
bt_task_navigator:
  ros__parameters:
    navigators: ["run_tasks"]
    run_tasks:
      plugin: "marine_nav_bt_task_navigator::TaskNavigator"
      transit_goal_checker_id: "general_goal_checker"
      survey_line_goal_checker_id: "end_gate_goal_checker"

controller_server:
  ros__parameters:
    goal_checker_plugins: ["general_goal_checker", "end_gate_goal_checker"]
    general_goal_checker:
      plugin: "nav2_controller::SimpleGoalChecker"
      stateful: True
      xy_goal_tolerance: 4.5
      yaw_goal_tolerance: 5.0
    end_gate_goal_checker:
      plugin: "marine_nav_crabbing_path_follower::EndGateGoalChecker"
      corridor_half_width: 20.0
      xy_goal_tolerance: 5.0
```

The navigator's id strings must match `goal_checker_plugins` exactly: an
unknown id aborts every FollowPath that uses it.

## Tests

`colcon test --packages-select marine_nav_crabbing_path_follower`:
`test_stall_monitor` (the monitor's rules), `test_end_gate` (gate geometry and
the checker's parameters), `test_crabbing_control` (the marine_control
wiring, plus the real follower on a bare node: the 2026-10-22 scenario with
past-end steering off and on, the done latch, the avoiding pause, and the
stall parameters), and `test_past_end` (the past-end steering law; the real
follower one cycle at a time on the lead-in overshoot geometry, the speed
limit and stamped speeds, and the parameters; and the follower closed around
a kinematic boat at 10 m/s and 2 m/s, which converges into a 10 m radius
without a zero command, plus an orbit and a boat that cannot turn back, both
ended by stall rule 1), alongside the geometry tests.
`marine_nav_avoidance_controller`'s `test_wraps_crabbing_follower` runs the
past-end cases under the avoidance decorator.
