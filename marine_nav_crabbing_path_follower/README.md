# marine_nav_crabbing_path_follower

Nav2 plugins for marine path following:

| Plugin type | Base class | What it does |
|---|---|---|
| `marine_nav_crabbing_path_follower::CrabbingPathFollower` | `nav2_core::Controller` | Follows a path while crabbing into wind and current; detects stalls and steers back past the end of the path (below, both off by default) |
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
tolerance), the follower by default commands zero, every cycle, until
something else ends the goal (below). That is the behaviour from before the
2026-10-22 field work, and it stays the default until design issue #122 (who
decides a line is finished) is decided.

The field work added past-end steering, off by default
(`past_end_speed_factor` 0). Switched on, the follower steers back to the
path's final pose and keeps driving there until the goal checker succeeds,
the way nav2's pure-pursuit controllers clamp their look-ahead to the final
pose. It was written for the 2026-10-22 demo, where the follower commanded
zero there and the stall monitor's rule 2 aborted the goal 5 s later; that
failed survey lines whose lead-in transit overshot its end in the U-turn
onto the line (10 m/s, a 35 m hull, the next line 60 m to the side). To turn
it on at the field value, set it in the controller_server's parameters
(`FollowPath` is the plugin name):

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      past_end_speed_factor: 0.5
```

or live: `ros2 param set /controller_server FollowPath.past_end_speed_factor 0.5`.

Either way the scan is not a latch: every cycle re-checks the last segment,
and a boat that comes back alongside the path (it projects onto the last
segment again) follows the path normally on that cycle.

### What ends the goal past the end

With `past_end_speed_factor` 0 (the default) the command is zero, and:

- With `stall.enabled` false (the default), the follower never ends the
  goal. In still water the controller_server's progress checker does: ben's
  `SimpleProgressChecker` (0.5 m in 10 s) throws `FailedToMakeProgress` and
  the goal is aborted with `FAILED_TO_MAKE_PROGRESS` (105). When a current or
  wind keeps moving the boat by more than that, the boat sits on the zero
  command until the goal checker or a re-plan ends the goal (the 2026-10-22
  case).
- With `stall.enabled` true, a zero command with the goal not reached is what
  the stall monitor's rule 2 turns into an abort.

With past-end steering on the command is not zero, and:

- The goal ends when the goal checker accepts the boat (the general goal
  checker's xy tolerance, or the end gate below for survey lines).
- With `stall.enabled` true, a boat that circles or wanders without closing
  on the final pose is ended by rule 1: past the end the distance to go is
  the straight distance to the final pose, which an approach shrinks and an
  orbit does not. Rule 2 does not fire past the end while the command stays
  above `stall.min_command_speed` (0.05 m/s); at the field values the floor
  (0.25 of the path speed) is above it for any path speed above 0.2 m/s.
- With `stall.enabled` false, only the goal checker or a re-plan ends a boat
  that keeps moving without closing on the final pose: an orbit, or a
  current stronger than the past-end speed holding it off. The progress
  checker measures displacement only: `SimpleProgressChecker` restarts its
  timer whenever the boat is more than `required_movement_radius` from where
  it last restarted (0.5 m on ben), which a boat on a circle of radius above
  0.25 m always reaches within the 10 s allowance. An echoboat's floor-speed
  turning circle (0.3-0.45 m radius, below) is close to that limit.

### Steering (past_end_speed_factor above 0)

`path_geometry.hpp`, `pastEndSteering`:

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
  poses are stamped. As on the path, a stamped last segment's trajectory
  speed overrides both the speed limit and `avoid_speed`, and a zero-length
  stamped last segment gives 0 m/s (with `stall.enabled`, rule 2 then ends the
  goal). Pointing at the final pose the boat runs at
  `past_end_speed_factor` of it; with the final pose abeam or behind it slows
  to the floor, which shrinks its turning circle (speed / yaw rate) so it can
  turn back onto a point it has overshot. The turn-speed regulators,
  look-ahead and crab-angle division do not apply.

### Logs

While the boat is past the end the follower logs one INFO line, at most every
10 s per follower instance: the segment cursor, the boat's position and its
distance to the final pose, then

- with steering off: "commanding zero until the goal checker, a re-plan or
  (with stall.enabled) the stall monitor ends the goal";
- with steering on: its heading error to the final pose, and "steering back
  to it at <speed> m/s (path speed <speed> m/s)".

When the boat comes back alongside the path the follower logs "back alongside
segment <n> of <m>; following the path", at most every 5 s per follower
instance. With the defaults, a boat sitting past the end logs the first line
every 10 s, and the "back alongside" line, new with the field work, appears
when it drifts back alongside the path.

### Parameters

Under `<plugin name>.`, in the follower's live tunable family: declared with a
`FloatingPointRange` descriptor (a startup `<name>_range` override, like the
other tunables', may narrow it but not raise its ceiling above 1; for
`past_end_speed_factor` it may narrow the ceiling, but its floor must stay 0,
so the factor can always be set to 0: a floor above 0 is logged as an ERROR
and the default [0, 1] used), validated
by the parameter callback, live (`ros2 param set`), and on the marine_control
panel (group `speed`).

- At startup, a value outside [0, 1] fails at declare, and the
  controller_server's configure fails. So does an integer value (`0` or `1`
  rather than `0.0` or `1.0`): unlike the stall parameters, these are
  declared without dynamic typing. A value inside the range that the
  Validation column rejects (`past_end_min_speed_factor` 0) is warned and the
  default kept.
- Live, rclcpp rejects a value outside the range or of another type, and the
  parameter callback rejects what the Validation column does.

| Parameter | Default | Range | Validation | Meaning |
|---|---|---|---|---|
| `past_end_speed_factor` | `0.0` (field value `0.5`) | [0, 1] | >= 0, <= 1 | fraction of the path speed when pointing at the final pose; `0`, the default until #122 is decided, switches past-end steering off (the zero command) |
| `past_end_min_speed_factor` | `0.25` | [0, 1] | > 0, <= 1 | fraction of the path speed with the final pose abeam or behind (capped at `past_end_speed_factor`, so it does nothing while that is 0) |

When switched on at the field values the factors scale with the boat's speed:

| Boat | Path speed | Pointing at the end | Turning back | Turning circle at the floor |
|---|---|---|---|---|
| demo hull (35 m, `max_yaw_rate` 0.52 rad/s) | 10 m/s | 5 m/s | 2.5 m/s | 4.8 m radius |
| echoboat (velocity_smoother yaw limit 1.0-1.5 rad/s) | 1.8 m/s | 0.9 m/s | 0.45 m/s | 0.3-0.45 m radius |

Both turning circles are well inside the 10 m (demo) and 4.5 m (echoboat) goal
tolerances, so an overshoot converges instead of orbiting (the closed-loop
cases in `test_past_end`, at 10 m/s and 2 m/s).

## Stall detection

The 2026-10-22 demo had every boat sitting on a running FollowPath goal with a
zero `cmd_vel` for 5+ minutes while the current drifted them at 1-4 m/s. The
goal checker was not satisfied, and nav2's `SimpleProgressChecker` measures
displacement, which the current supplied, so nothing aborted. A progress
checker only sees the pose; the follower knows the path and what it is
commanding, so the check lives there (`StallMonitor`,
`include/marine_nav_crabbing_path_follower/stall_monitor.hpp`).

Stall detection is **off by default** (`stall.enabled` false) and stays off
until design issue #122 (who decides a line is finished) is decided. With it
off the monitor is held clear and nothing below applies. To turn it on, set it
in the controller_server's parameters (`FollowPath` is the plugin name):

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      stall:
        enabled: true
```

or live: `ros2 param set /controller_server FollowPath.stall.enabled true`.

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
  restart gap. On Nav2 Jazzy the first throw already ends the goal (below), so
  the latch is seen only by a same-goal retry that starts within
  `stall.restart_gap_s` (the behavior tree's 5 s Wait is longer than the
  default gap).

### What the behavior tree sees

The controller_server aborts the FollowPath action at the first verdict with
`FAILED_TO_MAKE_PROGRESS` (105), whatever its `failure_tolerance` is. On Nav2
Jazzy (`nav2_controller` 1.3.14, `controller_server.cpp`) `failure_tolerance`
applies to `NoValidControl` only; a `FailedToMakeProgress` from the controller
ends the goal at once, with the verdict's text as one ERROR line. A trip of
the controller_server's own progress checker gives the same result code.

In `run_tasks.xml` the SurveyLine `RecoveryNode` treats any FollowPath failure
alike: Wait 5 s, retry, up to 3 retries, then the line is recorded failed
(`SetTaskFailed`) and the mission moves on. The 5 s Wait is longer than the
default `stall.restart_gap_s`, so each retry starts with a clean monitor.

### Parameters

All under `<plugin name>.` (for example `FollowPath.stall.enabled`). The
numbers are declared with dynamic typing, so an integer YAML value is accepted
and coerced, and on Jazzy also with a `FloatingPointRange` descriptor (the
Range column). rclcpp after Jazzy refuses any non-double value of a parameter
with such a range, so on Rolling the descriptor has none and the follower
checks the Range itself. They are live (`ros2 param set`) and not on the
marine_control panel.

- At startup, on Jazzy a double outside the Range fails at declare, and the
  controller_server's configure fails. A value above the Range (an integer on
  Jazzy, any number on Rolling), a value the Validation column rejects (for
  example 0 where > 0 is needed), a NaN or a non-numeric value is warned and
  the default kept.
- Live, a value outside the Range (rejected by rclcpp for a double on Jazzy)
  and what the Validation column rejects are refused by the follower's
  parameter callback.
- `stall.enabled` is declared as a bool: any other type fails at declare (the
  controller_server's configure fails) or is rejected live.

| Parameter | Default | Range | Validation | Meaning |
|---|---|---|---|---|
| `stall.enabled` | `false` | bool | bool | master switch (false clears the monitor) |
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

With `stall.enabled` true:

- With `past_end_speed_factor` 0 (the default), a boat that overshoots a
  line end, outside the goal tolerance, loses about
  `stall.zero_command_timeout_s`, then the tree's Wait and retry. Each retry
  starts past the end again, so with the stock goal checker the line ends up
  failed after the first attempt and 3 retries, about 4 x 5 s of zero command
  plus 3 x 5 s of Wait (35-40 s), and the next line starts. The end-gate goal
  checker (below) makes such an overshoot a completed line instead.
- With past-end steering on, the same boat turns back to the final pose at
  the reduced past-end speed (see "End of the path"), and the goal ends when
  the goal checker accepts it. For a survey line the end-gate goal checker
  (below) usually makes the overshoot a completed line at once.
- With steering on, a boat that turns back too slowly to close on the final
  pose within `stall.progress_window_s` of its last progress (a turn far
  wider than the goal tolerance, or a current stronger than the past-end
  speed) is aborted by rule 1, then the tree's Wait and retry. Each retry
  starts past the end again and steers back again.
- A boat that cannot make headway (pinned by current or wind, or blocked)
  aborts after `stall.progress_window_s`.

With it false (the default), the same overshoot is ended as described under
"End of the path". With steering off (the default): in still water by the
progress checker, after each attempt's movement time allowance (10 s on
ben), with the same Wait, retries and failed line; when a current keeps
moving the boat, not until the goal checker or a re-plan ends the goal. With
steering on: by the goal checker once the boat closes on the final pose;
a boat that keeps moving without closing on it runs until a re-plan.

## EndGateGoalChecker

MOOS "slip radius" style arrival for the end of a straight survey line. The
goal is reached when the boat is

- within `xy_goal_tolerance` of the goal pose, or
- on or past the gate, the line through the goal pose perpendicular to the
  goal pose's yaw, and within `corridor_half_width` of the line's extension.

A boat past the gate but farther than `corridor_half_width` from the line is
not done (it is too far off the line for the end to count). With past-end
steering on, the follower steers it back to the line's final pose (see "End
of the path"), and the goal ends when it comes within `corridor_half_width`
of the line while still on or past the gate, or within `xy_goal_tolerance`
of the goal pose. With steering off (the default), or when the boat does not
close on the final pose, something else must end that goal: the stall
monitor with `stall.enabled` true, otherwise the progress checker or a
re-plan (see "End of the path"). A goal orientation that is not a usable
quaternion (all zero) disables the gate and leaves the radius. The checker
is stateless, and `getTolerances()` reports `xy_goal_tolerance`.

The `nav2_core::GoalChecker` interface sees only the query pose, the goal pose
and the velocity, never the path (after Jazzy it also gets the controller
server's transformed, pruned plan, which the checker does not use). So, by
design:

- **The goal pose's orientation must point along the line at its end.**
  `mission_manager` sets it for CAMP TrackLines (`camp_interface.alignPoses`:
  the last pose takes the last segment's yaw). The behavior tree passes task
  poses through unchanged (`SetPathFromTask`). A producer that leaves the
  orientation at identity gives an east-pointing gate: the boat counts as
  past it whenever it is at or east of the north-south line through the end
  (`end_gate.hpp`, `evaluateEndGate`). A line heading anywhere from due north
  through west to due south then ends early, because the boat is at or east
  of the end the whole way. On a line close to due west (its start within
  `corridor_half_width` north or south of the end) the boat starts inside the
  corridor, so the line counts as reached at once. On any other such line
  (its start more than `corridor_half_width` north or south of the end, due
  north and due south included) it counts as reached once the boat comes
  within `corridor_half_width` of the east-west line through the end, at
  least `corridor_half_width` short of the end: `corridor_half_width /
  |sin(a)|` along the line, where `a` is the angle between the line and the
  map's x axis (east), so exactly `corridor_half_width` on a line parallel to
  y (due north or due south; there while the boat is at or east of the line).
  If `xy_goal_tolerance` is above zero and larger than that distance, the
  goal ends earlier, as soon as the boat is within that radius of the end.
- **Use it only where every survey line is straight (two-pose).** On a
  multi-leg or closed pattern (racetrack, expanding box) an earlier leg can
  pass through the corridor beyond the gate and end the line early. The
  choice cannot be made per line: `survey_line_goal_checker_id` is a
  navigator parameter and applies to every `SurveyLine` the tree runs (every
  `survey_line` task, on its own, in a `survey_line_set` or as a
  `survey_area` sub-task, sonar coverage lines included), multi-pose
  TrackLines too.

| Parameter | Default | Range | Meaning |
|---|---|---|---|
| `<checker id>.corridor_half_width` | `20.0` | [0, 1000] | gate half-width (m); 0 disables the gate |
| `<checker id>.xy_goal_tolerance` | `5.0` | [0, 1000] | radius also accepted as reached (m); 0 disables it |

Both are declared with dynamic typing, so an integer YAML value is accepted
and coerced, and on Jazzy also with a [0, 1000] `FloatingPointRange`
descriptor (rclcpp after Jazzy refuses any non-double value of a parameter
with such a range, so on Rolling the descriptor has none).

- At startup, on Jazzy a double outside [0, 1000] fails at declare, and the
  controller_server's configure fails. Any other value outside [0, 1000], a
  NaN or a non-numeric value is warned and the default used.
- Live, the checker's parameter callback rejects a value that is not a finite
  number in [0, 1000] (rclcpp already rejects a double outside it on Jazzy).

### Selecting it for survey lines only

The FollowPath nodes in `marine_nav_bt_task_navigator/behavior_trees/run_tasks.xml`
take their goal checker id from the navigator's parameters (see that package's
README): `survey_line_goal_checker_id` for survey lines, and
`transit_goal_checker_id` for everything that runs `NavigateThroughWaypoints`
(the lead-in to a survey line, gotos and a hover's approach to its location).
Both default to empty, which
keeps the controller_server's only goal checker, so a configuration that lists
one goal checker is unchanged.

With two goal checkers loaded, the controller_server rejects an empty id. On
Nav2 Jazzy:

- on a new goal it logs the ERROR "FollowPath called with goal_checker name
  ... which does not exist" and aborts the goal with `UNKNOWN` (100). This is
  the normal case for a survey line: the transit FollowPath is the last child
  of its `PipelineSequence`, so its goal has succeeded before `SurveyLine`
  sends one, and a FollowPath the tree halts cancels its goal first;
- on a goal that preempts a running one (the exception: a goal that reaches
  the controller_server while another FollowPath goal is still running) it
  logs the same ERROR, then the INFO "Terminating action, invalid goal
  checker ... requested.", and aborts the new goal with error code 0
  (`NONE`). The controller_server does not stop there: the rejection returns
  before the new path reaches the controller, so its control loop keeps
  following the previous goal's path, whichever FollowPath sent it, with the
  previous goal checker and no goal handle. That holds while both goals name
  the same controller, as both FollowPaths in `run_tasks.xml` do
  (`{selected_controller}`, unless the `controller_selector` topic changed it
  in between): the controller_server switches to the new goal's controller
  before it checks the goal checker id, so a goal naming another controller
  leaves that controller driving on whatever path it last received. That
  lasts until the boat reaches that path's end, the loop otherwise ends (the
  progress checker trips, for example), or a goal with a valid id preempts
  it. A cancel does not end it:
  with no goal handle the loop's cancel check always answers no
  (`is_cancel_requested` in Nav2's `SimpleActionServer`), and the aborted
  goals are no longer cancelable, so `CancelFollowPath`, including the
  operator hard stop in the tree's `CancelAllNavigation`, does not stop the
  boat. Meanwhile each cycle logs the ERRORs "Checking for cancel but current
  goal is not available" and "Trying to publish feedback when the current
  goal handle is not active". A retry of the
  FollowPath in that time is another preempt and is rejected the same way.

So set both ids:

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
wiring, plus the real follower on a bare node: stall detection and past-end
steering off by default, with the exact zero command past the end; the
2026-10-22 scenario with past-end steering off and on; the re-engagement past
the end (`FollowerDoneTest`); the avoiding pause; and the stall parameters),
and `test_past_end` (with `past_end_speed_factor` 0.5 and `stall.enabled`
set: the past-end steering law; the real follower one cycle at a time on the
lead-in overshoot geometry, the speed limit and stamped speeds, and the
parameters; and the follower closed around a kinematic boat at 10 m/s and
2 m/s, which converges into a 10 m radius without a zero command, plus an
orbit and a boat that cannot turn back, both ended by stall rule 1),
alongside the geometry tests. `marine_nav_avoidance_controller`'s
`test_wraps_crabbing_follower` runs the past-end cases under the avoidance
decorator, with `past_end_speed_factor` 0.5 set.
