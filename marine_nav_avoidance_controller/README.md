# marine_nav_avoidance_controller

`marine_nav_avoidance_controller::AvoidanceController` (`nav2_core::Controller`)
is a decorator: it reshapes the followed path around obstacles in the
controller_server's own costmap, then delegates to an inner ("primary")
controller, typically
`marine_nav_crabbing_path_follower::CrabbingPathFollower`. Its parameters are
listed in `include/marine_nav_avoidance_controller/avoidance_controller.h`.

## Avoidance state for the primary

A primary that implements `marine_nav_utilities::AvoidanceStateSink`
(`marine_nav_utilities/avoidance_state_sink.hpp`) is told whether the decorator
is deviating from the nominal line:

- once per control cycle, from `computeVelocityCommands`, before that cycle's
  call to the primary's `computeVelocityCommands`, with the cycle's deviation
  state (true while the cycle's path is a reshaped one);
- `false` on `deactivate()`.

The decorator finds the interface with a `dynamic_cast` on its primary when it
configures (it logs whether the primary implements it), so
`nav2_core::Controller` is unchanged and a primary that does not implement it
works as before.

`CrabbingPathFollower` implements it. With the follower's `stall.enabled` true,
its stall monitor pauses its no-progress and zero-command rules while the
decorator deviates, up to `stall.max_avoid_hold_s`. With `stall.enabled` false
(the default) the follower only stores the flag and nothing changes (see the
follower's README).

## Tests

`test_avoidance_control`: the marine_control wiring, and the flag
propagation (one call per cycle, seen by the primary before it computes,
cleared on deactivate; a primary without the interface still works).

`test_wraps_crabbing_follower`: the decorator wrapping the real
`CrabbingPathFollower`, loaded through pluginlib from `primary_controller` as
the controller_server does, past the end of the path, with the per-cycle
re-issue of either the nominal path or a dense 2 m station reshape. Past-end
steering is off by default (`past_end_speed_factor` 0, the zero command past
the end; see the follower's README); the test sets the field value, 0.5.
With it set, the follower keeps steering back to the final pose under every
re-issue (and converges, closed around a kinematic boat at 10 m/s), and
follows the line again once the boat is back alongside.
`marine_nav_crabbing_path_follower` is a test-only dependency.
