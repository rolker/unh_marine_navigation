# marine_nav_bt_task_navigator

`marine_nav_bt_task_navigator::TaskNavigator` (`nav2_core::NavigatorBase`)
runs the `RunTasks` action by ticking a behavior tree, by default
`behavior_trees/run_tasks.xml`.

## Parameters

Under the navigator's plugin name (for example `run_tasks.`, as listed in the
bt_navigator's `navigators`):

| Parameter | Default | Blackboard key | Meaning |
|---|---|---|---|
| `task_list_blackboard_id` | `task_list` | | blackboard key of the task list |
| `active_task_blackboard_id` | `active_task_id` | | blackboard key of the active task id |
| `debug` | `false` | | log the tree to the console |
| `default_deceleration` | `-0.45` | `default_deceleration` | stopping deceleration for the Hover stop point (m/s^2, < 0) |
| `transit_goal_checker_id` | `""` | `transit_goal_checker_id` | goal checker for transits and gotos (`NavigateThroughWaypoints`) |
| `survey_line_goal_checker_id` | `""` | `survey_line_goal_checker_id` | goal checker for survey lines (`SurveyLine`) |

The goal checker ids are read once, at configure.

## Goal checker selection

`run_tasks.xml` passes `{transit_goal_checker_id}` and
`{survey_line_goal_checker_id}` as the FollowPath `goal_checker_id`. An empty
id (the default, and what the tree passed before) makes the controller_server
use its only goal checker, so a configuration with a single entry in
`goal_checker_plugins` is unchanged.

With two or more goal checkers the controller_server rejects an empty id and
aborts the FollowPath goal (nav2 jazzy: "Terminating action, invalid goal
checker"), and the same happens for an id it does not know. So set BOTH ids,
spelled exactly as in `goal_checker_plugins`; the navigator warns at configure
when only one is set. The usual pairing is the end-gate checker for survey
lines and the general `SimpleGoalChecker` for transits; see the
`marine_nav_crabbing_path_follower` README for an example configuration.
