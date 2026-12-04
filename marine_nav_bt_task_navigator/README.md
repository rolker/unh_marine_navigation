# marine_nav_bt_task_navigator

`marine_nav_bt_task_navigator::TaskNavigator` (`nav2_core::NavigatorBase`)
runs the `RunTasks` action by ticking a behavior tree, by default
`behavior_trees/run_tasks.xml`.

## Parameters

The tree is chosen by `default_task_navigator_bt_xml`, a parameter of the
bt_navigator node itself (not under `run_tasks.`); it defaults to the
package's `behavior_trees/run_tasks.xml`.

The navigator's own parameters are all under `run_tasks.`:
`TaskNavigator::getName()` returns the fixed name `run_tasks`, whatever id the
bt_navigator's `navigators` list gives it.

| Parameter | Default | Blackboard key | Meaning |
|---|---|---|---|
| `task_list_blackboard_id` | `task_list` | | blackboard key of the task list |
| `active_task_blackboard_id` | `active_task_id` | | blackboard key of the active task id |
| `debug` | `false` | | log the tree to the console |
| `default_deceleration` | `-0.45` | `default_deceleration` | stopping deceleration for the Hover stop point (m/s^2, < 0) |
| `transit_goal_checker_id` | `""` | `transit_goal_checker_id` | goal checker for `NavigateThroughWaypoints`: the lead-in to a survey line, gotos and a hover's approach |
| `survey_line_goal_checker_id` | `""` | `survey_line_goal_checker_id` | goal checker for every survey line (`SurveyLine`), whatever task it comes from |

The goal checker ids are read once, at configure. They take effect only in a
tree that carries the two ports (`run_tasks.xml` does); a tree selected through
`default_task_navigator_bt_xml` that passes its own `goal_checker_id` ignores
them.

## Goal checker selection

`run_tasks.xml` passes `{transit_goal_checker_id}` and
`{survey_line_goal_checker_id}` as the FollowPath `goal_checker_id`. An empty
id (the default, and what the tree passed before) makes the controller_server
use its only goal checker, so a configuration with a single entry in
`goal_checker_plugins` is unchanged.

With two or more goal checkers the controller_server rejects an empty id and
aborts the FollowPath goal, and the same happens for an id it does not know.
On Nav2 Jazzy a new goal is aborted with `UNKNOWN` (100) after the ERROR
"FollowPath called with goal_checker name ... which does not exist". That is
the normal case for a survey line: the transit FollowPath is the last child of
its `PipelineSequence`, so its goal has succeeded before `SurveyLine` sends
one, and a FollowPath the tree halts cancels its goal first. The exception is
a goal that preempts a running one: it gets the same ERROR, then the INFO
"Terminating action, invalid goal checker ... requested.", and is aborted with
error code 0 (`NONE`); the controller_server then keeps following the previous
goal's path, whichever FollowPath sent it, as long as both goals name the same
controller (both FollowPaths pass `{selected_controller}`; the
controller_server switches to the new goal's controller before it checks the
goal checker id), with no goal handle until that path ends, the loop
otherwise ends, or a valid goal preempts it, so the boat does not stop at the
rejection. A cancel does not end that state: with no goal
handle the controller_server's cancel check always answers no, so
`CancelFollowPath`, including the operator hard stop in `CancelAllNavigation`,
does not stop the boat. So set BOTH ids,
spelled exactly as in `goal_checker_plugins`; the navigator warns at configure
when only one is set. The usual pairing is the end-gate checker for survey
lines and the general `SimpleGoalChecker` for transits; see the
`marine_nav_crabbing_path_follower` README for an example configuration.
