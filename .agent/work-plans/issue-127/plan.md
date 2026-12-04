# Plan: #127 jazzy backport of rolling PR #129 (part 2)

Kept short at the owner's request. Branch feature/issue-127 at 849f208 (origin/jazzy).

## Approach
Cherry-pick the 36 code commits of rolling PR #129 with `-x`, in pickerel's order (list in the Issue Review entry). No new code, no conflict resolution expected (scratch run applied all 36 cleanly). PR records are excluded.

## Steps
1. Picks, in order, on feature/issue-127.
2. Build: `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to marine_nav_behavior_tree marine_nav_behaviors marine_nav_bt_task_navigator marine_nav_avoidance_controller marine_nav_crabbing_path_follower marine_nav_ca_safety`
3. Test: `./test.sh --parallel-workers 2 --packages-select marine_nav_behavior_tree marine_nav_behaviors marine_nav_bt_task_navigator marine_nav_avoidance_controller marine_nav_crabbing_path_follower marine_nav_ca_safety`; record counts. Expect the rolling-only paths (nav2_ros_common branches, preempt test) to be skipped or no-op on Jazzy.
4. Rebuild the RunTasks users locally if practical: `mission_manager` and `marine_autonomy_integration_tests` (layer core, unh_marine_autonomy); the action type hash changes.
5. PR to jazzy, decision summary: approach = cherry-picks of existing commits, no new code; rebuild-together list (mission_manager, marine_autonomy_integration_tests mock navigator, plus boats); 4e37717 behavior change (integers above band refused on Jazzy; no platform yaml sets these); new deps (all resolve).

## Out of scope
Rolling side of #127 (pickerel session). No push or merge by this phase.
