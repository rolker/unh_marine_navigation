# Plan: Build on ROS 2 Rolling, second slice: the six Nav2 packages

## Issue

https://github.com/rolker/unh_marine_navigation/issues/127 (part of rolker/unh_marine_autonomy#415)

## Context

`origin/rolling` = `46b666f`; `origin/jazzy` = `849f208` (part 5), 196 commits ahead.
`git merge-tree --write-tree origin/rolling origin/jazzy` is clean. Of the merge's diff, about 2500 lines
are records (`issue-117/progress.md`), `ci.yml` and #113's backports (same content as on `rolling`);
about 5500 lines are field-import code in the six packages, never built on Rolling.

Known causes at Nav2 `9113449e` (underlay) — the issue's "known so far" plus the Issue Review's findings:

| Cause | Where (on `origin/jazzy`) |
|---|---|
| 1 `ament_target_dependencies` | 29 calls: behavior_tree 12, crabbing 10, avoidance 3, behaviors 2, ca_safety 2 |
| 2 tf2 `.h` headers | `bt_types.cpp`, `predict_stopping_pose.cpp`, `test_wraps_crabbing_follower.cpp`, `test_past_end.cpp`, avoidance sources (build lists the rest) |
| 13 `nav2_util/node_utils.hpp` → `nav2_ros_common/node_utils.hpp`, `nav2_util::declare_parameter_if_not_declared` → `nav2::` | hover.cpp, task_navigator.cpp, avoidance_controller.cpp, crabbing_path_follower.cpp, end_gate_goal_checker.cpp |
| N1 plugin parent type `rclcpp_lifecycle::LifecycleNode::WeakPtr` → `nav2::LifecycleNode::WeakPtr` | `Controller::configure` (crabbing, avoidance), `GoalChecker::initialize` (end_gate), `NavigatorBase::configure` + `getDefaultBTFilepath` (task navigator), `declareCrabbingStallParams`, Hover, and every test that makes the node |
| N2 BT blackboard `"node"` is `nav2::LifecycleNode::SharedPtr` on Rolling (`bt_action_server_impl.hpp:186`), `rclcpp::Node::SharedPtr` on Jazzy | `predict_stopping_pose.cpp:86`, `set_controller_speed.cpp:79,132`, `set_task_done.cpp:39`, `set_task_failed.cpp:57`, and the tests that `bb->set("node", …)`. **Compiles, then throws at tick** (blackboard any-cast): only the sim or a test with the Rolling type finds it |

Correction to the Issue Review: `nav2::TransformBuffer` is `using TransformBuffer = tf2_ros::Buffer`
(`tf2_factories.hpp:37`), so `std::shared_ptr<tf2_ros::Buffer>` already matches; no change for it here
(#449 changes it later). `nav2::Publisher<T>` is `rclcpp_lifecycle::LifecyclePublisher<T>`, so publisher
members need no change. `nav2_util::getCurrentPose`, `OdomSmoother`, `split` are unchanged.

## Approach

**Split into two PRs** (recommended): the merge is large and already reviewed piecewise on `jazzy`;
keeping it alone keeps the fixes reviewable and backportable by cherry-pick.

**PR 1 — merge only** (this branch, `feature/issue-127`): the plan commit, then
`git merge --no-ff origin/jazzy` as one commit with no edits. Check before publishing: the three
Nav2-free packages still build and test on Rolling (the Rolling CI job's set), since the merge adds
`avoidance_state_sink.hpp` to `marine_nav_utilities`. The six stay unbuildable on Rolling, as they are
now. Merged with `--no-wait` per the port rule; CI state noted in `port-handoff.md`.

**PR 2 — fixes** (`feature/issue-127-fixes`, from PR 1's head), one fix per commit, each naming its
cause; all backportable (B) except the records:

1. **Shim (B)** — one header, `marine_nav_utilities/include/marine_nav_utilities/nav2_compat.hpp`,
   header-only, selected by `__has_include("nav2_ros_common/lifecycle_node.hpp")` (the form
   `ais_layer`, `bathymetry_layer`, `s57_layer` and `manda_coverage/action_server.h` use, there per file).
   It defines, in `marine_nav_utilities::nav2_compat`: `PluginNode` (`nav2::LifecycleNode` /
   `rclcpp_lifecycle::LifecycleNode`), `BtNode` (`nav2::LifecycleNode` / `rclcpp::Node`), and brings in
   `declare_parameter_if_not_declared` from `nav2` / `nav2_util` with the matching `node_utils.hpp`.
   It includes Nav2 headers only via `__has_include`, so `marine_nav_utilities` itself gains no Nav2
   dependency and its own build (Rolling CI) never compiles it. #449 then edits one file.
2. **Cause 1 (B)** — delete the 29 `ament_target_dependencies` calls, linking the same packages'
   targets (as #113 did); link `nav2_ros_common` only if the build shows it is not transitive
   (`find_package(... QUIET)` + conditional link, as the s57 harness does).
3. **Cause 2 (B)** — `.h` → `.hpp` for the tf2 headers the build reports.
4. **Cause 13 (B)** — node_utils include and namespace via the shim, in the five files above.
5. **N1 (B)** — plugin signatures and the tests' node construction to `nav2_compat::PluginNode`;
   `package.xml`: `marine_nav_behaviors` and `marine_nav_bt_task_navigator` gain
   `<depend>marine_nav_utilities</depend>` (they use the shim; the others already depend on it).
6. **N2 (B)** — the five BT blackboard reads and the tests' `bb->set("node", …)` to
   `nav2_compat::BtNode::SharedPtr`.
7. **Causes 9, 11 and whatever else the build turns up (B)** — one commit per cause.
8. **Tests of the entry points on Rolling types** — existing tests already call them
   (`test_wraps_crabbing_follower` → `configure`, `test_task_navigator_params` → `on_configure`,
   `test_end_gate`, `test_hover_visualization`); after 5 they run on `nav2::LifecycleNode`. Add, only
   where none exists: a `GoalChecker::initialize` test for `end_gate_goal_checker` asserting a
   parameter set by override is read (the moved declare helper), and a BT test that ticks one
   blackboard-reading node with a `BtNode` set as `"node"` (guards N2).
9. **Records** — progress entries; not backported.

Hand checks (CI cannot build these, owner's rule), logs pasted into PR 2 and its progress entry:
- Build/test on Rolling: `source /opt/ros/rolling/setup.bash`, then
  `/home/roland/project11/rolling/{underlay,core}/install/setup.bash` by hand, then in the package
  worktree `colcon build --parallel-workers 8 --packages-up-to <six> --allow-overriding <nine>
  --cmake-args -DBUILD_TESTING=ON` (or `./build.sh`), `colcon test --packages-select <six>
  --ctest-args -LE linter`, `colcon test-result --verbose`; linters run once separately.
- Ben sim acceptance: the layer chain plus this worktree's `install/local_setup.bash`, then
  `ros2 launch marine_simulation simulator_launch.py` until `lifecycle_manager_navigation` reports
  active (ROS_S57_ENC_ROOT is set in `.bashrc`). Ben exercises TaskNavigator, the BT nodes, Hover and
  CrabbingPathFollower (with `SimpleGoalChecker`); avoidance controller, end-gate checker and ca_safety
  are covered by tests only — stated.
- Jazzy: the Jazzy CI job builds all nine on PRs to `rolling`, so it compiles the shim's Jazzy branch;
  the backport, build and tests on Jazzy are deadpool's after merge — stated in the PR.

## Files to Change

| File | Change |
|---|---|
| (PR 1) whole tree | merge of `origin/jazzy` |
| `marine_nav_utilities/include/marine_nav_utilities/nav2_compat.hpp` | new shim |
| six packages' `CMakeLists.txt` | cause 1 |
| sources/tests listed above | causes 2, 13, N1, N2 |
| `marine_nav_behaviors/package.xml`, `marine_nav_bt_task_navigator/package.xml` | `marine_nav_utilities` dep; causes 9/11 as found |
| `marine_nav_crabbing_path_follower/test/`, `marine_nav_behavior_tree/test/` | two new tests (step 8) |

## Prior Art

Taken: the `__has_include` switch of `ais_layer`, `bathymetry_layer`, `s57_layer`, `manda_coverage`;
#113's cause-1 method. Changed: one shared header instead of per file (host direction; #449 edits once).
Rejected: per-package copies (six places to change for #449).

## Serves

The ben simulator on Rolling (rolker/unh_marine_autonomy#415, #418). Project goals/design document: none.

## Design Picture

No change to the design picture.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Only what's needed | Only what Rolling needs; gz4d `angles.hpp` `!*this==o` and other non-Rolling defects to follow-ups unless the build fails on them |
| Changes with a cost | No CI guard for the six; hand logs in PR, two tests guarding N1/N2 |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | Plan Authored entry; build/sim results recorded in progress.md |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| plugin parent type | every test constructing the node | Yes (5) |
| shim in utilities | Rolling CI must not compile it | Yes (header-only, not compiled there) |
| `tf_buffer` type | #449 | No — follow-up, one file |

## Open Questions

- Split into PR 1 (merge) and PR 2 (fixes): recommended; host/owner to confirm.
- Shim in `marine_nav_utilities` (a Nav2-free package carrying a guarded Nav2 header) vs a header in
  `marine_nav_behavior_tree`; the plan takes utilities because three of its five users (avoidance, behavior_tree, crabbing) already depend on it; ca_safety
  uses no Nav2 node type.

## Estimated Scope

Two PRs: merge (1 commit), fixes (~8-12 commits).
