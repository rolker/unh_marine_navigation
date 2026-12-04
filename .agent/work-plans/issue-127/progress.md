---
issue: 127
---

# Issue #127 — Build on ROS 2 Rolling, second slice: the six Nav2 packages

## Issue Review
**Status**: complete
**When**: 2026-12-04 10:06 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #127

### Scope Assessment

**Well-scoped?** Yes, with a Watch. One merge plus six packages is one issue, but `origin/jazzy` is 196 commits ahead of `origin/rolling` (36 files, +7993/-673 at the last count), and the jazzy-side code is much larger than the code #415's causes were found on. It may need more than one PR (merge first, then fixes) so the merge commit stays reviewable.
**Right repo?** Yes. All six packages live here.
**Serves**: the ben simulator on Rolling (the owner's first simulation goal, rolker/unh_marine_autonomy#415, #418). The project has no goals or design document that I read; "none" otherwise.
**Design picture?** No change.
**Dependencies**: #113 (merged) and part 5 (#117, PR #126). The `marine_control` and `marine_ais` ports are done. rolker/unh_marine_autonomy#419 (`mission_manager`) waits on this; #449 (Nav2 TfManager) comes after.

Facts checked:
- `origin/jazzy` contains `849f208` (part 5). `git merge-tree --write-tree origin/rolling origin/jazzy` exits clean (tree 2aa453f7), with no conflicts. The worktree HEAD equals `origin/rolling` (46b666f). Conflicts are therefore not the risk. The risk is that merging brings jazzy-only code that still has the old APIs.
- `ament_target_dependencies` (cause 1): 29 calls in the six packages' CMakeLists on `origin/jazzy` (behavior_tree 12+, behaviors 2, avoidance 2 + test, crabbing 7 + five tests, ca_safety 2). `marine_nav_bt_task_navigator` has none (it links by other means, so check it by build). The three Nav2-free packages are already clean on `rolling`.
- tf2 `.h` headers (cause 2) remain in `origin/jazzy`: `tf2/LinearMath/Quaternion.h`, `Transform.h` and `tf2/utils.h` in avoidance_controller, behavior_tree (`bt_types.cpp`, `predict_stopping_pose.cpp`, test), and the crabbing and avoidance tests. Part 5 added two of them.
- Nav2 against the underlay at 9113449e, all of which the issue's "known so far" does not list:
  - `nav2_util/node_utils.hpp` and `nav2_util::declare_parameter_if_not_declared` are gone. They are now `nav2_ros_common/node_utils.hpp` (cause 13's `__has_include` switch applies). They are used in hover.cpp, task_navigator.cpp, avoidance_controller.cpp and crabbing_path_follower.cpp (about 30 calls). Jazzy has no `nav2_ros_common`, so the include and the namespace need a guarded alias.
  - `nav2_core` plugin signatures now take `nav2::LifecycleNode::WeakPtr` where the code has `rclcpp_lifecycle::LifecycleNode::WeakPtr`: `Controller::configure(parent, name, nav2::TransformBuffer::SharedPtr, costmap)`, `GoalChecker::initialize`, `NavigatorBase::configure(nav2::LifecycleNode::WeakPtr, OdomSmoother)` and `getDefaultBTFilepath`. This hits the crabbing follower, `end_gate_goal_checker`, the avoidance controller and the task navigator. The `tf_buffer` argument changes type too (`crabbing_path_follower.h:76` has `std::shared_ptr<tf2_ros::Buffer>`). These are `override`s, so they fail to compile rather than misbehave, and a Jazzy-compatible form needs a typedef selected by `__has_include`.
  - Still present and unchanged: `nav2_util::getCurrentPose` (`robot_utils.hpp`), `nav2_util::OdomSmoother` (`odometry_utils.hpp`) and `nav2_util::split` (`string_utils.hpp`). `nav2_util` stays a `package.xml` dependency.
  - `nav2_behaviors` timed behaviors now use `nav2_ros_common` factories; `marine_nav_behaviors/hover` should be built to see.
- package.xml: cause 9 (`test_depend` after `member_of_group`) and cause 11 (system deps such as boost/pkg-config) are not checked here; they show up on build and `colcon test`. Part 5 adds a `test_depend`, which is the cause 9 candidate. `marine_control` is a dependency of avoidance, crabbing and ca_safety and is already on Rolling.

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Only what's needed | OK | The issue sends non-Rolling fixes to a follow-up. Keep that. |
| Keep one current design | OK | No design change. |
| Changes with a cost | Watch | The Rolling CI job cannot build these packages (the owner's no-Nav2-in-CI rule). Nothing guards the fixes, so the hand-run build and test log goes in the PR. |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| ADR-0013 | Yes | This entry. |
| Others | No | Nothing found that applies. |

### Consequences

- The Done-when must list the Nav2 API causes (node_utils, `nav2::LifecycleNode`, `TransformBuffer`), as they are most of the work and not "known so far".
- #449 (TfManager) will touch the same `tf_buffer` signatures again; keep the `__has_include` switch in one place per package so #449 changes one line.

### Recommendations

- Add the Nav2 API causes found above (node_utils namespace move, `nav2::LifecycleNode::WeakPtr` in `Controller`, `GoalChecker`, `NavigatorBase` and `TransformBuffer`) to "Known so far" in the issue, or in the plan's first section, so the plan counts them.
- Do the `jazzy`→`rolling` merge as its own commit (it is clean, `git merge-tree` exits 0), then one fix per commit, as the issue says. Expect `ament_target_dependencies` in part 5's tests (cause 1) and 29 calls in all.
- In the plan, test the plugin entry points on Rolling (`initialize`/`configure` on an `nav2::LifecycleNode`, as `ais_layer`'s `test_initialize.cpp` does) and not only compile, since the declared-parameter helper moved namespaces and a silent change in where parameters are read is possible.
- Say in the Done-when how the hand checks are recorded (the build and `colcon test` log in the PR), since CI cannot build these.

### Actions
- [ ] Add the Nav2 API causes found above (node_utils namespace move, `nav2::LifecycleNode::WeakPtr` in `Controller`, `GoalChecker`, `NavigatorBase` and `TransformBuffer`) to "Known so far" in the issue, or in the plan's first section, so the plan counts them.
- [ ] Do the `jazzy`→`rolling` merge as its own commit (it is clean, `git merge-tree` exits 0), then one fix per commit, as the issue says. Expect `ament_target_dependencies` in part 5's tests (cause 1) and 29 calls in all.
- [ ] In the plan, test the plugin entry points on Rolling (`initialize`/`configure` on an `nav2::LifecycleNode`, as `ais_layer`'s `test_initialize.cpp` does) and not only compile, since the declared-parameter helper moved namespaces and a silent change in where parameters are read is possible.
- [ ] Say in the Done-when how the hand checks are recorded (the build and `colcon test` log in the PR), since CI cannot build these.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:07 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: the four actions belong in the plan, scope unchanged. Direction for the plan: the jazzy merge is its own commit (clean per merge-tree); the Nav2 API changes (nav2_ros_common node_utils, nav2::LifecycleNode::WeakPtr / nav2::TransformBuffer plugin signatures) get one Jazzy-compatible shim each, in one place, reused by all six packages; tests of configure/initialize on the Rolling node types; the hand-run build and test log, and the ben sim bringup result, recorded in the PR and the progress entry since CI cannot build these. Expect a split into two PRs if the merge alone is large to review)
**After**: issue-actions
**Decision**: proceed

## Plan Authored
**Status**: complete
**When**: 2026-12-04 10:14 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Plan**: `.agent/work-plans/issue-127/plan.md` at `709e2ce`

Two PRs: PR 1 is the clean `origin/jazzy` merge alone (three Nav2-free packages checked on Rolling); PR 2 is one fix per commit: a single `__has_include` shim `marine_nav_utilities/nav2_compat.hpp` (plugin parent node, BT blackboard `"node"` type, node_utils namespace), causes 1, 2, 9, 11, 13, entry-point tests on the Rolling node types, and hand-run build/test plus ben sim (`lifecycle_manager_navigation` active) logs in the PR; Jazzy by the PR's Jazzy CI job and by deadpool after merge. New finding: the BT blackboard `"node"` type changed (`nav2::LifecycleNode` on Rolling), which compiles and throws at tick. Correction: `nav2::TransformBuffer` is `tf2_ros::Buffer`, so no `tf_buffer` change.
