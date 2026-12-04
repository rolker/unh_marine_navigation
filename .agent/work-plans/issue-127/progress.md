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

## Plan Review
**Status**: complete
**When**: 2026-12-04 10:20 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #127 — Build on ROS 2 Rolling, second slice: the six Nav2 packages
**Plan**: `.agent/work-plans/issue-127/plan.md` at `709e2ce`
**Branch**: `feature/issue-127`

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Two PRs: merge alone, then one fix per commit. Right for a 196-commit merge whose code was reviewed piecewise on `jazzy`; the fixes stay cherry-pickable for deadpool. |
| Issue alignment | Good | All four Issue Review actions are taken (Nav2 causes counted, merge its own commit, entry-point tests, hand logs in PR). Serves: "The ben simulator on Rolling (rolker/unh_marine_autonomy#415, #418). Project goals/design document: none." |
| File targeting | Good | Shim users and package.xml additions match the jazzy deps (behaviors and bt_task_navigator lack `marine_nav_utilities`; ca_safety needs no node type). |
| Consequences | Needs work | See findings 2-4 (shim's undeclared Nav2 contract, N2 test cannot see a wrong alias, PR 1 must not close #127). |
| Principle alignment | Good | Only what's needed held; hand logs stand in for the missing CI guard. |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Good | `__has_include` switch matches the layers' prior art; no topic/QoS/parameter-name changes. |

### Verified

- N2: `bt_action_server_impl.hpp:186` at Nav2 `9113449e` does `blackboard_->set<nav2::LifecycleNode::SharedPtr>("node", client_node_)`; `client_node_` is configured and activated (lines 136-138), and `nav2::LifecycleNode::create_publisher` auto-activates on an active node, so BT nodes creating publishers keep working. The jazzy reads (`predict_stopping_pose.cpp:86`, `set_controller_speed.cpp:79,132`, `set_task_done.cpp:39`, `set_task_failed.cpp:57`) and test sets (`test_dispatch_routing.cpp`, `test_set_task_failed.cpp`) are the complete list.
- TransformBuffer: `tf2_factories.hpp:37` `using TransformBuffer = tf2_ros::Buffer`; `tf2_ros::Buffer::SharedPtr` is `std::shared_ptr<tf2_ros::Buffer>`, so `Controller::configure`'s third argument already matches. Only the first (`const nav2::LifecycleNode::WeakPtr &`) changes; `GoalChecker::initialize` and `getDefaultBTFilepath` likewise.
- Ben acceptance: `ben_project11/config/nav2_params.yaml` (rolling) loads `marine_nav_bt_task_navigator::TaskNavigator`, `marine_nav_behavior_tree_bt_plugins`, `marine_nav_crabbing_path_follower::CrabbingPathFollower` with `nav2_controller::SimpleGoalChecker`, and `marine_nav_behaviors::Hover`. Avoidance, end-gate and ca_safety are not loaded: the plan's "tests only" statement is correct.

### Findings

1. **[Mechanism: shim location]** `marine_nav_utilities` is the better of the two homes. `marine_nav_behavior_tree` would force avoidance, crabbing and behaviors to depend on BT.CPP and `nav2_behavior_tree` just for a typedef; utilities is already a dependency of three users and costs the other two nothing heavy. Per-package copies multiply #449's edit. The cost is an installed header whose use needs Nav2 headers that utilities does not declare: acceptable only if the header says so at its top (for Nav2-using packages; the consumer declares `nav2_util` and `rclcpp_lifecycle` on Jazzy, `nav2_ros_common` comes through `nav2_util`/`nav2_core` on Rolling), and nothing in utilities includes it. Rolling CI then never compiles it, but its linters (cpplint, uncrustify, cppcheck from `ament_lint_common`) do run on it in the Rolling job: run them locally before publishing. Precedent check: the costmap layers needed no production shim (Layer API unchanged); their `__has_include` is in tests only, so "one shared header" is new here, not inherited.
2. **[Consequences: silent fallback]** If a consumer on Rolling lacks `nav2_ros_common` on its include path, `__has_include` picks the Jazzy branch. For `PluginNode`/node_utils that fails to compile (loud); for `BtNode` it compiles to `rclcpp::Node` and throws at tick, the N2 failure again. Add an `#else`-side guard: in the Jazzy branch, `#if __has_include("nav2_ros_common/node_utils.hpp")` → `#error`, or select on one header and `static_assert` the other.
3. **[Consequences: N2 test]** The planned BT test sets a `BtNode` and reads a `BtNode`, so it passes even when the alias is wrong. Make it set what Nav2 sets: on Rolling `nav2::LifecycleNode` explicitly (`std::make_shared<nav2::LifecycleNode>`), under its own `__has_include`, or add `static_assert(std::is_same_v<BtNode, nav2::LifecycleNode>)` on Rolling. Same for `PluginNode` vs `nav2_core` signatures (that one is already enforced by `override`).
4. **[Mechanism: two-PR split]** Sound. PR 1 must say "Part of #127", not "Closes", so merging it does not close the issue; PR 2 closes it. PR 2's progress entries live on `feature/issue-127-fixes`, so it needs its own worktree (or this one after PR 1 merges); say which. Merging PR 1 leaves `rolling` no worse: the six already fail configure there and the Rolling CI job builds only the three.
5. **[Acceptance: ben sim reachable, with steps]** `marine_simulation` is not in `~/project11/rolling/simulation/install` (its exec deps `ben_gazebo`, `rqt_coverage`, `rqt_ping_profile` have no Rolling source), so "layer chain + this worktree's install + `ros2 launch marine_simulation simulator_launch.py`" fails as written. The 2026-12-04 mapping in `port-handoff.md` built it in a scratch overlay; the plan should name that overlay (marine_simulation built over this worktree's install). `ROS_S57_ENC_ROOT` is in `.bashrc` (line 133), so blocker 2 is gone. `simulator_launch.py:116` hard-codes `rviz: 'true'` (handoff blocker 4): run with a display or note the crash. Stale `marine_nav_*` dirs in `rolling/core/install` are shadowed by the worktree overlay; check `ros2 pkg prefix` shows the worktree.

### Summary

Plan is sound and its N2, TransformBuffer and ben-plugin claims check out. Both mechanism choices (two PRs; shim in `marine_nav_utilities`) are the right ones, with the header's Nav2 contract written in it, a guard against a silent Jazzy fallback, and an N2 test that uses Nav2's real type. Ready for implementation with the actions below.

### Recommended Actions

- [ ] Shim header: top comment stating its Nav2 contract; guard so a Rolling build cannot fall into the Jazzy branch silently; run utilities' linters on it locally.
- [ ] N2 test: set `nav2::LifecycleNode` (Rolling) on the blackboard, or `static_assert` the alias, so a wrong `BtNode` fails.
- [ ] PR 1 body: "Part of #127"; name PR 2's worktree.
- [ ] Ben sim step: build `marine_simulation` in an overlay over this worktree's install; note rviz needs a display; confirm `ros2 pkg prefix marine_nav_behavior_tree` points at the worktree.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:15 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: plan review found it ready with four small actions; the implementer folds them in. Decisions, owner may veto: two PRs (merge alone, "Part of #127"; then fixes on feature/issue-127-fixes in this same package worktree, records continuing in this progress.md); shim nav2_compat.hpp in marine_nav_utilities with a header comment that it is for Nav2-using packages only, not included inside marine_nav_utilities, and an #error when on Rolling without nav2_ros_common; the N2 test stores the Nav2 type itself; ben sim acceptance builds marine_simulation over this worktree's install and checks ros2 pkg prefix; an rviz crash headless does not count against lifecycle_manager_navigation active)
**After**: plan
**Decision**: proceed

## Implementation
**Status**: complete
**When**: 2026-12-04 10:18 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Scope**: PR 1 only (the jazzy merge)

### What was done

- `git fetch origin`; tips as planned: `origin/jazzy` = `849f208`, `origin/rolling` = `46b666f` (already in this branch).
- `git merge --no-ff origin/jazzy` with `GIT_EDITOR=true`: merge commit **`8fd2d26`** (parents `3b02010`, `849f208`), no conflicts, no edits. Message says "Part of #127" and that the six Nav2 packages still fail on Rolling until PR 2.
- Check: `git diff 8fd2d26 origin/jazzy -- . ':!.agent'` is empty (code tree identical to jazzy). The only differences are rolling-only records kept as they were (`issue-113/`, `issue-127/`). The jazzy records (issue-23 … issue-117) came along unchanged; jazzy carries no `issue-127/` records.

### Verification on Rolling

Environment sourced by hand: `/opt/ros/rolling/setup.bash`, `~/project11/rolling/underlay/install/setup.bash`, `~/project11/rolling/core/install/setup.bash`; built in the package worktree's own `core_ws/build|install`.

- **Build** (`--packages-select marine_nav_interfaces marine_nav_utilities marine_nav_tasks --allow-overriding <same> --parallel-workers 4`, `MAKEFLAGS=-j4`, `-DBUILD_TESTING=ON`): 3/3 finished. Only stderr: the CMake "< 3.10 compatibility" deprecation warning in `marine_nav_interfaces`.
- **Tests** (`--ctest-args -LE linter`, the Rolling CI job's selection): **35 tests, 0 errors, 0 failures, 0 skipped**.
- **Linters** (`-L linter`, run separately; not a CI gate, since the Rolling job excludes them): 964 failures in 1037 tests. These are the existing copyright/cpplint/flake8/pep257/uncrustify/lint_cmake debt in `marine_nav_utilities` and `marine_nav_tasks`; `marine_nav_interfaces` is clean. The merge's one file in these packages, `marine_nav_utilities/include/marine_nav_utilities/avoidance_state_sink.hpp`, adds 2 of those failures (copyright, and cpplint `legal/copyright`). uncrustify passes on it.
- **The six** (built individually, `--continue-on-error`): all still fail at **configure** as before, with no new failure kind. avoidance_controller (`CMakeLists.txt:45`), behavior_tree (`:41`), behaviors (`:35`), ca_safety (`:51`) and crabbing_path_follower (`:41`) fail on `ament_target_dependencies` (cause 1). bt_task_navigator fails at `find_package(marine_nav_behavior_tree)` (`:14`) because its dependency is unbuilt. I removed the six packages' partial build/install dirs afterwards.

### For PR 2

- The avoidance package's colcon name is `marine_nav_avoidance_controller`; use that name in `--packages-select` / `--allow-overriding` lists.
- bt_task_navigator's first visible error is the missing behavior_tree config. Its own cause-1/N1 errors appear only after behavior_tree builds.
- Nav2-using packages must not include the shim header from inside `marine_nav_utilities`. Running utilities' linters on the new shim locally shows only its own lines if they are checked per file: the package-wide linter baseline is already red (above).
- PR 1 body: "Part of #127", not "Closes". PR 2 goes on `feature/issue-127-fixes` in this same package worktree, branched from `8fd2d26`'s line.

Not pushed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 10:20 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Verdict**: approved

**Branch**: feature/issue-127 at `eb31919` (PR 1, the jazzy merge)
**Base**: origin/rolling
**Depth**: Light (reason: merge commit with no edits; the 196 jazzy commits were reviewed, merged and built/tested on Jazzy by their own drives; no outside reviewers, PR 1's cold read waived by the host)
**Must-fix**: 0 | **Suggestions**: 0
**Round**: 1 | **Ship**: recommended

Checked: `8fd2d26` is a true merge (parents `3b02010` and `849f208` = `origin/jazzy`); `git diff 8fd2d26 origin/jazzy` is only the four rolling-only record files (issue-113 and issue-127 plan and progress), no code edits. No rolling-only code lost: the 8 code/CI files rolling changed since the merge base `60e4063` (ci.yml, three package.xml/CMakeLists, utilities.h/.cpp, costmap_window.cpp) are identical in the merge to rolling's (and jazzy already carries the same), and the remaining `origin/jazzy` vs `origin/rolling` differences are only jazzy's added work (rolling lacks it). Rolling build/test claim: build dir present; `colcon test-result` here reports 1037 tests, 964 failures, which are the linter-labelled debt the implementation entry reports separately; the Rolling CI selection (`-LE linter`) of 35 tests with 0 failures was not re-run (the entry's numbers are consistent with the preserved results, trusted). Merge message accurate (no edits, six Nav2 packages still fail to configure, fixes in PR 2, "Part of #127").

### Findings
None.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:18 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: PR 1 approved, 0/0; it brings no new code (identical to origin/jazzy outside records), so its cold read is waived; host re-ran the non-linter tests: marine_nav_utilities' 3 test executables pass, the other two packages have none)
**After**: publish
**Decision**: publish

## Integrated Review
**Status**: complete
**When**: 2026-12-04 10:28 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Reviews-read**: none

**PR**: #128 at `e401806`
**Sources**: 2 (Local Review (Pre-Push) @ `eb31919` covering the head via bookkeeping, approved 0/0; CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

### Findings
None. No pull-request reviews or comments; the pre-push review left no open findings. CI: build-and-test (jazzy) and (rolling) both success. Cold read waived by the host (no new code).

### False positives
None.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:28 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Merge now (Recommended)")
**After**: merge
**Decision**: merge

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:29 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: PR 1 merged (d0d3e6a); the plan (709e2ce) is unchanged since its review and names PR 2, the fixes, not yet delivered)
**After**: plan
**Decision**: proceed

## Implementation
**Status**: partial
**When**: 2026-12-04 11:19 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Scope**: PR 2 (the fixes), on `feature/issue-127` (fresh from rolling `d0d3e6a` plus the checkpoint `6463a1e`). This branch replaces the plan's `feature/issue-127-fixes`. Not pushed.

**Why partial**: all nine packages build, and every non-linter test passes on Rolling. The ben sim acceptance does not pass yet. After three Rolling causes in this repository's tree were fixed, `bt_task_navigator` still fails its startup activation, and the remaining cause is outside this repository (see Ben sim below).

### Commits (27, oldest first)
`ad0570b` shim nav2_compat.hpp · `83fb08a` link targets instead of ament_target_dependencies (#415 cause 1) · `5a64dd0` tf2 .hpp (cause 2) · `dc4e4df` declare_parameter_if_not_declared from the shim (cause 13) · `38d0bbc` PluginNode (N1) · `a087205` nav2_core target link · `6c1fed3` controller/goal-checker path-handler API (N3) · `dd14592` Hover transform_tolerance · `b18c33e` Hover without Pose2D · `0dfeccd` RunTasks behavior_tree / GOAL_REJECTED / SEND_GOAL_FAILURE · `9817126` goalCompleted status argument · `63dd315` share dir through the shim · `ed320cd` blackboard "node" as BtNode (N2) · `4e37717` no floating-point range on stall/end-gate params after Jazzy · `47e740e` BT tests put Nav2's node type on the blackboard · `18e9d8e` server-interface tests · `8e47370` band tests · `8d5a746` wrap getDefaultBTFilepath · `fe5b6c3` ca_safety launch test static_transform_publisher flags · `6aadaac` cpplint: one body per branch in a test mock · `8574924` uncrustify an added line · `3313e98` run_tasks.xml ValidatePath after Jazzy · `75bdc87` test: installed run_tasks.xml loads · `0bcb0ab` PathToPoseVector outputs nav_msgs Goals after Jazzy · `96b9b14` test it · `fb9174c` drop RemovePassedGoals' empty global_frame after Jazzy · `2356071` test run_tasks.xml ports and blackboard types.

Code, tests and records are in separate commits, one fix per commit.

### Shim (as decided)
- `marine_nav_utilities/include/marine_nav_utilities/nav2_compat.hpp`. Its header says it is only for Nav2-using packages, and nothing in marine_nav_utilities includes it.
- The switch is `__has_include("nav2_ros_common/lifecycle_node.hpp")`, then `nav2_util/node_utils.hpp`, else `#error`.
- It provides `PluginNode`, `BtNode`, `declare_parameter_if_not_declared`, `get_package_share_directory`, and the macro `MARINE_NAV_NAV2_AFTER_JAZZY`.
- N2 tests store Nav2's own type under "node". `marine_nav_behavior_tree/test/nav2_bt_node.hpp` spells the type independently and `static_assert`s that it equals the shim's BtNode.

### Causes beyond the plan (found building, testing and running on Rolling)
- The N3 path-handler API (newPathReceived and the five-argument compute; GoalChecker taking the transformed plan, and `path_length_tolerance`).
- RunTasks fields that Rolling's BtActionServer reads.
- `goalCompleted(BtStatus&)`.
- `ament_index_cpp::get_package_share_directory` is gone.
- TimedBehavior dropped `transform_tolerance_`.
- geometry_msgs Pose2D is gone.
- rclcpp 33.2 rejects integer values on parameters with `floating_point_range`. The bands are now enforced in code on both distros.
- static_transform_publisher no longer takes positional args.
- nav2_core exports only its target.
- From the sim: Nav2 #5991 replaced the IsPathValid condition with the ValidatePath action; RemovePassedGoals lost `global_frame`; the goals ports now take `nav_msgs::msg::Goals`.

### Rolling-only constructs (for the reviewer and the Jazzy CI job)
Behind the shim switch (`MARINE_NAV_NAV2_AFTER_JAZZY` or the aliases):
- the follower's newPathReceived and five-argument compute;
- the end gate's four-argument isGoalReached and isGoalXYReached, and `path_length_tolerance`;
- the avoidance controller's path handler and setPrimaryPlan;
- TaskNavigator::goalCompleted;
- the PlainPrimary and NeverReachedGoalChecker mocks;
- the test #ifs and no descriptor ranges;
- PathToPoseVector's Goals output.

Behind CMake's `find_package(nav2_ros_common QUIET)`: the installed run_tasks.xml rewrite (ValidatePath; no RemovePassedGoals global_frame). Configure fails if either is left in the tree.

Not switched, so the Jazzy CI must confirm:
- `${pkg_TARGETS}` linking, including `${nav2_core_TARGETS}`;
- the tf2 .hpp includes;
- Hover reading `transform_tolerance` itself, and its yaw from `tf2::getYaw`;
- the RunTasks fields;
- the upper-bound checks;
- the static_transform_publisher flags;
- `nav2_bt_node.hpp`'s static_assert;
- the new tests' use of `nav2::details::BT_BUILTIN_PLUGINS` from `nav2_behavior_tree/plugins_list.hpp`, `nav2_util/string_utils.hpp`, and the `tinyxml2` test_depend in `test_run_tasks_loads`.

### Known limitation
On Rolling, AvoidanceController passes the server's transformed plan and goal to the primary unchanged, so a primary that steers by the transformed plan would not see the reshape. Crabbing ignores it. Ben does not load the avoidance controller, the end gate or ca_safety, so they are covered by tests only.

### Verification on Rolling (worktree's own build/install)
- Clean rebuild of all 9 packages: 9 finished. Warnings only: tf2_ros .h deprecation, and the pre-existing ResultStatus initializer warning.
- `colcon test --ctest-args -LE linter`: **390 tests, 0 errors, 0 failures, 0 skipped**:

  | Package | Tests |
  |---|---|
  | avoidance_controller | 13 |
  | behavior_tree | 67 |
  | behaviors | 24 |
  | bt_task_navigator | 13 |
  | ca_safety | 43 |
  | crabbing_path_follower | 195 |
  | utilities | 35 |
  | interfaces | 0 |
  | tasks | 0 |

- New tests fail without their fix. `test_run_tasks_loads` was run against the Jazzy-form tree and reported "Unknown node type: IsPathValid", "no port global_frame" and the `{goals_vector}` type conflict.
- Linters, run separately on new or changed files. Existing debt is known; the counts are on added lines:
  - New `nav2_compat.hpp`, `nav2_bt_node.hpp`, `test_run_tasks_loads.cpp` and `test_path_to_pose_vector.cpp`: copyright / cpplint legal/copyright only. Uncrustify and lint_cmake are clean.
  - Changed files: copyright, cpplint and uncrustify debt, none of it on added lines. There is one exception: in crabbing_path_follower.cpp, 3 line-length findings sit on lines that were already over 100 characters and were only renamed from `nav2_util::` to `nav2_compat::`.
  - Uncrustify fails these files as a whole, both before and after. Its diff grows in avoidance_controller.h (98→128 lines), crabbing_path_follower.h (193→217), hover.h (50→52) and crabbing_path_follower.cpp (181→183): the added declarations follow those files' existing indentation. It does not grow in the other changed files. end_gate_goal_checker.cpp and test_avoidance_control.cpp are uncrustify-clean.
  - CMakeLists and package.xml: clean.

### Ben sim (scratch overlay; QT_QPA_PLATFORM=offscreen, ROS_DOMAIN_ID=74)
- Overlay: marine_simulation, asv_sim, asv_helm, mbes_sim and camp were built over this worktree's install (5 finished). `ros2 pkg prefix marine_nav_crabbing_path_follower` points at the worktree's install.
- Runs:
  - Run 1: `Unknown node type: IsPathValid`. Fixed in `3313e98`.
  - Run 2: `a port with name [global_frame] is found in the XML (<RemovePassedGoals>, line 167) but not in the providedPorts()`. Fixed in `fb9174c`. The `{goals_vector}` type conflict was fixed in `0bcb0ab` before it showed up.
- **Runs 3–5 (3/3) fail the same way**. Everything up to the navigator activates. Then, at bt_task_navigator activation:
  `[ben.bt_task_navigator_run_tasks_rclcpp_node]: "hover" action server not available after waiting for 1.00s` → `Exception when creating BT tree from ID: Action server hover not available` → `[ben.lifecycle_manager_navigation]: Failed to bring up all requested nodes. Aborting bringup.`
  - The /ben/hover server (behavior_server, marine_nav_behaviors::Hover) is created at configure, about 7 s before the navigator activates.
  - A fresh rclpy client finds it within 3 s, and the type hashes match.
  - In run 5, `ros2 lifecycle set /ben/bt_task_navigator activate` at about T+40 s succeeds: "Created BT from ID: NavigatorSequence", then active.
  - So the tree, the plugins and the ports are right on Rolling; what fails is the navigator process discovering the server at startup within ben's `wait_for_service_timeout: 1000`. That value is in ben_project11 `config/nav2_params.yaml`, another repository, so it was not edited.
  - The load average was about 7 on 20 cores. Whether Jazzy has the same margin was not measured.
  - For the host: raise ben's `wait_for_service_timeout`, or check the startup order; a Jazzy comparison would show whether the margin is new.
- mission_manager finds the navigator action server: at about T+1 s it logs "sending goal … task: done_hover", then "Goal rejected :(" because the navigator is not active. It does not retry after the manual activation.
- rviz crashes headless (known; it does not count).
- Observation, not a failure: Rolling's BtActionNode warns that the Hover action (this repository's `marine_nav_interfaces/action/Hover.action`; SonarCoverage is from another repository) defines no GOAL_REJECTED and SEND_GOAL_FAILURE codes, so it uses UNKNOWN for them. A candidate follow-up is to add them, as was done for RunTasks.
- All processes were stopped and the scratch overlay and logs were removed.

### Not done
- The sim acceptance criterion (lifecycle_manager reports all active), which waits on the out-of-repo startup timeout above.
- Not pushed.

## Implementation
**Status**: partial
**When**: 2026-12-04 11:31 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Scope**: resume 1 of 3. This pass tests the sim-failure hypothesis from the previous entry: a short `wait_for_service_timeout`. No code changes, and no edits to other repositories.

### 1. Ben sim with `wait_for_service_timeout: 5000`, three runs
- Method:
  - A scratch copy of ben_project11 `config/nav2_params.yaml`, changed in one line only: the bt_task_navigator `wait_for_service_timeout` goes from 1000 to 5000.
  - Passed as `ros2 launch marine_simulation simulator_launch.py params_file:=<copy>`. `params_file` is declared in ben_core_launch.py, nav2_bringup_launch.py and navigation_launch.py, and no other launch file in the hosted layers uses it.
  - Scratch overlay rebuilt as before (5/5). Headless, ROS_DOMAIN_ID=74, 150 s per run.
- Results: **1 of 3 runs pass**.
  - Run 1: fails earlier, in controller_server, a failure not seen before: `Failed to activate local_costmap because transform from ben/base_link to ben/map_tide did not become available before timeout`, then "Aborting bringup". bt_task_navigator was never reached.
  - Run 2: **pass**. `[ben.lifecycle_manager_navigation]: Managed nodes are active`. The tree was created 0.21 s after "Activating bt_task_navigator", so the hover client found its server immediately.
  - Run 3: fails. The hover server is found this time, but then `"follow_path" action server not available after waiting for 5.00s` → "Aborting bringup". controller_server, which serves follow_path, had been active for several seconds.
- **Conclusion: the timeout is not the cause.**
  - The stall moves between servers (hover in the earlier runs 3–5, follow_path here).
  - It outlasts 5 s against servers that already exist.
  - It is intermittent: run 2 and the earlier manual activation at about T+40 s create the tree in well under a second.
  - Raising the timeout in ben's params is therefore not the fix.

### 2. Rolling (Nav2 9113449e) vs Jazzy (the underlay checkout's `origin/jazzy`, c7046550)
- BtActionNode is the same on both. Its constructor creates the client and waits up to the blackboard `wait_for_service_timeout`, which BtActionServer reads from the parameter (default 1000 on both), then throws "Action server X not available".
- The only differences in that code:
  - "node" is a nav2::LifecycleNode on Rolling;
  - the client comes from `node_->create_action_client` (rclcpp_action::create_client plus introspection mode);
  - there is the error-code warning.
- On both distros the tree is loaded in `BtActionServer::on_activate`.
- On both distros the behavior servers' rclcpp_action server is created at configure (in the SimpleActionServer constructor) and only enabled at activate.
- So this is **not a Nav2 behaviour change** in how or when the clients wait.
- **Not ours as far as tested.** When the clients connect, the installed tree, the plugins, the ports and the action types all work (run 2; the manual activation). The rclpy probe from the last pass found /ben/hover with matching type hashes.
- **Most likely a discovery-timing difference, not proven.** Fresh endpoints in the bt_navigator process sometimes take more than 5 s to match servers that already exist, during startup.
  - Middleware on this machine: rmw_fastrtps_cpp 9.6.2 with Fast DDS 3.6.3 (Rolling); Jazzy ships Fast DDS 2.x.
  - Load average was about 7 on 20 cores during the runs.
  - No Jazzy run on this machine to compare (no /opt/ros/jazzy).

### 3. mission_manager (noted only)
In every run it sends its first goal ("task: done_hover") about 1 s after the navigator is configured, before activation, and logs "Goal rejected :(". It does not retry, including after a manual activation or a successful bringup (run 2 rejected the same way, before activation). Per the owner, the command path is left for the later CAMP/mission_manager review.

### Recommended fix and where
- Not this repository: its tree and plugins load and connect on Rolling.
- Not a ben_project11 `wait_for_service_timeout` raise alone: 1 of 3 passed at 5000 ms.
- Proposed: open a separate issue, for the owner to place (the ben/sim bringup on Rolling, likely ben_project11 or the workspace).
  - Measure discovery at startup: for example, run with a Fast DDS discovery server, or `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, or a lower-load run. Compare against a Jazzy run on deadpool.
  - Look at bringup robustness: bt_task_navigator activating last after a short delay, or a retry of the failed activation (Nav2's lifecycle manager aborts instead).
  - Record the new run-1 failure there too: the base_link→map_tide transform (chart_datum logs "No datum … chart_datum will not be published (navigation uses map_tide)").
- This PR's own sim criterion stays unmet until that is settled. The code in the PR is not implicated.

### Cleanup
All sim processes stopped (none left in the scratch overlay). The scratch overlay, params copy and logs were removed. Not pushed.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 11:42 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Review it; sim separately (Recommended)": the ben-sim acceptance criterion is dropped from this PR; the startup stall (2 of 3 runs, varying server, >5 s, unproven discovery-timing guess) goes to its own issue, drafted for his approval; sim results recorded in the PR body)
**After**: phase-failed
**Decision**: proceed

## Implementation
**Status**: complete
**When**: 2026-12-04 11:44 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Scope**: resume 2 of 3. Closes the two partial entries `634c413` and `58fe937` against the revised criterion. No code changed.

**Revised criterion**: the owner answered "Review it; sim separately (Recommended)" (checkpoint `8733f20`). The ben-sim acceptance criterion is out of this PR, and the startup stall goes to its own issue, drafted by the host.

### State at HEAD (`8733f20`)
- `git status` is clean.
- No code has changed since `2356071`. The commits after it are records only (`git diff --stat 2356071 HEAD -- . ':!.agent'` is empty), so the last run at that code stands:
  - clean rebuild: **9/9 packages built**;
  - `colcon test --ctest-args -LE linter`: **390 tests, 0 errors, 0 failures, 0 skipped**.
- The linter results per file and the list of Rolling-only constructs are in `634c413`.
- Not pushed.

### Sim results for the PR body
- Three in-repo Rolling breaks found by the sim are fixed and tested: IsPathValid→ValidatePath, RemovePassedGoals `global_frame`, and the `nav_msgs/Goals` goals type.
- The remaining bt_task_navigator startup stall is out of scope:
  - With `wait_for_service_timeout` at 5000 ms, 1 of 3 runs passed.
  - Each failed run stalled on one server: run 3 on `follow_path` (more than 5 s). Run 1 never reached the navigator; it failed earlier on the `ben/base_link`→`ben/map_tide` transform. In the earlier 1000 ms runs, the stall was on `hover`.
  - Activating `bt_task_navigator` by hand later creates the tree and the navigator becomes active.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 11:53 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-127 at `82bb5dc`
**Base**: origin/rolling
**Depth**: Deep (reason: 41 code files, about +1133/-275, every Nav2-facing package and the interfaces; the PR's one cold read, cross-model codex)
**Must-fix**: 2 | **Suggestions**: 9
**Round**: 1 | **Ship**: continue — round 1: 2 must-fix; first round always re-reviews after fixes

Verified: Rolling build at HEAD, 9/9 packages built. `colcon test --ctest-args -LE linter`: 390 tests, 0 errors, 0 failures. Linters on the new files: copyright only. Checked against Nav2 9113449e: the plugin parent types and blackboard "node" (`bt_action_server_impl.hpp:186`), goalCompleted, the GoalChecker getTolerances (`lowest()` matches Nav2's checkers), ValidatePath and RemovePassedGoals ports, and the Goals type. The run_tasks.xml rewrite is one source of truth: it fails the configure if a pattern is left, and test_run_tasks_loads checks the installed copy. tf2 .hpp headers exist on geometry2 jazzy. Cross-model: codex complete (exit 0). Claude adversarial: complete.

### Findings
- [x] (must-fix) Jazzy build: nav2_core, nav2_behavior_tree and nav2_behaviors export no CMake targets on Jazzy, so `${..._TARGETS}` is empty and their include dirs and libraries are lost. marine_nav_hover_behavior gets no nav2_util or nav2_behaviors include path, so nav2_compat.hpp reaches `#error`, and getCurrentPose is unlinked. crabbing, avoidance and behavior_tree depend on a transitive `<prefix>/include`. Add `_INCLUDE_DIRS`/`_LIBRARIES` as bt_task_navigator does, and link nav2_util in hover — `marine_nav_behaviors/CMakeLists.txt:36`, `marine_nav_crabbing_path_follower/CMakeLists.txt:41`, `marine_nav_avoidance_controller/CMakeLists.txt:45`, `marine_nav_behavior_tree/CMakeLists.txt:114`
- [x] (must-fix) Rolling: goalReceived runs at goal admission (SimpleActionServer::handle_goal, `bt_action_server_impl.hpp:155`), including for a preempting goal while the BT ticks. It reloads the tree, rebuilds the groot and topic loggers, and re-initializes the task list under the running tree; executeCallback then loads the tree again (`:412`), leaving the loggers on a destroyed tree. On Rolling, keep goalReceived to validation and move the load, loggers and task list to the execution or preemption path; test a resend while running — `marine_nav_bt_task_navigator/src/task_navigator.cpp:125`
- [x] (suggestion) RunTasks.behavior_tree lets a client run any tree file or ID; reject a non-empty value (or allowlist it) at admission — `marine_nav_interfaces/action/RunTasks.action:6` (deferred: owner's call (changes the interface on both distros); recorded as a follow-up for the host to raise)
- [x] (suggestion) goalCompleted never calls populateInternalError, so GOAL_REJECTED and other internal errors never reach the result on Rolling — `marine_nav_bt_task_navigator/src/task_navigator.cpp:187` (deferred: not needed at Nav2 9113449e: populateErrorCode already starts from the internal error; b9d95a3 tests it reaches the result)
- [x] (suggestion) Rolling's FeasiblePathHandler throws InvalidPath when the plan is outside the local costmap. Past-end or sparse survey lines may abort where Jazzy continued; sim check or follow-up — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1072` (deferred: follow-up for the host to raise with the owner (sim check of past-end/sparse lines on Rolling))
- [x] (suggestion) The avoidance decorator passes the unreshaped transformed plan to the primary on Rolling (a known limitation); file a follow-up or restrict the primaries — `marine_nav_avoidance_controller/src/avoidance_controller.cpp:467` (deferred: known limitation; follow-up for the host to raise with the owner)
- [x] (suggestion) The on-set callbacks store earlier parameters before a later one fails (a partial update). The pattern was already there; the new upper bound widens it. Validate everything first, then store — `marine_nav_crabbing_path_follower/src/end_gate_goal_checker.cpp:124` (deferred: pre-existing pattern; follow-up for the host to raise with the owner)
- [x] (suggestion) The new upper-bound checks change Jazzy behaviour (an integer above the band is now refused or falls back to the default). They ride in 4e37717 with the Rolling-only range removal and a README edit. Split them, or name them in the PR body — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:641` (deferred: not split: a rebase would rewrite every later commit, including the SHAs progress.md records; the host names it in the PR body)
- [x] (suggestion) The RunTasks goal field changes the action type hash; the PR body should say that Jazzy CAMP and mission_manager must be rebuilt in step with the boats — `marine_nav_interfaces/action/RunTasks.action:4` (deferred: PR-body note, the host's)
- [x] (suggestion) The Groot TreeNodesModel entry for RemovePassedGoals still lists global_frame in the Rolling copy (cosmetic); the rewrite could drop it too — `marine_nav_bt_task_navigator/CMakeLists.txt:76`
- [x] (suggestion) nav2_bt_node.hpp's comment should credit test_task_navigator_params (a real BtActionServer sets "node") as the end-to-end N2 check — `marine_nav_behavior_tree/test/nav2_bt_node.hpp:4`

## Implementation
**Status**: complete
**When**: 2026-12-04 12:08 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-127 at `3f23aff`
**Addressed**: Local Review (Pre-Push) at `82bb5dc` (2026-12-04 11:53 -05:00)
**Commits**: `5c06d65` `c1e6184` `b9d95a3` `b99213e` `55f1c2a` `3f23aff`

### Actions
- [x] (must-fix) Jazzy CMake: `${pkg_INCLUDE_DIRS}`/`${pkg_LIBRARIES}` added next to `${pkg_TARGETS}` for the three Nav2 packages that export no target on Jazzy; Hover links nav2_util (find_package and `<depend>`) — `5c06d65`. Checked against navigation2 `origin/jazzy` c7046550 (fetched); no /opt/ros/jazzy here:
  - nav2_core: include dirs only (header-only), no target → crabbing (lib, test_crabbing_control, test_past_end), avoidance (lib; its tests link the lib), bt_task_navigator (already did; comment corrected).
  - nav2_behavior_tree: include dirs + libraries, no target → marine_nav_behavior_tree_bt_plugins (PUBLIC includes), test_run_tasks_loads.
  - nav2_behaviors: include dirs + libraries, no target → marine_nav_hover_behavior, test_hover_visualization.
  - nav2_util (`nav2_util::nav2_util_core`), nav2_costmap_2d, nav2_msgs: export targets on Jazzy → `${pkg_TARGETS}` kept as is.
  - Non-Nav2: control_toolbox (jazzy release: `export_control_toolbox`), behaviortree_cpp 4.11 (`ament_export_targets`), marine_control (jazzy branch), and the core ROS packages export targets.
  - Jazzy cannot be built here; the PR's Jazzy CI job is the proof. ament's export_dependencies puts each dependency's targets into `_LIBRARIES`/`_INCLUDE_DIRS`, so this restores what ament_target_dependencies passed.
- [x] (must-fix) Rolling goalReceived at admission — `c1e6184`. After Jazzy goalReceived only validates (returns true). The tree stays BtActionServer's to load; `activate()` attaches the loggers to the tree on_activate loaded and puts a pre-tick hook on its root; the hook (execution thread, before the first tick of each new current goal) initializes the task list; onPreempt still initializes a preempting goal between ticks and marks it started. If executeCallback reloads the tree (always_reload_bt_xml, or a goal naming another tree), onLoop re-attaches and initializes after the first tick, with a warning. Nav2 gives the navigator no execution-start callback after Jazzy, hence the hook. Jazzy unchanged (the logger code moved into `buildLoggers()`, same calls). New `test_task_navigator_preempt` (real navigator and action server, execution thread held in onLoop, second goal sent): tree not reloaded, loggers not rebuilt and on the live tree, task list changes only at the preempt. With the old goalReceived body restored temporarily, all 3 of those tests fail ("goal admission changed the running goal's task list", "rebuilt the Groot2 publisher / ROS topic logger / console logger", and with always_reload "reloaded the running tree", "loggers are not on the live tree"). 30/30 repeats pass with the fix.
- [x] (suggestion a) populateInternalError — `marine_nav_bt_task_navigator/src/task_navigator.cpp` (deferred: not needed at Nav2 9113449e: `populateErrorCode` already starts from the internal error, so the call would never fire; `b9d95a3` adds a test that FAILED_TO_LOAD_BEHAVIOR_TREE reaches the result, which passes with and without the call)
- [x] (suggestion b) RemovePassedGoals' Groot model entry loses global_frame in the generated Rolling run_tasks.xml; configure fails if it remains — `b99213e` (the guard was checked to fire on the unrewritten source)
- [x] (suggestion) nav2_bt_node.hpp comment credits the navigator tests as the end-to-end N2 check — `55f1c2a`
- [x] (suggestion c) split 4e37717 (deferred: not done. A rebase rewrites every later commit, including the 27 SHAs Implementation `634c413` lists and this review's correlation `82bb5dc`, and the README hunks mix the Jazzy and Rolling text; the host names it in the PR body)
- [x] RunTasks type hash note (deferred: the host's PR body)
- [x] Follow-ups recorded only, for the host to raise with the owner (no issues opened):
  - Rejecting (or allowlisting) a non-empty `RunTasks.behavior_tree`: changes the interface on both distros. Also: a goal naming another tree reloads it at execution start, where the task list is then set after the first tick.
  - FeasiblePathHandler on Rolling may abort past-end or sparse survey lines that Jazzy continued.
  - The avoidance decorator passes the unreshaped transformed plan to the primary on Rolling.
  - Parameter callbacks store earlier values before a later one fails (partial updates); existing pattern.

### Verification (Rolling)
- Clean rebuild (build/install/log removed) with /opt/ros/rolling and project11 rolling underlay+core sourced by hand: **9 packages finished**.
- `colcon test --ctest-args -LE linter`: **395 tests, 0 errors, 0 failures, 0 skipped** (390 before + the 4 new gtests and their ctest entry).
- Linters on changed files: test_task_navigator_preempt.cpp cpplint copyright only, uncrustify clean (`3f23aff`); task_navigator.cpp cpplint/uncrustify findings are pre-existing (uncrustify diff 62 lines before and after); task_navigator.h uncrustify cannot run on `.h` (pre-existing); lint_cmake: only pre-existing findings in behavior_tree and tasks; xmllint clean on both package.xml.
- Jazzy not built (no Jazzy here). Not pushed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 12:10 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-127 at `19502ff`
**Base**: origin/rolling
**Depth**: Deep (reason: whole-diff tier as in round 1; this round reviews the round-1 findings and the fix delta 14c84d9..19502ff, with no second cold read, per the host)
**Must-fix**: 0 | **Suggestions**: 2
**Round**: 2 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Round-1 must-fix 1 (Jazzy CMake) is resolved by 5c06d65, checked against Nav2 origin/jazzy c7046550 one package at a time:
- nav2_core: header-only and exports its dependencies, so `_INCLUDE_DIRS` and `_LIBRARIES` now go next to the target in avoidance, crabbing and its two tests, and bt_task_navigator.
- nav2_behavior_tree: the bt_plugins target and test_run_tasks_loads.
- nav2_behaviors: hover and its test; nav2_util is now linked directly, with a package.xml dep. nav2_util and nav2_costmap_2d export targets on Jazzy.
- On Rolling the variables are empty, so behaviour there is unchanged. Not built on Jazzy here; the Jazzy CI job is still the proof.

Round-1 must-fix 2 (goal admission) is resolved by c1e6184:
- goalReceived only validates after Jazzy.
- The pre-tick hook and onPreempt both run on the BT execution thread. BT.CPP's on_loop calls on_preempt between ticks, so there is no race.
- The hook acts once per goal: it compares the pointer with started_goal_, and onPreempt marks the pending goal, which is the same pointer that get_current_goal returns after acceptPendingGoal.
- initializeTaskList always returns true, so the terminate path cannot leave started_goal_ stale.
- activate() resets started_goal_ and re-attaches to whatever tree on_activate holds. onLoop compares the weak subtree and re-attaches after any reload, so a deactivate/activate cycle is safe.
- populateInternalError (a): populateErrorCode at 9113449e starts from internal_error_code_ (`bt_action_server_impl.hpp:524`) before goalCompleted runs. Covered by test InternalErrorReachesTheResult.
- Groot model global_frame is dropped and guarded by the configure check (b99213e); the N2 comment is updated (55f1c2a).

Rolling at 19502ff (4 workers): 9/9 built. `colcon test --ctest-args -LE linter`: 395 tests, 0 failures (test_task_navigator_preempt 4/4).

### Findings
- [ ] (suggestion) If executeCallback reloads the tree (always_reload_bt_xml, or a goal naming another tree), the first tick runs without the hook, on the previous goal's task list; onLoop then warns and catches up. Not a must-fix: no project11 config sets always_reload_bt_xml (default false) and no client sets behavior_tree. Close it by rejecting a non-empty RunTasks.behavior_tree in goalReceived (also round-1 suggestion 1) and warning at configure when always_reload_bt_xml is true; InternalErrorReachesTheResult would then need another trigger — `marine_nav_bt_task_navigator/src/task_navigator.cpp:131`
- [ ] (suggestion) 4e37717 left unsplit is acceptable if the PR body names the new upper-bound checks as a Jazzy-visible change (an integer above the band is now refused or falls back to the default) — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:641`

## Checkpoint
**Status**: complete
**When**: 2026-12-04 12:10 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: round 2 approved 0/2; both suggestions (reject a non-empty RunTasks.behavior_tree, warn on always_reload_bt_xml) change the interface on both distros and go to the owner with the other recorded follow-ups; 4e37717 left unsplit and named in the PR body; publish)
**After**: publish
**Decision**: publish

## Integrated Review
**Status**: complete
**When**: 2026-12-04 12:16 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Reviews-read**: none

**PR**: #129 at `ee9e05a`
**Sources**: 2 (Local Review (Pre-Push) @ `19502ff` (covers head via bookkeeping), CI rollup)
**Cross-source confirmations**: 0
**CI**: failures-noted

### Findings
- [x] (must-fix, CI) Jazzy build fails in marine_nav_behavior_tree: `nav2_compat.hpp:59` includes `ament_index_cpp/get_package_share_directory.hpp` on the Jazzy branch, but no package that includes the shim gets ament_index_cpp's include path (none declares it in package.xml or CMake). The shim is included by marine_nav_behavior_tree, marine_nav_behaviors, marine_nav_avoidance_controller, marine_nav_crabbing_path_follower and marine_nav_bt_task_navigator, so all five would hit it; marine_nav_tasks does not include it. Only `marine_nav_bt_task_navigator/src/task_navigator.cpp:116` calls get_package_share_directory. Fix (b): drop the ament_index_cpp include and using-declaration from the shim's Jazzy branch; the one caller selects the function itself (`#if MARINE_NAV_NAV2_AFTER_JAZZY` use nav2::get_package_share_directory, else include ament_index_cpp and use it), and only marine_nav_bt_task_navigator adds ament_index_cpp to package.xml and find_package/target_link_libraries. Rejected (a): five packages would take a dependency four never use. — `marine_nav_utilities/include/marine_nav_utilities/nav2_compat.hpp`

### False positives
- (note, not a finding) Pre-push suggestions at `19502ff` (always_reload_bt_xml/behavior_tree handling in `task_navigator.cpp:131`; upper-bound checks in `crabbing_path_follower.cpp:641`) are owner decisions listed in the PR body; carried, not reopened.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 12:16 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: one must-fix, the Jazzy CI build break (ament_index_cpp include in the shim's Jazzy branch); triage's fix (b), the include only in task_navigator.cpp with the dependency on bt_task_navigator alone)
**After**: findings
**Decision**: address

## Implementation
**Status**: complete
**When**: 2026-12-04 12:27 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #129 at `4ba1d29`
**Addressed**: Integrated Review at `ee9e05a` (2026-12-04 12:16 -05:00)
**Commits**: `d29c045` `4ba1d29`

### Actions
- [x] (must-fix, CI) Jazzy build: the shim's Jazzy branch included ament_index_cpp — `d29c045`. Fix (b), as the host chose:
  - Removed the include and the `get_package_share_directory` using-declarations from `nav2_compat.hpp`, on both branches. The header comment now says that every header in the Jazzy branch is a dependency of each package that includes the shim.
  - `task_navigator.cpp` now finds its share directory itself: `nav2::get_package_share_directory` after Jazzy, and `ament_index_cpp::get_package_share_directory` on Jazzy (the include is under `#if !MARINE_NAV_NAV2_AFTER_JAZZY`).
  - Only marine_nav_bt_task_navigator gains ament_index_cpp: `<depend>`, `find_package`, and a PRIVATE link.

### Other Jazzy breaks looked for
The shim's Jazzy branch includes `nav2_util/node_utils.hpp`, `rclcpp/rclcpp.hpp` and `rclcpp_lifecycle/lifecycle_node.hpp`. I checked each of the five packages that include it against its package.xml and Nav2 jazzy c7046550:
- **behaviors and avoidance**: already declare all three.
- **crabbing**: declares nav2_util and rclcpp. rclcpp_lifecycle reaches it through `nav2_util::nav2_util_core`, which links it PUBLIC on Jazzy. Its headers already included rclcpp_lifecycle before this PR, so I left it as it was.
- **behavior_tree**: did not declare rclcpp_lifecycle. Now declared, found and linked to the BT plugins — `4ba1d29`.
- **bt_task_navigator**: nav2_util and rclcpp_lifecycle were only test_depends; the library got them through nav2_core. Now declared and linked — `d29c045`.

The other Jazzy-only includes:
- `nav2_bt_node.hpp` (rclcpp): declared.
- `buildLoggers()` and the Jazzy goalReceived of c1e6184: no new headers. Jazzy's BtActionServer `loadBehaviorTree(const std::string & = "")` matches the call.
- 5c06d65's `_INCLUDE_DIRS`/`_LIBRARIES`: correct for Jazzy, as round 1 recorded.

### Forced-Jazzy check (an emulation, not a Jazzy build)
Method:
- Each of the 63 translation units of the five packages was compiled with its own Rolling flags, taken from `compile_commands.json`.
- nav2_ros_common's include dir was removed, so `__has_include` takes the Jazzy branch.
- The Rolling include dirs of nav2_util, nav2_core, nav2_behavior_tree, nav2_behaviors and nav2_costmap_2d were replaced with those packages' headers from `git archive origin/jazzy` (c7046550).
- Small stand-ins covered headers that Rolling removed but Jazzy Nav2 still includes: the tf2 `.h` headers, `ament_index_cpp/get_package_share_directory.hpp`, `geometry_msgs/msg/pose2_d.hpp` and `nav2_msgs/srv/get_cost.hpp`. Each stand-in is reachable only through its own package's include dir.

Results:
- **Preprocessing:** all 63 translation units pass.
- **`-fsyntax-only`:** all 63 pass. This covers every `MARINE_NAV_NAV2_AFTER_JAZZY == 0` path, including TaskNavigator's Jazzy goalReceived and goalCompleted, and the old controller and goal-checker APIs.
- **Limit:** apart from Nav2, the dependency closure is Rolling's. On Rolling, ament_index_cpp's include dir reaches every one of these packages, which is why the plain check could not see the CI break.
- **Targeted re-run:** I dropped ament_index_cpp's dir from every package except bt_task_navigator.
  - With the old shim, 16 translation units fail on `ament_index_cpp/get_package_share_directory.hpp`, in behavior_tree, behaviors, avoidance and crabbing, which reproduces the CI error.
  - With the new shim, none fail on it. The 8 failures left are pluginlib's own `get_package_prefix.hpp`. pluginlib declares that dependency and brings it on Jazzy, so they come from the strip and are not a break.
- No Jazzy install here, so the PR's Jazzy CI job remains the proof. All scratch files have been removed.

### Verification (Rolling)
- Clean rebuild, sourcing /opt/ros/rolling and the project11 rolling underlay and core by hand, `--parallel-workers 4`, MAKEFLAGS=-j4: **9 packages finished**.
- `colcon test --ctest-args -LE linter`: **395 tests, 0 errors, 0 failures, 0 skipped**.
- Linters on the changed files:
  - `nav2_compat.hpp`: uncrustify clean; cpplint reports only the copyright finding.
  - `task_navigator.cpp`: the cpplint and uncrustify findings are all on older lines (the uncrustify diff hunks are unchanged, only shifted by the added lines).
  - lint_cmake: only the older `install (` finding in behavior_tree.
  - xmllint: clean on both package.xml files.
- Not pushed.

## Local Review
**Status**: complete
**When**: 2026-12-04 12:28 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #129 at `cfb4d57`
**Depth**: Light (reason: fix-round re-review of ee9e05a..cfb4d57 (Jazzy CI dependency fix), per handoff; no cold read)
**Must-fix**: 0 | **Suggestions**: 1

Checked:
- **Shim users on the Jazzy branch.** The shim's Jazzy branch now needs only nav2_util, rclcpp and rclcpp_lifecycle. avoidance_controller, behavior_tree (4ba1d29), behaviors and bt_task_navigator (d29c045) each declare all three, in both package.xml and find_package.
- **crabbing_path_follower and rclcpp_lifecycle.** crabbing reaches rclcpp_lifecycle only through nav2_util. On Jazzy, nav2_util's target links `rclcpp_lifecycle::rclcpp_lifecycle` PUBLIC, and nav2_util's config finds it through its exported dependencies. So both the build and `${rclcpp_lifecycle_TARGETS}` in crabbing's tests resolve; acceptable for this PR. crabbing's own header and tests include rclcpp_lifecycle directly, which is a pre-existing undeclared direct dependency.
- **Rolling share-directory path.** At 9113449e, `nav2::get_package_share_directory` (`nav2_ros_common/node_utils.hpp:466`) uses `get_package_share_path` when rclcpp is at least 30.1.4, and `ament_index_cpp` otherwise. That header includes ament_index_cpp itself, so the Rolling path is correct. The PRIVATE `ament_index_cpp` link is harmless there.
- **Rolling build and tests.** Built utilities, behavior_tree and bt_task_navigator at cfb4d57 (4 workers). Tests run with `-LE linter`: bt_task_navigator 18/18, behavior_tree 67/67, 0 failures.
- **Not checked here.** Jazzy itself: CI is running separately.

### Findings
- [x] (suggestion) Declare rclcpp_lifecycle in crabbing (`<depend>` and find_package), since its public header includes it directly; a one-line follow-up, not needed for Jazzy — `marine_nav_crabbing_path_follower/package.xml:12`

## Implementation
**Status**: complete
**When**: 2026-12-04 12:28 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #129 at `b33c665`
**Addressed**: Local Review at `cfb4d57` (2026-12-04 12:28 -05:00)
**Commits**: `b33c665`

### Actions
- [x] (suggestion) crabbing declares rclcpp_lifecycle (`<depend>`, find_package, linked to the library); the three tests that include it (test_end_gate, test_crabbing_control, test_past_end) already linked `${rclcpp_lifecycle_TARGETS}` — `b33c665`

### Verification (Rolling)
- marine_nav_crabbing_path_follower rebuilt (cache cleaned), `--parallel-workers 4`, MAKEFLAGS=-j4: finished.
- `colcon test --ctest-args -LE linter` for the package: 195 tests, 0 errors, 0 failures, 0 skipped.
- lint_cmake and xmllint on the changed files: no problems. Not pushed.

## Local Review
**Status**: complete
**When**: 2026-12-04 12:29 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #129 at `f037482`
**Depth**: Light (reason: fix-round re-review of be3f3a5..f037482, one package's dependency declaration; per handoff, no rebuild, no cold read)
**Must-fix**: 0 | **Suggestions**: 0

The previous entry's suggestion is applied in b33c665. crabbing_path_follower now declares `<depend>rclcpp_lifecycle</depend>`, calls `find_package(rclcpp_lifecycle REQUIRED)`, and links `${rclcpp_lifecycle_TARGETS}` to the library. That link is the one its public header needs, and rclcpp_lifecycle exports targets on Jazzy and Rolling alike. The three tests already linked it. The diff touches nothing else, so I did not rebuild.

### Findings
- [ ] No issues found. LGTM.

## Integrated Review
**Status**: complete
**When**: 2026-12-04 12:36 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Reviews-read**: none

**PR**: #129 at `df1d27e`
**Sources**: 2 (Local Review PR-mode entries covering df1d27e, CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

### Findings
(none open: be3f3a5's suggestion done in b33c665; round 2's two pre-push suggestions are owner decisions in the PR body, not reopened; the stale 19502ff pre-push entry is a prior round)

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-04 12:38 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Merge now (Recommended)")
**After**: merge
**Decision**: merge
