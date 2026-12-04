---
issue: 127
---

# Issue #127 — jazzy backport of rolling PR #129 (second slice, six Nav2 packages)

## Issue Review
**Status**: complete
**When**: 2026-12-04 12:40 -05:00
**By**: Claude Code Agent (Claude Sonnet)

**Issue**: #127 (driven on rolling by the pickerel session; no comment posted here by instruction)
**Scope verdict**: well-scoped for the jazzy backport: cherry-pick, build, test.

### Summary
Backport of rolling PR #129 (merged as 91c33ad5): 36 code commits, picked with -x in pickerel's order:
ad0570b 83fb08a 5a64dd0 dc4e4df 38d0bbc a087205 6c1fed3 dd14592 b18c33e 0dfeccd 9817126 63dd315 ed320cd 4e37717 47e740e 18e9d8e 8e47370 8d5a746 fe5b6c3 6aadaac 8574924 3313e98 75bdc87 0bcb0ab 96b9b14 fb9174c 2356071 5c06d65 c1e6184 b9d95a3 b99213e 55f1c2a 3f23aff d29c045 4ba1d29 b33c665

### Findings (checks run; nothing built yet)
- **Picks apply cleanly**: scratch branch from 849f208, all 36 cherry-picked with -x with no conflicts (44 files, +1700/-281). Scratch branch deleted; feature/issue-127 untouched at 849f208, tree clean.
- **Dependencies**: all resolve on Jazzy with ROS_DISTRO=jazzy rosdep: nav2_util, nav2_behavior_tree, ament_index_cpp, rclcpp_action (ros-jazzy-*), tinyxml2 (libtinyxml2-dev). Installed: nav2 1.3.14, tinyxml2 10.0.0. nav2_behavior_tree/plugins_list.hpp and nav2_util/string_utils.hpp exist under /opt/ros/jazzy/include. New package.xml entries: nav2_util + marine_nav_utilities (hover), ament_index_cpp + nav2_util + marine_nav_utilities + rclcpp_lifecycle (bt_task_navigator), test deps nav2_behavior_tree, rclcpp_action, tinyxml2. Plain `rosdep resolve` without ROS_DISTRO fails in this shell.
- **RunTasks users** (grep of /home/roland/project11/*/src; only layer core has any): unh_marine_autonomy: mission_manager (mission_manager.py, multibeam_coverage_adapter.py, tests), marine_autonomy_integration_tests (mock_navigator.py, two flow tests), docs (data_flows.md, interfaces.md); unh_marine_navigation: 8 files (the action definition, bt_task_navigator, bt plugins). No CAMP (ui), platform, sensor or simulation use. Rebuild together: mission_manager, marine_autonomy_integration_tests, and the boats' navigation. CAMP does not reference RunTasks in source.
- **4e37717 vs platform configs**: the change only affects the stall.* and end-gate (corridor_half_width etc.) parameters of marine_nav_crabbing_path_follower. No yaml in platforms, simulation, core, sensors or ui sets any of them (grep of stall., progress_window, corridor_half_width, end_gate returned only unrelated hits). No config is hit.
- **Jazzy-visible changes to review at build**: ament_target_dependencies replaced by target_link_libraries with `${pkg}_TARGETS` plus classic include/LIBRARIES variables for nav2_core, nav2_behaviors and nav2_behavior_tree (comments say they export no target on Jazzy). This is the real risk: only a Jazzy build confirms it. run_tasks.xml rewrite only fires when nav2_ros_common is found.

### Action items
- [ ] Build and test on Jazzy (plan step 2-3); this is the only real check.
- [ ] Rebuild mission_manager and marine_autonomy_integration_tests after the action change.

## Plan Authored
**Status**: complete
**When**: 2026-12-04 12:40 -05:00
**By**: Claude Code Agent (Claude Sonnet)

**Plan**: `.agent/work-plans/issue-127/plan.md`
**PR**: none (--no-pr)
**Branch**: feature/issue-127 at `849f208`
**Phases**: single

Short plan: cherry-pick the 36 commits in order, build and test the six Nav2 packages (and their dependencies) on Jazzy, rebuild the RunTasks users in core (mission_manager, marine_autonomy_integration_tests), open a PR to jazzy with the decision summary.

### Open questions
- [ ] No open questions.

## Plan Review
**Status**: complete
**When**: 2026-12-04 12:42 -05:00
**By**: Claude Code Agent (Claude Sonnet)

**Verdict**: approve, no must-fix.

### Checks
- Package set: all six Nav2 packages are in the build and test lists. In-repo dependents are only bt_task_navigator (on behavior_tree) and avoidance_controller (on crabbing_path_follower), both in the set; behaviors, bt_task_navigator, ca_safety have no in-repo dependents. `--packages-up-to` also covers the upstream interfaces/tasks/utilities.
- Job count named: `MAKEFLAGS=-j4` with `--parallel-workers 2`.
- Test counts: step 3 says record them; it also expects the rolling-only paths to skip on Jazzy.
- RunTasks rebuild (mission_manager, marine_autonomy_integration_tests, layer core): step 4, and again in the PR summary.
- ament_target_dependencies to target_link_libraries risk: covered only by the Jazzy build in step 2; nothing else is needed.

### Action items
- [ ] Optional: in step 4, run the integration tests after the rebuild, not only build them.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 12:41 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (plan review: approve, no must-fix)
**After**: plan
**Decision**: proceed

Fold in the optional item: run marine_autonomy_integration_tests after the rebuild, not only build it.

## Implementation
**Status**: complete
**When**: 2026-12-04 12:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-127

**Picks**: 36 commits, `git cherry-pick -x`, plan order ad0570b .. b33c665, all clean; b633233..315eeec on feature/issue-127.
**Fix commits**: none. Jazzy builds as picked (the ament_target_dependencies to target_link_libraries change works on Jazzy).

### Results
- Build (MAKEFLAGS=-j4, --parallel-workers 2, --packages-up-to the six + marine_nav_interfaces): 9 packages finished, 0 errors; compiler warnings only (unused parameters, sign-compare, nodiscard Blackboard::get).
- Test marine_nav_behavior_tree: ctest 12/16; all 10 gtests pass (64 cases); fails copyright, cpplint, lint_cmake, uncrustify.
- Test marine_nav_behaviors: ctest 6/9; 3 gtests pass (21 cases); fails copyright, cpplint, uncrustify.
- Test marine_nav_bt_task_navigator: ctest 9/12; 4 functional tests pass (11 cases); test_task_navigator_preempt SKIPPED on Jazzy (Rolling-only, as expected); fails copyright, cpplint, uncrustify (uncrustify cannot parse task_navigator.h, an error, not new).
- Test marine_nav_avoidance_controller: ctest 5/8; 2 gtests pass (11 cases); fails copyright, cpplint, uncrustify.
- Test marine_nav_crabbing_path_follower: ctest 13/16; 10 gtests pass (185 cases); fails copyright, cpplint, uncrustify.
- Test marine_nav_ca_safety: ctest 9/12; 2 gtests + 2 pytest launch tests pass (39 cases); fails copyright, cpplint, uncrustify.
- colcon test-result, six packages: 1155 cases, 616 failures, 1 error, 105 skipped. Every failure is a linter case; functional tests have 0 failures.
- Linter failures were already there: the main tree's jazzy build fails the same linters. The picks add a few more in new files (copyright +2/+4/+1/+5, cpplint +2/+1/+1/+5 in behavior_tree/bt_task_navigator/avoidance/crabbing), and lint_cmake drops 2 to 1 in behavior_tree. Rolling has the same.
- RunTasks users: main-tree unh_marine_autonomy (bc153a44) symlinked into the worktree src; mission_manager + marine_autonomy_integration_tests built (2 packages, 0 errors).
- Integration tests (ROS_DOMAIN_ID=77, timeout 900): ctest 5/5 pass (command flow, navigation flow, failure, rejection, override), 18 cases, 0 failures.
- Symlink removed afterwards; the main tree's autonomy git status is unchanged. The worktree's build/install for the two autonomy packages was also removed, because removing the symlink left dangling links there.
- pre-commit (agent_workspace venv) over b633233..HEAD: check-xml, cmake-lint, flake8 and no-commit-to-branch pass. trailing-whitespace/end-of-file-fixer and black fail only on problems that were already there before the picks (checked against the base). Their rewrites were reverted, so the picked commits stay unchanged.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 12:52 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Verdict**: approved
**Round**: 1

- Pick identity: all 36 picks (b633233..315eeec) have a cherry-pick trailer; `git show --format=` diffs (ignoring index lines) match the rolling originals for every pair, 0 differ.
- Linters: confirmed pre-existing. The main tree's Jazzy build (core/build, 2026-12-02) fails copyright, cpplint and uncrustify in marine_nav_behavior_tree and marine_nav_behaviors (e.g. uncrustify 53/63, cpplint 28/28 failing) and lint_cmake in behavior_tree (2 failures). CI will not go red on them: ci.yml runs the jazzy job with `--ctest-args -LE linter` (pre-existing exclusion, #98).
- Recorded results: per-package gtest counts in the Implementation entry sum to 31 functional ctest tests (10+3+4+2+10+2), consistent with the claim; the integration results (5/5 ctest, 18 cases) are not reproducible here (no build or launch, per instructions) and were taken as recorded. Nothing contradicts them.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 12:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (pre-push review approved, round 1; picks verbatim; no workflow files touched)
**After**: publish
**Decision**: publish

## Integrated Review
**Status**: complete
**When**: 2026-12-04 12:59 -05:00
**By**: Claude Code Agent (claude-haiku-5-5)
**Reviews-read**: none

**PR**: #130 at `d90bf16`
**Sources**: 2 (Local Review (Pre-Push) round 1, approved with no open findings; CI rollup). No GitHub reviews or conversation comments; no Copilot review requested.
**Cross-source confirmations**: 0
**CI**: all-pass (build-and-test (jazzy) success; build-and-test (rolling) skipped, expected on jazzy)

### Findings
- none open

### False positives
- none

## Checkpoint
**Status**: complete
**When**: 2026-12-04 13:37 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Merge (Recommended)")
**After**: merge
**Decision**: merge
