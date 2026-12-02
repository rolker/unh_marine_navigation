# Plan: Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo

## Issue

https://github.com/rolker/unh_marine_navigation/issues/117

## Context

Twelve field commits (`466e7b6` to `32d6aff`) on the internal server's `jazzy` are not on GitHub (parts 1 to 3 imported the first eight). They are imported as five pull requests to `jazzy`, each a prefix of the field branch merged with GitHub `jazzy`, so the field hashes are kept and the boats' clones can fast-forward later. Imported field code is a draft until reviewed. None of it has run on water.

Owner decisions (2026-11-30, settled): five pull requests; each is a `git merge --no-ff` of a field prefix, never a cherry-pick; each is merged on GitHub with a merge commit, never squashed or rebased; the `.agent/work-plans/issue-117/` records ride in the pull requests. Since part 3 (owner): no vessel's behaviour changes with this import until design issue #122 (who decides a line is finished) is decided; the outreach demo need not keep working; the ben single-boat setup is the reference for real boats.

## Parts

1. DELIVERED: `466e7b6`, cursor scan never reads past the end of the plan. Pull request #121, merged as `d8677f5`.
2. DELIVERED: `2f3879e` (`AvoidanceStateSink`), `55aa7b6` (`StallMonitor`), `a7f3dbd` (done sentinel no longer a latch). Pull request #123, merged as `ad45b2a`.
3. DELIVERED: `ccbc9ac` (stall detection wired in), `977d8a1` (the decorator tells the follower when it deviates), `stall.enabled` false by default, small fixes. Pull request #124, merged as `56898c6`. Corrected record: on Nav2 Jazzy (1.3.14, `controller_server.cpp`) a `FailedToMakeProgress` ends the goal at once with `FAILED_TO_MAKE_PROGRESS` (105), whatever `failure_tolerance` is; the tolerance applies to `NoValidControl` only. The issue the part 3 plan proposed on `failure_tolerance` rests on the wrong premise and is dropped. Two Codex must-fix items on the follower's parameter callback were deferred by the owner to the proposed parameter-callback issue.
4. THIS PART: `cd87de8`, `c47995e`, `570a3c1`: `EndGateGoalChecker`, goal checker selection per FollowPath, READMEs; plus a test for the navigator's goal checker parameters and README corrections. Detailed below.
5. `c90b552`, `6a7a5c9`, `32d6aff`: steering back to the final pose past the end, a decorator test, the README section. `past_end_speed_factor` 0.5 and `past_end_min_speed_factor` 0.25 are the field defaults; by the same rule as part 3 the factor defaults to 0 (the old zero command) in a follow-up commit, field values documented. Expect a conflict in `marine_nav_crabbing_path_follower/README.md`: `32d6aff` edits the hunks part 4 corrects ("What a boat sees", around field lines 118-130 and 206); keep part 4's corrections. After part 5, `jazzy` is merged into `rolling` by hand; the Rolling port of the six Nav2 packages is its own issue.

Tick each part off in progress.md as its pull request merges.

## Approach (part 4)

### What part 4 is (from the real refs)

Scratch bare clone (`git clone --bare --shared`) with the field `jazzy` fetched to `refs/remotes/gitcloud/jazzy`: tip `32d6aff`. Field history after `977d8a1` is linear (`cd87de8` -> `c47995e` -> `570a3c1` -> `c90b552` ...), each with one parent, so `570a3c1` is a clean prefix tip and `977d8a1` (already in `jazzy`) is the merge base. `977d8a1..570a3c1`: 3 commits, 11 files, +879/-2.

| Commit | Files (lines) |
|---|---|
| `cd87de8` `EndGateGoalChecker` | `end_gate.hpp` (+64, pure geometry), `end_gate_goal_checker.hpp` (+72), `src/end_gate_goal_checker.cpp` (+196), `test/test_end_gate.cpp` (+206), `plugin.xml` (+3), `CMakeLists.txt` (+9); +550 |
| `c47995e` goal checker per FollowPath | `run_tasks.xml` (+11/-2: both FollowPath `goal_checker_id=""` become `{transit_goal_checker_id}` and `{survey_line_goal_checker_id}`), `task_navigator.cpp` (+37: two string parameters, default `""`, read at configure, put on the blackboard; a WARN when only one is set; one INFO line) |
| `570a3c1` READMEs | `marine_nav_crabbing_path_follower/README.md` (+212), `marine_nav_avoidance_controller/README.md` (+34), `marine_nav_bt_task_navigator/README.md` (+37) |

Trial merge: `git merge-tree --write-tree --name-only 7e5682a 570a3c1` is **clean** (tree `e19e049`, no conflicts). The only file both sides touched is the follower's `CMakeLists.txt` (part 3 added `src/stall_monitor.cpp` and its test; the field adds `src/end_gate_goal_checker.cpp` and `test_end_gate`); the merged file lists both sources and both tests. Nothing in parts 1 to 3 is touched by these commits, so their guarantees (and part 3's stall-off-equals-`jazzy`) are unaffected.

### What it changes for a vessel that does not configure it

- `EndGateGoalChecker`: a new class in the follower's library, registered in `plugin.xml`. The controller_server instantiates a goal checker only when it is listed in `goal_checker_plugins`. Nothing in this repository lists it; ben_project11 (`config/nav2_params.yaml` on `rolling` and `origin/jazzy`) and `vrx_project11` list one checker, `general_goal_checker` (`nav2_controller::SimpleGoalChecker`). No change.
- Navigator parameters: both default to `""`, and the tree now reads `""` from the blackboard where it had the literal `""`, so the FollowPath goal is the same. Checked: every SubTree from `NavigatorSequence` down to both FollowPath nodes has `_autoremap="true"` (as `default_deceleration` already relies on), and only `TaskNavigator` loads `run_tasks.xml` (its default tree; ben and vrx use it). Observable differences: two declared parameters `run_tasks.transit_goal_checker_id` and `run_tasks.survey_line_goal_checker_id`, and one INFO line at configure.
- No changed default in an existing class. **So no default-off commit is needed in this part**, unlike part 3. The PR says so with the evidence above.
- Note for the owner: the field's demo `--nav` names `end_gate_goal_checker` (per the host; that configuration is on the field server, not in the local `unh_marine_simulation` checkout), so after this part it can at least load. Nothing is added for the demo.

### Steps

1. **Merge** (guards as in part 3): clean tree (`git status --porcelain` empty); record `PRE=$(git rev-parse HEAD)`; `git fetch git@gitcloud:field/unh_marine_navigation.git '+refs/heads/jazzy:refs/field-import/jazzy'`; confirm the tip is `32d6aff…` and `git merge-base --is-ancestor 570a3c16f8ef269975b7678bf78801b0a8b5094c refs/field-import/jazzy`; `GIT_EDITOR=true git merge --no-ff 570a3c16f8ef269975b7678bf78801b0a8b5094c -m "Merge field commits cd87de8, c47995e, 570a3c1 (part 4 of #117): end-gate goal checker, goal checker per FollowPath, READMEs"` (body: `Part of #117`, no conflicts expected, attribution lines); on any failure `git merge --abort`; afterwards `HEAD^1` = `$PRE`, `HEAD^2` = `570a3c1…`, `cd87de8` and `c47995e` ancestors of `HEAD`, `git grep -nE '^(<<<<<<<|>>>>>>>)'` empty; `git update-ref -d refs/field-import/jazzy` on every path (success or abort).
2. **README corrections**, one commit per README, each statement checked against the merged code and Nav2 `origin/jazzy` (`/home/roland/project11/rolling/underlay/src/navigation2`, `nav2_controller` 1.3.14). Known wrong, found while planning:
   - `marine_nav_crabbing_path_follower/README.md`: the `stall.enabled` row says `true`: make it `false`, and add how to turn it on (`FollowPath: {stall.enabled: true}` in the controller_server parameters, or `ros2 param set /controller_server FollowPath.stall.enabled true`) and that it stays off until #122 is decided. "End of the path" and "What a boat sees": say rule 2 and every stall consequence apply only with `stall.enabled` true; with it off a boat past the end sits on a zero command until the goal checker or a re-plan ends the goal (part 2's behaviour). The latch paragraph (field lines 73-76) and "What the behavior tree sees" (lines 78-87): replace the `failure_tolerance` table with the fact: the goal is aborted at the first verdict with `FAILED_TO_MAKE_PROGRESS` (105) whatever `failure_tolerance` is (`controller_server.cpp` catches `FailedToMakeProgress` outside the `NoValidControl` tolerance; read lines 573-579 and 646-693); drop "plus `failure_tolerance`" from "What a boat sees". Startup validation (lines 100-101): a double outside the descriptor range fails at declare; a value in range that the check rejects (for example 0 where > 0 is needed) or a non-numeric one is warned and the default kept (`read_validated`, `crabbing_path_follower.cpp:604-631`); an integer is checked against the lower bound only (the deferred parameter-callback item (b)). Goal checker rejection (lines 175-177): on Jazzy an empty or unknown id at goal start logs "FollowPath called with goal_checker name … which does not exist" and aborts with `UNKNOWN` (100) (`controller_server.cpp:393-417`, `:483-486`); "Terminating action, invalid goal checker" is the message on a preempting goal (`:740-747`). Then read the rest line by line: rule table vs `stall_monitor.cpp`, ranges vs `kStallTunables` (they match: 3600, 1000, 600, 5, 3600, 3600, 600), the at-goal test, the restart gap, the example YAML, the Tests section's test names.
   - `marine_nav_bt_task_navigator/README.md`: "Under the navigator's plugin name" is wrong: `TaskNavigator::getName()` returns the fixed `"run_tasks"`, so the prefix is always `run_tasks.`. The same rejection-message correction. Defaults of the other four rows checked (`task_list`, `active_task_id`, `false`, `-0.45`: correct).
   - `marine_nav_avoidance_controller/README.md`: the stall pause applies only with `stall.enabled` true. The `setAvoiding` contract matches `avoidance_controller.cpp:328-341`, `:429-433`; check "parameters are listed in `avoidance_controller.h`" and the configure log line.
3. **Navigator test** (the issue asks for one; none came with `c47995e`):
   - a. `marine_nav_bt_task_navigator/test/test_run_tasks_goal_checker_ports.py` (pytest, standard library `xml.etree` only, runs here too): `run_tasks.xml` has exactly two FollowPath nodes, the one in `NavigateThroughWaypoints` takes `{transit_goal_checker_id}`, the one in `SurveyLine` takes `{survey_line_goal_checker_id}`, and every SubTree reachable from `main_tree_to_execute` that leads to either has `_autoremap="true"`. Shown to fail with one `_autoremap` removed. `CMakeLists.txt`: `ament_add_pytest_test`; `package.xml`: `<test_depend>ament_cmake_pytest</test_depend>`.
   - b. `marine_nav_bt_task_navigator/test/test_task_navigator_params.cpp` (gtest, Jazzy only): configure a `TaskNavigator` (subclass in the test to reach the blackboard) on a lifecycle node, and check: with no parameters both ids are `""` on the node and on the blackboard (the empty-id default); with both set, both values reach the blackboard; with one set, configure still succeeds. If `on_configure` cannot run in a test without the full bt_navigator plugin list, the Jazzy agent says so, keeps 3a, and records a bring-up check instead (configure log line "goal checkers: transit '', survey line ''").
4. **Small defects**: none found in the three commits that need a code change now. The end-gate checker's parameter callback has the same two shapes as the follower's (a request rejected on its second parameter leaves the first applied; an integer skips the descriptor's 1000 upper bound): add them to the pending parameter-callback issue draft, not fixed here.
5. **What can be checked here** (Rolling only; Nav2 Jazzy does not build): reading; the trial merge; the six pure `TEST(EndGate, …)` cases from `test_end_gate.cpp` copied into a scratch file with `end_gate.hpp` and built with `g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS -lgtest` (done while planning at `570a3c1`: 6 passed, no warnings; repeat at the merge); the stand-alone tests of parts 1 to 3 (`test_stall_monitor` 24, `test_cursor_scan` 24, `test_path_geometry` 23, `test_plan_cursor` 10) at the merge, to show nothing moved; 3a with `python3 -m pytest`; `git diff --check` on each commit. Not compiled here: `end_gate_goal_checker.cpp`, the plugin cases of `test_end_gate.cpp`, `task_navigator.cpp`, 3b.
6. **For the pull request body: the Jazzy agent builds and runs** (baseline `56898c6`, part 3's merge; lint compared with the baseline, not required clean):
   1. Build `marine_nav_crabbing_path_follower` and `marine_nav_bt_task_navigator` (and what they need) with a named job count; no new warning against the baseline.
   2. `test_end_gate`: all cases pass (6 `EndGate.*`, 5 `EndGateCheckerTest.*`: `DefaultsAndGoalYawGiveTheGate`, `DegenerateGoalOrientationLeavesOnlyTheRadius`, `IntegerYamlValuesAreAccepted`, `InvalidStartupValueFallsBackToTheDefault`, `LiveUpdatesAreValidated`).
   3. `test_run_tasks_goal_checker_ports` and `test_task_navigator_params` pass (or the reason 3b could not be built, and the bring-up line).
   4. `test_crabbing_control`, `test_stall_monitor`, `test_cursor_scan`, `test_path_geometry`, `test_plan_cursor`, `test_avoidance_control`: pass as at the baseline (nothing in them changed).
   5. Whole project test set against the baseline: only the lint cases fail.
   6. Bring-up with ben's configuration (one goal checker, ids unset): the controller_server's one-time "No goal checker was specified … will use only plugin loaded general_goal_checker" WARN appears as before, a FollowPath goal runs, and the navigator logs "goal checkers: transit '', survey line ''".
   7. Plugin load: `EndGateGoalChecker` loads by name (for example the class listed by `ros2 pkg plugins`/pluginlib, or a controller_server started with it as the only goal checker).
   8. `grep`: no configuration in the repository sets `goal_checker_plugins`, the two ids, or `stall.enabled: true` (test fixtures excepted); `cd87de8`, `c47995e`, `570a3c1` are ancestors of the head.
   9. Merge with a merge commit (not squash); afterwards the three are ancestors of `jazzy`.
7. **Pull request** (opened by the host, modelled on #124): targets `jazzy`, `Part of #117 (part 4 of 5)`; `## Decision summary` (no vessel changes: why, with the evidence; field hashes kept; nothing compiled with Nav2 here; merge commit only); the commits table; checked here and how; the list above; behaviour for an unconfigured vessel and how to select the end gate (both ids, spelled as in `goal_checker_plugins`); the end gate's preconditions (goal yaw along the line, identity yaw gives an east gate; straight lines only); the end gate is not exercised by any vessel until #122 is decided; proposed issues; records.

## Files to Change

| File | Change |
|------|--------|
| `marine_nav_crabbing_path_follower/` `end_gate.hpp`, `end_gate_goal_checker.hpp`, `src/end_gate_goal_checker.cpp`, `test/test_end_gate.cpp`, `plugin.xml`, `CMakeLists.txt` | field `cd87de8` (merge) |
| `marine_nav_bt_task_navigator/behavior_trees/run_tasks.xml`, `src/task_navigator.cpp` | field `c47995e` (merge) |
| `marine_nav_crabbing_path_follower/README.md`, `marine_nav_avoidance_controller/README.md`, `marine_nav_bt_task_navigator/README.md` | field `570a3c1` (merge), then corrections (step 2) |
| `marine_nav_bt_task_navigator/test/` (two new files), `CMakeLists.txt`, `package.xml` | navigator tests (step 3) |
| `.agent/work-plans/issue-117/` | plan and progress records |

## Prior Art

Nothing new is built beyond tests and README corrections. The end gate is the field's adaptation of MOOS's slip radius; Nav2's `SimpleGoalChecker` stays the default. The navigator parameters follow `default_deceleration`'s blackboard seeding. Part 3's merge guards and PR body are the model.

## Serves

none (the project keeps no goals or design document).

## Design Picture

No change to the design picture (the project keeps no design document). Who decides a line is finished stays with #122; this part adds an option (the end gate) without selecting it.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Review before behaviour change on vessels | No default changes; the checker loads only when configured; ids default to what the tree passed. Shown by reading and by test 3a. |
| Never document from assumptions | Every README statement checked against merged code and Nav2 Jazzy source; four known-wrong ones corrected. |
| Field history kept | `--no-ff` merge of the field prefix, merge-commit merge on GitHub. |
| Honest verification | Pure end-gate cases and the XML test run here; the rest is the Jazzy agent's numbered list. |
| No scope creep | No refactoring of field code; callback defects go to the existing draft. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | Plan and progress entries ride in the pull request. |
| Others | No | Code import only. |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| READMEs from `570a3c1` | `stall.enabled` default, the abort result on Jazzy, startup validation, the rejection message, the navigator prefix | Yes |
| `run_tasks.xml` goal checker ports | a test that the ports and `_autoremap` chain hold | Yes (3a) |
| Follower README hunks | part 5's `32d6aff` edits the same hunks | No, part 5 (noted in Parts) |
| Vessel configuration selecting the end gate | both ids set, names matching | No, outside this repository; stated in the PR |

## Open Questions

- Proposed (owner approves): add to the pending parameter-callback issue draft the end-gate checker's two items (partial apply of a rejected batch; integer values skip the 1000 upper bound).
- Proposed (owner approves): a comment on #122 that the end gate is now available as one answer (the goal checker accepts a crossing inside a corridor) and is off unless configured.
- None blocking.

## Estimated Scope

Part 4 is one pull request: a clean merge of three commits, three README correction commits, one or two test commits.
