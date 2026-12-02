# Plan: Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo

## Issue

https://github.com/rolker/unh_marine_navigation/issues/117

## Context

Twelve field commits (`466e7b6` to `32d6aff`) on the internal server's `jazzy` are not on GitHub (parts 1 and 2 imported the first four). They are imported as five pull requests to `jazzy`, each a prefix of the field branch merged with GitHub `jazzy`, so the field hashes are kept and the boats' clones can fast-forward later. Imported field code is a draft until reviewed. None of it has run on water.

Owner decisions (2026-11-30, settled): five pull requests (slices 2 and 3 were joined at the part 1 checkpoint); each is a `git merge --no-ff` of a field prefix, never a cherry-pick; each is merged on GitHub with a merge commit, never squashed or rebased; the `.agent/work-plans/issue-117/` records ride in the pull requests.

## Parts

1. DELIVERED: `466e7b6`, cursor scan never reads past the end of the plan. Pull request #121, merged into `jazzy` as `d8677f5` (six review rounds of hardening inputs near NaN and 1e308; this part must not reopen that).
2. DELIVERED: `2f3879e` (`AvoidanceStateSink`), `55aa7b6` (`StallMonitor`, not wired in), `a7f3dbd` (done sentinel is no longer a latch). Pull request #123, merged as `ad45b2a`. It also added the throttled past-the-end INFO log and a bad-pose-on-the-sentinel test.
3. THIS PART: `ccbc9ac` (stall detection wired into the follower), `977d8a1` (the decorator tells the follower when it deviates), then a follow-up commit that makes `stall.enabled` false by default. Detailed below.
4. `cd87de8`, `c47995e`, `570a3c1`: `EndGateGoalChecker`, goal checker selection per FollowPath, READMEs, navigator test.
5. `c90b552`, `6a7a5c9`, `32d6aff`: steering back to the final pose past the end.

Tick each part off in progress.md as its pull request merges. Parts 4 and 5 are re-planned when their turn comes; the notes keep only what they must not lose.

- **Part 4**: the READMEs in `570a3c1` document stall detection with `stall.enabled` default `true` (the parameter table and the "what a boat sees" text, `marine_nav_crabbing_path_follower/README.md` near lines 24 and 166 at the field head) and `marine_nav_avoidance_controller/README.md`. Part 3 makes the default false, so part 4's merge must carry the default-off wording into those READMEs (and say how to turn it on). Also: state in the pull request text that goal checker selection relies on Jazzy's controller_server rejecting an empty `goal_checker_id` when two checkers exist (taken from library messages, not source), make the added navigator parameters test cover the empty-id default, and note that the end gate direction comes from the goal pose yaw (identity yaw gives an east gate).
- **Part 5**: `past_end_speed_factor` 0.5 and `past_end_min_speed_factor` 0.25 are the field defaults; by the same direction as part 3 the factor defaults to 0 (the old zero command) in a follow-up commit, with the field values documented as what the demo sets. 72 % of the field aborts had the cursor on the final segment. After this part, `jazzy` is merged into `rolling` by hand; the Rolling port of the six Nav2 packages is its own issue.

## Approach (part 3)

Direction (owner, settled; the host's proposal "import parts 3 to 5 now with stall detection and past-end steering off by default, leaving the design question #122 open", answered "contine the import"): the field commits keep their hashes; a follow-up commit turns stall detection off by default so no vessel's behaviour changes with this import until #122 (who decides a line is finished) is decided. The field's values for the stall rules stay as the defaults of their own parameters. No refactoring or improvement of field code; a small real defect gets its own small commit; larger points are proposed issues.

### The merge point

Established from the real refs (scratch bare clone of this checkout with the field `jazzy` fetched into a temporary ref, tip `32d6aff` as expected). The field history after `a7f3dbd` is linear: `ccbc9ac`, `977d8a1`, `cd87de8`, `c47995e`, `570a3c1`, `c90b552`, `6a7a5c9`, `32d6aff`; nothing lies between, so `977d8a1` is a clean prefix tip and `a7f3dbd` (already in this branch) is the merge base. Part 3 is `a7f3dbd..977d8a1`: 2 commits, 8 files, +704/-19.

| Commit | Files (lines) |
|---|---|
| `ccbc9ac` abort a stalled goal with `FailedToMakeProgress` | `crabbing_path_follower.h` (+53), `path_geometry.hpp` (+44, `distanceToGo`), `crabbing_path_follower.cpp` (+241), `test_crabbing_control.cpp` (+165), `test_cursor_scan.cpp` (+50); 536+/17- |
| `977d8a1` the decorator tells the primary it is deviating | `avoidance_controller.h`, `avoidance_controller.cpp` (+21, `attachAvoidanceSink`, `reshapeAroundObstacles` made virtual), `test_avoidance_control.cpp` (+134); 168+/2-. Both packages already depend on `marine_nav_utilities`. |

What the code does (read): `computeVelocityCommands` calls `computeVelocityCommandsImpl`, then `checkStall(cmd_vel, goal_checker)` on every return path, outside the exception logger. `checkStall` feeds `StallMonitor` the distance to go (`distanceToGo`, from the same cursor and geometry), the planar command speed, an at-goal flag (geometric test against the final plan pose with the xy tolerance from `goal_checker->getTolerances()`, never `isGoalReached()`, which is stateful) and `avoiding_`; on a verdict it logs one ERROR and throws `FailedToMakeProgress` every cycle while latched. The monitor resets on a new goal (`setPlan`'s `new_line`), on activate and deactivate. Eight parameters `stall.*` are declared with range descriptors, dynamic typing, live callback validation; `stall.enabled` is a separate bool.

### Trial merge (checked while planning)

`git merge-tree --write-tree --name-only HEAD(0c9878c) 977d8a1`: not clean, three files conflict (everything else auto-merges, including the avoidance controller, `path_geometry.hpp` and the header):

1. `test_cursor_scan.cpp`: two `using` blocks side by side. Keep both (`firstNonFinitePosition`, `isFinitePose`, `isFiniteTwist` from part 1 and `distanceToGo`).
2. `test_crabbing_control.cpp`: part 2's `NonFinitePoseOnTheSentinelLeavesTheCursorThere` against the field's stall parameter tests, both appended at the same place. Keep both.
3. `crabbing_path_follower.cpp`, three hunks. This is the real work; resolve it so that part 1's and part 2's guarantees survive:
   - **Wrapper** (`computeVelocityCommands`): the field has `try { cmd_vel = Impl(...) } catch (std::exception)` then `checkStall`; this branch has `return Impl(...)` with a `catch (const ControllerException &) { throw; }` before the `std::exception` catch (no second ERROR for deliberate throws). Keep this branch's two catches, assign to `cmd_vel`, call `checkStall` after the try. A `FailedToMakeProgress` is a `ControllerException`, thrown outside the try, so it is logged once by `checkStall` and by the controller_server, as in the field.
   - **Pose transform** (`computeVelocityCommandsImpl`): the field moved the transform above the early returns (so the stall monitor sees the position on the no-plan and one-pose returns) and ignores its result. What was done: with stall detection on, the transform runs above the early return and sets `cycle_position_` and `cycle_have_pose_` only for a good transform and a finite pose; on the early path (no plan, or a one-pose plan) a failed transform or non-finite pose returns the zero command (no throw) and feeds the monitor no distance to go (`cycle_distance_to_go_` stays NaN). With stall detection off, the early path does no transform and the transform runs at `jazzy`'s place, below the early return. In both modes this branch's `ControllerTFError` (failed transform) and `NoValidControl` (`isFinitePose`, with its message and the comment "Nothing in the follower's state has changed yet this cycle") are thrown only once there is a line to follow, and a throwing cycle does not reach `checkStall`. Also check that the early return's `distanceToGo` call and the `start_segment` seed from part 2 still read `current_segment_` without writing it before the scan accepts its input.
   - **Done return**: keep this branch's comment and throttled INFO (part 2), and add one sentence to the comment and log text: with stall detection enabled, rule 2 ends the goal after `stall.zero_command_timeout_s`; with it off (the default) the goal waits for the goal checker or a re-plan, as before. Do not take the field's shorter comment.
   After resolving, read the whole function once, grep for `current_segment_` assignments (only `setPlan`, `activate`/reset paths and `current_segment_ = scan.segment;` after the scan) and rebuild nothing here (Nav2 absent).

### Steps

1. Fetch: `git fetch git@gitcloud:field/unh_marine_navigation.git '+refs/heads/jazzy:refs/field-import/jazzy'` (read-only server, no remote added; confirm the tip is `32d6aff`); `git merge --no-ff 977d8a1 -m "Merge field commits ccbc9ac, 977d8a1 (part 3 of #117): stall detection wired in, decorator tells the primary it deviates"` with the attribution lines and `Part of #117`; resolve as above, saying in the message how; then `git update-ref -d refs/field-import/jazzy`. Check `git merge-base --is-ancestor 977d8a1 HEAD` and `ccbc9ac`. The merge commit alone still has stall enabled by default: do not stop here.
2. **Default-off commit** (small, right after the merge, own message: "stall.enabled defaults to false until #122 is decided"). The default lives in the declared parameter and nowhere else: no YAML in this repository sets `stall.*` or `FollowPath` (grep: none; the vessels' controller_server parameter files are in other repositories, which this part cannot see). Changes, all in the follower package:
   - `crabbing_path_follower.h`: `std::atomic<bool> stall_enabled_{true}` becomes `{false}`.
   - `crabbing_path_follower.cpp`: the declaration `rclcpp::ParameterValue(true)` becomes `false`; the descriptor text says it is off by default and why (the design issue #122); the startup branch for a non-bool value now warns "keeping false" and stores false; the `kStallTunables` values (30 s, 10 m, 5 s, 0.05 m/s, 120 s, 30 s, 2 s) are NOT touched.
   - `test_crabbing_control.cpp`: `StallParamsAreDeclaredWithRangesAndAcceptIntegers` expects `stall.enabled` false (the other values unchanged, still pin the field values); `FollowerStallTest::SetUp` adds `rclcpp::Parameter("FollowPath.stall.enabled", true)` to its `makeNode` list so the field's stall tests (`PastTheEndAndOffToTheSide...`, new goal / same-goal re-issue, gap restart, sideways drift rule 1, avoiding pauses, live validation) keep testing the enabled monitor; `DisabledNeverThrows` becomes the opposite pair: a fixture built WITHOUT the parameter never throws over the same scenario (the default-off test, it must also keep the goal checker unqueried), and a live `set_parameter(stall.enabled, true)` in that fixture makes it throw. Add a short helper rather than a second fixture class if it keeps the diff small.
   - `test_avoidance_control.cpp` does not touch the parameter (fake primary); no change expected, confirm by grep.
   - Docs: no README for the follower exists on this branch yet (part 4 brings it), so nothing to edit here; the pull request text and part 4's note carry the wording. The parameter description string is the only user-facing text.
   - How a user (the demo) turns it on: in the controller_server parameter file of the vessel, `FollowPath: {stall.enabled: true}` (the plugin's name; the field's other eight `stall.*` values then apply as declared, override only to tune), or live on a running server with `ros2 param set /controller_server FollowPath.stall.enabled true` (the callback accepts only a bool, logs the change, and the monitor starts clean since a disabled monitor is held cleared). The pull request says this, and that the Ocean Discovery Day setup must set it explicitly to get the field behaviour back.
3. **Deferred suggestions taken up** (each its own small commit unless noted; all tests are pure and run here):
   a. `StallMonitor`: `zero_command_s_` is not cleared on a nonzero command during an avoidance or at-goal hold (stale time trips rule 2 on the first cycle after the hold). A real small defect in the wired path; one-line fix and a pure test in `test_stall_monitor.cpp`. Not a policy choice.
   b. `StallMonitor`: reject non-finite timestamps before any state change (a NaN `now_s` clears a latched verdict; repeated +Inf gives a NaN dt). Now reachable from the wiring (`clock_->now()` is finite in practice, so this is defensive), but small and pure; with a test.
   c. `StallConfig` validation: check, not add. The wiring validates at configure and in the live callback (positive for the timeouts, zero allowed for `min_command_speed`), which covers `<= 0`. Verify NaN: `rclcpp` range-checks only doubles, and NaN passes a `<`/`>` comparison, so confirm `as_number`/`update` use `isfinite`; if a NaN startup or live value gets through, that is a small defect for a commit with a test; if not, record it as covered. The monitor class itself stays unvalidated (no change).
   d. `test_stall_monitor.cpp` `TheLastMetresStillCountAsProgress`: run it past `progress_window_s` with a drop under 10 m but at least half of what is left, so removing the half-of-what-is-left clause fails it. Test only; run here to see it fail with the clause stubbed out.
   e. `path_geometry.hpp` `scanForward` comment: the follower clamps with `std::min(current_segment_, segment_count - 1)` itself before calling, so "relies on this" should say that. Comment only.
   f. `avoidance_state_sink.hpp` contract: `setAvoiding(false)` on deactivate runs on the lifecycle thread (after the action server stops), the per-cycle call on the control thread; state the ordering, which `977d8a1`'s `deactivate` and `attachAvoidanceSink` now make checkable against the real decorator (read `avoidance_controller.cpp` lines ~272-340 and ~429-432 at the field head). Comment only.
   g. F1, the past-the-end INFO throttle is a static per call site, shared by every follower instance in one process: replace `RCLCPP_INFO_THROTTLE` with a per-instance timestamp member (header change, the log text sentence from the merge step kept). Log-only, no control effect, a small separate commit.
4. **Deferred suggestions left out, with reasons** (policy, not defects, and they belong to #122 whose owner-decision they are; the pull request lists them so #122 can pick them up, and a comment on #122 is proposed to the owner):
   - Rule 1's reference only ratchets down (a 0 or tiny reference after a near arrival makes later progress impossible; a lengthened same-goal plan; the fixed 0.33 m/s closure against 1 to 4 m/s currents; re-seeding and a speed-relative threshold).
   - Window one sample early and mixed `>`/`>=` (timing semantics the field tuned; changing them moves the 30 s / 5 s behaviour the demo had).
   - `avoiding` checked before `at_goal` (precedence is a decision; the decorator does not stop for traffic today).
   - Done declared on the along-track projection alone (the very question of #122).
   - The wiring hazards: a goal re-sent inside `stall.restart_gap_s` inherits a latched verdict unless reset (the BT retry waits 5 s, longer than the 2 s gap, and `setPlan` resets on a moved goal; documented, not changed); a `NoValidControl` streak clears the timers (stated above); time is taken from the node clock `clock_->now()`, not the pose stamp (already how the field wired it; confirm in the diff, so this one is resolved by the import).
   - The old part-3 notes: the field evidence (65 h unattended, 971 aborts, 967 on rule 1, cause unidentified) is the reason for default-off and goes in the pull request; the second definition of "at goal" (recomputed from `getTolerances()`, deliberately not `isGoalReached()`) is stated as a known property; `failure_tolerance` of the boats is in vessel configuration outside this repository, so it cannot be checked here (a boat with 0 aborts at the first verdict with `FAILED_TO_MAKE_PROGRESS`, above 0 after the tolerance with `PATIENCE_EXCEEDED`; the verdict is thrown every cycle while latched), moot while default-off, to be checked by whoever enables it.
   - The trailing repeated pose / zero-length segment goes to #118 (already posted).
5. Larger points found while reading the diff become proposed issues for the owner (title and a few lines in the report), not code.
6. **What can honestly be checked here** (Ubuntu 26.04, ROS 2 Rolling only; Nav2 has no Rolling release, so `marine_nav_crabbing_path_follower`, the avoidance controller and `test_crabbing_control`/`test_avoidance_control` do not build): reading; the conflict resolution; `g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS` runs of the tests that need no Nav2: `test_stall_monitor` (HEAD: 19 cases; plus the new cases of 3a, 3b, 3d, and each shown to fail without its fix), `test_cursor_scan` (now with `distanceToGo` cases; needs only the geometry_msgs headers Rolling has, as in parts 1 and 2), `test_path_geometry`, `test_plan_cursor`; and `g++ -fsyntax-only` of `avoidance_state_sink.hpp` with a derived class. Not checkable here: the merged `crabbing_path_follower.cpp`, `avoidance_controller.cpp`, and every gtest that constructs a follower.
7. **For the pull request body: what the Jazzy agent must build and run** (host copies this list; baseline `ad45b2a`, all gtests pass, ament lint fails widely at 1613 cases and uncrustify crashes on `task_navigator.h`, so lint is compared with the baseline, not required clean):
   1. Build the packages up to `marine_nav_crabbing_path_follower` and `marine_nav_avoidance_controller` (and `marine_nav_utilities`), with a named job count; confirm the merged `crabbing_path_follower.cpp` compiles with no new warnings against the baseline.
   2. `test_stall_monitor`: all cases pass (19 plus this part's new ones).
   3. `test_cursor_scan`, `test_path_geometry`, `test_plan_cursor`: pass.
   4. `test_crabbing_control`: pass, and in the log these show as run and passing: `FollowerStallTest.PastTheEndAndOffToTheSideFailsAfterTheZeroCommandTimeout`, `ANewGoalClearsTheVerdictAndASameGoalReissueDoesNot`, `AGapBetweenCyclesRestartsTheMonitor`, `SidewaysDriftNextToTheLineTripsRule1`, `AvoidingPausesTheRules`, `StallParamsAreLiveAndValidated`, `CrabbingControlTest.StallParamsAreDeclaredWithRangesAndAcceptIntegers` (expects `stall.enabled` false). These show the stall wiring works (enabled by parameter).
   5. The same file shows that with `stall.enabled` false the follower behaves as before this part: the default-off test (no parameter set: no verdict over the 2026-10-22 scenario, goal checker never queried), the part 1 and part 2 tests unchanged and passing (`FollowerDoneTest.*` including `NonFinitePoseOnTheSentinelLeavesTheCursorThere`, which pins that the merge kept the local `start_segment` seed and the bad-input throws), and `test_crabbing_control`'s existing non-stall cases.
   6. `test_avoidance_control`: pass, including the new sink cases (one `setAvoiding` per cycle before the primary computes, cleared on deactivate, a primary without the interface still works).
   7. Run the whole project test set and compare with the baseline: the failing set must be the lint cases only, no new failure.
   8. Check by grep on the merged tree that no file in the repository sets `stall.enabled` to true (no YAML does), and that the merge commit and the follow-up commits keep `ccbc9ac` and `977d8a1` as ancestors.
   9. Merge with a merge commit (not squash); afterwards `ccbc9ac` and `977d8a1` are ancestors of `jazzy`.
8. **Pull request** (opened by the host): targets `jazzy`, says `Part of #117`; lists `ccbc9ac`, `977d8a1`, the default-off commit and the others; says the conflict resolution and the bad-pose consequence; says stall detection is off by default and how to turn it on; the field evidence and the left-out items for #122; not run on water; level-2 `## Decision summary` heading; the records in `.agent/work-plans/issue-117/` ride in it.

## Files to Change

| File | Change |
|------|--------|
| `marine_nav_crabbing_path_follower/include/.../crabbing_path_follower.h`, `src/crabbing_path_follower.cpp` | stall wiring, `stall.*` parameters, `checkStall` (field `ccbc9ac`; conflict resolved in the merge); `stall_enabled_` and the declared default false (follow-up); per-instance INFO throttle (follow-up) |
| `marine_nav_crabbing_path_follower/include/.../path_geometry.hpp` | `distanceToGo` (field); `scanForward` comment (follow-up) |
| `marine_nav_crabbing_path_follower/src/stall_monitor.cpp` | `zero_command_s_` cleared on a nonzero command during a hold; non-finite timestamps rejected (small follow-ups) |
| `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp`, `test_cursor_scan.cpp` | field stall and `distanceToGo` tests (both conflicts keep both sides); `FollowerStallTest` enables the parameter; default-off test |
| `marine_nav_crabbing_path_follower/test/test_stall_monitor.cpp` | new cases for the two monitor fixes; `TheLastMetresStillCountAsProgress` tightened |
| `marine_nav_avoidance_controller/include/.../avoidance_controller.h`, `src/avoidance_controller.cpp`, `test/test_avoidance_control.cpp` | sink lookup and per-cycle `setAvoiding` (field `977d8a1`) |
| `marine_nav_utilities/include/marine_nav_utilities/avoidance_state_sink.hpp` | contract wording on threads (follow-up) |
| `.agent/work-plans/issue-117/` | plan and progress records |

## Prior Art

Nothing new is being built beyond small follow-up commits. The change is existing field code brought in by merge. Prior art: parts 1 and 2's resolutions (the local `start_segment` seed, throwing instead of steering from (0,0)) which the conflict resolution preserves; the part 2 INFO log and `FollowerDoneTest` harness; `declare_parameter_if_not_declared` and the follower's other live tunables, which the stall parameters already follow. For default-off: the parameter's declared default is the existing mechanism, the same one `past_end_speed_factor` will use in part 5.

## Serves

none (the project keeps no goals or design document).

## Design Picture

No change to the design picture (the project keeps no design document). The open design question, who decides a line is finished, stays with issue #122.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Review before behaviour change on vessels | Stall detection ships off by default, so no vessel changes with this import; the demo enables it explicitly. The imported diff is reviewed as a draft before merge. |
| Parts 1 and 2 guarantees survive | The conflict resolution keeps the checked transform, the finite-pose throw and the local `start_segment` seed; pinned by existing tests. |
| Field history kept | `--no-ff` merge of the field prefix; merge-commit merge on GitHub; the default change is a separate commit, so the field commits stay recognisable. |
| Honest verification | Jazzy cannot be built here; the Jazzy agent's numbered list is the gate; pure tests run here. |
| No scope creep | Policy points go to #122; only small real defects get a commit. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | Plan and progress entries ride in the pull request. |
| Others | No | Code import only. |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| `stall.enabled` default to false | the follower's stall tests (enable it), the field's test of the declared default, the descriptor text | Yes |
| `stall.enabled` default to false | the READMEs of `570a3c1` (part 4) say `true` | No, part 4 (noted in the Parts list) |
| the computeVelocityCommands wrapper / transform order | part 1's error handling, part 2's sentinel seed | Yes (conflict resolution) |
| `reshapeAroundObstacles` virtual, sink in the decorator | the decorator README (part 4) | No, part 4 |
| Vessel configuration (controller_server YAML, `failure_tolerance`) | the demo must set `FollowPath.stall.enabled` | No, outside this repository; stated in the pull request |

## Open Questions

- Policy items left out for #122 (step 4): shall a comment listing them be posted on #122, as was done for #118? (Proposed.)
- Proposed issue, for the owner: "Stall verdict is thrown every cycle while latched; check what failure_tolerance a boat needs" (title; a few lines on 0 versus above 0 and the PATIENCE_EXCEEDED result), to be opened when someone enables stall detection on a vessel, not now.
- None blocking otherwise.

## Estimated Scope

Five pull requests; parts 1 and 2 delivered; part 3 is one pull request: a merge of two commits with one hand-resolved file and two keep-both files, the default-off commit, and up to seven small follow-ups (3a to 3g), each its own commit.
