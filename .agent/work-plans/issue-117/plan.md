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
4. DELIVERED: `cd87de8` (`EndGateGoalChecker`), `c47995e` (goal checker per FollowPath), `570a3c1` (READMEs), then README corrections and the navigator tests. Pull request #125, merged as `991cfe4` on 2026-12-03.
5. THIS PART: `c90b552`, `6a7a5c9`, `32d6aff`: steering back to the final pose past the end, a decorator test, the README section. `past_end_speed_factor` 0.5 and `past_end_min_speed_factor` 0.25 are the field defaults; by the same rule as part 3 the factor defaults to 0 (the old zero command) in a follow-up commit, field values documented. Three conflicted files (verified with `git merge-tree --write-tree HEAD 32d6aff`): the follower README (`32d6aff` edits hunks part 4 corrected; keep part 4's corrections), `src/crabbing_path_follower.cpp` (past-the-end branch) and `test/test_crabbing_control.cpp`. Detailed below. After part 5, `jazzy` is merged into `rolling` by hand; the Rolling port of the six Nav2 packages is its own issue.

Tick each part off in progress.md as its pull request merges.

## Approach (part 5)

### What part 5 is (from the real refs)

Field remote fetched here as `field` (`git@gitcloud:field/unh_marine_navigation.git`, read-only use; added to this checkout, reachable). Tip `32d6aff`. Field history after `570a3c1` is linear (`c90b552` -> `6a7a5c9` -> `32d6aff`), so the field tip is the whole of part 5 and `570a3c1` (in `jazzy` since `991cfe4`) is the merge base. `570a3c1..32d6aff`: 3 commits, 11 files, +1457/-42.

| Commit | Files |
|---|---|
| `c90b552` steer back to the final pose past the end | `path_geometry.hpp` (+64: `pastEndSpeedFraction`, `pastEndSteering`), `crabbing_path_follower.h` (+23), `src/crabbing_path_follower.cpp` (+147: two tunables, validation in the parameter callback, `pastEndCommand`, `past_end_active_` log latch), `test/test_past_end.cpp` (new, 725), `test/test_crabbing_control.cpp` (13 -> 15 controls, stall tests now steer), `CMakeLists.txt` |
| `6a7a5c9` decorator test | `marine_nav_avoidance_controller/test/test_wraps_crabbing_follower.cpp` (new, 294), `CMakeLists.txt`, `package.xml` (test dependency on the follower), README (+8) |
| `32d6aff` README section | `marine_nav_crabbing_path_follower/README.md` (about 119 changed lines) |

Trial merge `git merge-tree --write-tree` against `HEAD` (`1649876`): three conflicted files (re-checked at `5d1a66f`): `marine_nav_crabbing_path_follower/README.md` (four hunks: End of the path; What a boat sees / stall bullets; the end gate's "not done" paragraph; Tests), `src/crabbing_path_follower.cpp` (the `scan.done` branch) and `test/test_crabbing_control.cpp` (fixture split, below). Everything else merges clean, including the follower's `.h`/`CMakeLists.txt` that part 3 touched. Parts 1 to 4 code is not touched by the field commits except the follower's `computeVelocityCommandsImpl` done branch, the one place behaviour changes.

### What it changes, and the default-off rule

The merge as the field wrote it changes a vessel: where the follower commanded zero past the end of the path, it now steers back to the final pose at `past_end_speed_factor` 0.5 of the path speed (floor `past_end_min_speed_factor` 0.25), live on every Jazzy vessel running this follower (ben, vrx). By part 3's rule (owner, until #122 is decided) that stays off: a follow-up commit makes `past_end_speed_factor` default to 0, which is exactly today's command (`pastEndCommand` returns the untouched zero twist when `!(speed_factor > 0)`, before any heading or speed is set, with no visualization publish; plan review of part 4, answer 5). `past_end_min_speed_factor` keeps 0.25 (it is capped to the factor, so inert at 0, and the validation `> 0` stays). Remaining differences at the default: two new marine_control panel controls (set 13 -> 15), two declared parameters, and two INFO lines past the end, each on a per-instance timer: HEAD's "commanding zero until the goal checker, a re-plan or (with stall.enabled) the stall monitor ends the goal" (once per 10 s per instance) and the field's "back alongside segment ... following the path" (fires at factor 0 as well, since `past_end_active_` is set before the factor test). The PR says so. Say so in the PR.

### Steps

1. **Merge** (part 3's and part 4's guards): clean tree; `PRE=$(git rev-parse HEAD)`; `git fetch field jazzy` (or the URL into `refs/field-import/jazzy`); confirm the tip is `32d6aff…` and `570a3c1` is its ancestor; `GIT_EDITOR=true git merge --no-ff 32d6aff… -m "Merge field commits c90b552, 6a7a5c9, 32d6aff (part 5 of #117): steer back to the final pose past the end"` with a body (`Part of #117`, the README conflict resolved keeping part 4, attribution lines). The three conflicts are resolved by hand per step 2; on any other failure `git merge --abort`. Afterwards `HEAD^1` = `$PRE`, `HEAD^2` = `32d6aff…`, `c90b552` and `6a7a5c9` ancestors, `git grep -nE '^(<<<<<<<|>>>>>>>)'` empty; delete `refs/field-import/jazzy` on every path.
2. **Conflict resolution** (the merge commit).
   - `src/crabbing_path_follower.cpp`, `scan.done` branch: take the field's `return pastEndCommand(...)` path (factor 0 returns the untouched zero twist, plan review finding 3). Both past-end logs use per-instance timers, never `RCLCPP_INFO_THROTTLE` (its throttle state is per call site, shared across instances, which HEAD's `last_past_end_log_s_` fixed): HEAD's `last_past_end_log_s_` is kept for the "commanding zero ..." line (reworded where steering is on), and the field's "back alongside segment" log gets its own per-instance member timer (`last_back_alongside_log_s_`, header). `past_end_active_` stays as the field wrote it.
   - `test/test_crabbing_control.cpp`: keep HEAD's `FollowerDoneTest` (stall off) / `FollowerStallTest : FollowerDoneTest` (stall on) split, `StallIsOffByDefaultAndNeverThrows` and `EnablingStallLiveMakesItThrow`. The field's drifting-back cases stay where HEAD put them (`FollowerDoneTest`) with `past_end_speed_factor` set explicitly where they expect the 0.25 floor; the field's two new controls (15) test expectation kept.
   - README conflict (four hunks). Part 4's corrections win wherever they cover the same fact; the field's past-end content is added on top, restated for the default-off state:
   - End of the path: the field's new section (heading, speed, not a latch, ending it, logs) with part 4's `stall.enabled` and progress-checker paragraph, rewritten after the commit below to say that steering is off by default.
   - What a boat sees: keep part 4's "With `stall.enabled` true" and "With it false" blocks; add the field's past-end bullets, dropping the field's `failure_tolerance` wording (rule 2 plus `failure_tolerance`, `35-40 s` text) that part 4 corrected: abort is at the first verdict, 105.
   - End gate "not done" paragraph: field's "the follower then steers it back to the line's final pose ... closes on" merged into part 4's "something else must end that goal"; re-wrap the over-long line the field's hunk leaves.
   - Tests: the field's list plus part 4's `FollowerDoneTest` wording (no "done latch").
3. **Default-off commit** (code): `kTunables` default of `past_end_speed_factor` 0.5 -> 0.0 (the declare uses `kTunables`, and `read_validated` sees the declared value) and the header's `std::atomic<double> past_end_speed_factor_{0.5}` -> `{0.0}`; the field's comments that say "default" adjusted. Tests that assumed steering by default now set `past_end_speed_factor` 0.5 explicitly: `test_past_end`'s fixture (and the `ParamsAreDeclaredLiveAndValidated` default check, now 0.0), `test_crabbing_control`'s cases that expect the floor speed (`PastTheEndSteersBackAndAStuckBoatTripsRule1` in `FollowerStallTest`; `DriftingBackAlongsideTheLineReEngages` and `...OnAMultiSegment...` in `FollowerDoneTest`, where HEAD put them), and `test_wraps_crabbing_follower`'s node parameter overrides (a plan review finding on part 4, finding 8). `PastTheEndWithSteeringOffFailsAfterTheZeroCommandTimeout` no longer needs its explicit 0.0 set but keeps it harmlessly. No new near-duplicate test: HEAD's `FollowerDoneTest.StallIsOffByDefaultAndNeverThrows` already asserts an exact zero twist past the end with stall off and the default factor; fold in `EXPECT_DOUBLE_EQ` on the factor's declared default (0.0), so the default-off guarantee fails if the default is 0.5.
   - `test_past_end` and HEAD's stall-off gating (d26288b computes `cycle_distance_to_go_` only when `stall_on`, otherwise NaN): without a change the harness's own `StallMonitor`, fed from `distanceToGoThisCycle()`, never sets a rule-1 reference, so the four closed-loop "no verdict" tests pass vacuously and the orbit and not-converging rule-1 tests and the `distanceToGoThisCycle()` checks fail. Host decision (owner may veto): both profiles in `test_past_end` run with `FollowPath.stall.enabled` true, so the distance is computed as in the field; plus a guard that fails when `distanceToGoThisCycle()` is NaN in a case that checks for a verdict (or for "no verdict"), so it cannot pass vacuously again. Undo path if vetoed: compute the distance in the test harness from `distanceToGo(...)` and the cursor (one test-file change).
4. **README default-off commit**: the parameter table says default `0.0` (steering off) with "field value 0.5" and "to turn it on" (`FollowPath: {past_end_speed_factor: 0.5}` under `controller_server.ros__parameters`, or `ros2 param set /controller_server FollowPath.past_end_speed_factor 0.5`) and that it stays off until #122 is decided; the speed table says "when switched on at the field defaults"; the End-of-path intro states what happens by default (zero command, part 4's text) and what happens when on. Stall off with steering on: say plainly that an orbit is not ended by anything but the goal checker or a re-plan, since the progress checker is satisfied by a moving boat (rule 1 needs `stall.enabled`); check that claim: it holds for an orbit radius above about 0.25 m with ben's 0.5 m `SimpleProgressChecker`, and a sub-0.5 m echoboat circle is close to that. The field's "Rule 2 normally does not fire past the end any more" and "ended by stall rule 1" are qualified as true only with `stall.enabled` and steering on. `marine_nav_avoidance_controller/README.md` (field `6a7a5c9` text "the follower keeps steering back to the final pose") is restated: true only with the factor set, as the decorator test does. Also fold in the owner's two part 4 follow-ups: the identity-orientation note (follower README, "The goal pose's orientation must point along the line", ~194-201) says a due-north or due-south line also ends early (with yaw 0, east gate: at or east of a N-S line the boat is past the gate and counts as reached up to `corridor_half_width` short of the end), and "longer west-north-west or west-south-west" means a start offset above `corridor_half_width`, any heading up to north (`end_gate.hpp:54-56`); and re-wrap the two long lines (`marine_nav_bt_task_navigator/README.md:52`, follower README `:258`, numbers as of `1649876`).
5. **Check each README statement against the code** (principle: never document from assumptions): the field's claims in the new section against `pastEndCommand` and `path_geometry.hpp` (heading loop, cos law with floor, no crab angle, PID not run, logs, 4.8 m and 0.45 m/s numbers: turning radius = speed / yaw rate, 2.5 / 0.52 = 4.8 m; echoboat 0.45 / 1.0 to 1.5 stays under 0.5 m), the stall-threshold claim (`stall.min_command_speed` 0.05, so the floor 0.25 x speed > 0.05 for speed > 0.2 m/s), `bindCrabbingControls` count (15), and that startup > 1 fails loudly (descriptor) while an integer above 1 is accepted by the same known gap as part 4's wording. Wrong ones are fixed in the README commit with the evidence in the message.
6. **What can be checked here** (deadpool is Jazzy with Nav2 installed, unlike part 4's machine): build first with `cd /home/roland/project11/worktrees/issue-project11-rolker-unh_marine_navigation-117 && MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to marine_nav_crabbing_path_follower marine_nav_avoidance_controller marine_nav_bt_task_navigator`, then `./test.sh --parallel-workers 2 --packages-select marine_nav_crabbing_path_follower marine_nav_avoidance_controller marine_nav_bt_task_navigator` (optionally `--ctest-args -R <test>`); always `build.sh` before `test.sh`, because `test.sh` runs an uncounted `colcon build` when `core_ws/install` is missing. Baseline: build and test at `991cfe4` first (a throwaway worktree of `991cfe4`), keep both logs in the session scratchpad, and compare the warning count and the failing-test list with the head; no new warning; `colcon test`-equivalent runs of `test_past_end`, `test_crabbing_control`, `test_wraps_crabbing_follower`, `test_stall_monitor`, `test_end_gate`, `test_cursor_scan`, `test_path_geometry`, `test_plan_cursor`, `test_avoidance_control`, the navigator's pytest and gtest; the whole project test set against the baseline (only lint cases may fail, compared with the baseline, not required clean). Before the default-off commit (and after the `stall.enabled` profile change to `test_past_end`), run `test_past_end` and `test_wraps_crabbing_follower` as the field wrote them, to see the field's claims hold (closed loops at 10 m/s and 2 m/s converge, the orbit trips rule 1); without the profile change `test_past_end` is expected to fail or pass vacuously on HEAD's stall-off gating, which says nothing against the field; after it, with factor 0.5 set in the tests the same cases pass, and the default case commands exact zero. Stall-off and past-end-off behaviour byte-identical to `jazzy`: compare one `computeVelocityCommands` sequence past the end and on the path between `991cfe4` and the head (the part 3 run is the model). Whatever cannot be built, the part 4 convention applies: listed for the Jazzy bring-up agent.
7. **Pull request** (opened by the host, modelled on #125): targets `jazzy`, `Part of #117 (part 5 of 5)`; Decision summary (steering is off by default so no vessel changes; field hashes kept; evidence; merge commit only); commits table; what was checked here, with numbers; how to turn steering on, with the field values; proposed issues. Parts 1 to 5 done: after the merge the issue's closing keywords apply; `jazzy` is merged into `rolling` by hand (Parts item 5), and the Rolling port is its own issue.

## Files to Change

| File | Change |
|------|--------|
| `marine_nav_crabbing_path_follower/` `path_geometry.hpp`, `crabbing_path_follower.h`, `src/crabbing_path_follower.cpp`, `test/test_past_end.cpp`, `test/test_crabbing_control.cpp`, `CMakeLists.txt` | field `c90b552` (merge; `.cpp` and `test_crabbing_control.cpp` conflicts resolved, per-instance log timers), then default 0, `stall.enabled` in `test_past_end` profiles with a NaN guard (step 3) |
| `marine_nav_avoidance_controller/test/test_wraps_crabbing_follower.cpp`, `CMakeLists.txt`, `package.xml`, `README.md` | field `6a7a5c9` (merge), then the factor set to 0.5 in the test, README restated (step 4) |
| `marine_nav_crabbing_path_follower/README.md` | field `32d6aff` (merge, conflict resolved), then default-off wording, identity-orientation note, line re-wrap |
| `marine_nav_bt_task_navigator/README.md` | one line re-wrapped (`:52`) |
| `.agent/work-plans/issue-117/` | plan and progress records |

## Prior Art

Nothing new is built. The field adapts what Nav2's pure-pursuit controllers do (clamp the look-ahead to the final pose and keep steering until the goal checker succeeds). Parts 3 and 4's merge guards, default-off rule and PR body are the model; `stall.enabled` false is the precedent for a switch that ships off.

## Serves

none (the project keeps no goals or design document).

## Design Picture

No change to the design picture (the project keeps no design document). Who decides a line is finished stays with #122; past-end steering is another answer to what a boat does after the end, switched off like the stall monitor.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Review before behaviour change on vessels | The field default (0.5) is switched to 0 in a follow-up commit; a test pins that the default is the exact zero command. |
| Never document from assumptions | Every README statement checked against `pastEndCommand`, `path_geometry.hpp` and the parameter code; part 4's corrections kept through the conflict. |
| Field history kept | `--no-ff` merge of the field tip, merge-commit merge on GitHub. |
| Honest verification | Built and run on Jazzy here; the baseline comparison and what is not covered are stated. |
| No scope creep | No refactoring of field code; the two README follow-ups ride because the same text is edited. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | Plan and progress entries ride in the pull request. |
| Others | No | Code import only. |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| `past_end_speed_factor` default to 0 | `kTunables`, the header initial value, the field tests that assume 0.5, the README table and speed table, the PR's turn-on instructions | Yes (steps 3, 4) |
| Follower README hunks | part 4's corrections, kept through the conflict | Yes (step 2) |
| HEAD's stall-off gating of `cycle_distance_to_go_` | `test_past_end` profiles (`stall.enabled` true) and a NaN guard | Yes (step 3) |
| `.cpp` past-end logs | per-instance timers for both, no `RCLCPP_INFO_THROTTLE` | Yes (step 2) |
| The `bindCrabbingControls` count (15) | the marine_control panel layout, if a platform lists controls explicitly | No: stated in the PR, outside this repository |
| `marine_nav_avoidance_controller` test dependency on the follower | `package.xml` (in the field commit) | Yes (merge) |

## Open Questions

- Proposed (owner approves): the past-end behaviour and the end gate are the two ways a boat that overshoots is dealt with once stall detection is off; add a comment on #122 listing steering back as an option, off unless `past_end_speed_factor` is set.
- None blocking.

## Estimated Scope

Part 5 is one pull request: a merge of three commits with three conflicted files (README, follower `.cpp`, control test), a default-off code commit with its test updates, and one README commit.
