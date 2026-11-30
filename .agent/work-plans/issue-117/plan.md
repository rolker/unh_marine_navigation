# Plan: Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo

## Issue

https://github.com/rolker/unh_marine_navigation/issues/117

## Context

Twelve field commits (`466e7b6` to `32d6aff`) on the internal server's `jazzy` are not on GitHub. They are imported as five pull requests to `jazzy`, each a prefix of the field branch merged with GitHub `jazzy`, so the field hashes are kept and the boats' clones can fast-forward later. Imported field code is a draft until reviewed. None of it has run on water.

Owner decisions (2026-11-30, settled): five pull requests (slices 2 and 3 were joined at the part 1 checkpoint); each is a `git merge --no-ff` of a field prefix, never a cherry-pick; each is merged on GitHub with a merge commit, never squashed or rebased; the `.agent/work-plans/issue-117/` records ride in the pull requests.

## Parts

1. DELIVERED: `466e7b6`, cursor scan never reads past the end of the plan. Pull request #121, merged into `jazzy` as `d8677f5` (after six review rounds of hardening inputs near NaN and 1e308; this part must not reopen that).
2. THIS PART: `2f3879e` (`AvoidanceStateSink`), `55aa7b6` (`StallMonitor`, not wired in), `a7f3dbd` (done sentinel is no longer a latch). Detailed below.
3. `ccbc9ac`, `977d8a1`: stall detection wired in
4. `cd87de8`, `c47995e`, `570a3c1`: `EndGateGoalChecker`, goal checker selection per FollowPath, READMEs, navigator test
5. `c90b552`, `6a7a5c9`, `32d6aff`: steering back to the final pose past the end

Tick each part off in progress.md as its pull request merges. Parts 3 to 5 are re-planned when their turn comes; the notes below only keep the issue review's findings with their slice.

- **Part 3**: put the stall defaults (`stall.enabled` true, 30 s / 10 m progress rule, 5 s zero-command rule) in front of the owner with the field evidence (65 h unattended, 971 FollowPath aborts, 967 on stall rule 1, cause not identified). Check the boats' `failure_tolerance`, since the stall verdict is thrown every cycle while latched (`crabbing_path_follower.cpp` near line 926 at the field head). Note the second definition of "at goal" (recomputed from `getTolerances()` rather than `isGoalReached()`) and that the end gate direction comes from the goal pose yaw (identity yaw gives an east gate). It is also where a boat sitting past the end on zero commands gets aborted instead of waiting (see part 2's note on that).
- **Part 4**: state in the pull request text that goal checker selection relies on Jazzy's controller_server rejecting an empty `goal_checker_id` when two checkers exist (taken from library messages, not source), and make the added navigator parameters test cover the empty-id default.
- **Part 5**: put `past_end_speed_factor` 0.5 and `past_end_min_speed_factor` 0.25 in front of the owner (old behaviour is a zero command, factor 0; 72 % of the aborts had the cursor on the final segment). After this part, `jazzy` is merged into `rolling` by hand; the Rolling port of the six Nav2 packages is its own issue.

## Approach (part 2)

Part 1's approach (merge of `466e7b6`, trial merge, review, g++ run of `test_cursor_scan`) is done; its record is in progress.md.

Scratch bare clone with the field refs: `/tmp/claude-1000/-home-roland-project11/42151452-c5e7-474d-8f77-e1082cca8d23/scratchpad/import/unh_marine_navigation.git` (refs `refs/remotes/gitcloud/jazzy`, `origin/jazzy`, `origin/rolling`). gitcloud is read-only and is not added as a remote. If the scratch clone is gone, re-make it from `git@gitcloud:field/unh_marine_navigation.git` branch `jazzy`.

**Fetching** (checked 2026-11-30): `git fetch <path> <hash>` fails ("couldn't find remote ref") because the bare clone does not advertise raw hashes. Fetch the ref into a temporary local ref instead, `git fetch <path> refs/remotes/gitcloud/jazzy:refs/scratch/gc`, then merge by hash, then `git update-ref -d refs/scratch/gc`. No remote is added. The three commits are `jazzy`'s next three after `466e7b6` (`git log --reverse 466e7b6..refs/scratch/gc`: `2f3879e`, `55aa7b6`, `a7f3dbd`, then `ccbc9ac`), so `a7f3dbd` is the prefix tip.

### Trial merge (`git merge-tree --write-tree --name-only HEAD a7f3dbd`, HEAD = `2c84141` on `d8677f5`)

Exactly one file conflicts: `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp`, one hunk in `computeVelocityCommandsImpl`, at the bounded backward re-localisation. `CMakeLists.txt` (`test_stall_monitor` target, then `tf2_ros`/`nav2_core`/`nav2_costmap_2d` for `test_crabbing_control`), `package.xml`, `test_crabbing_control.cpp` and the rest auto-merge. The utilities header, `stall_monitor.*` and `test_stall_monitor.cpp` are new files.

The textual conflict is only a comment line and the guard: part 1 has `int start_segment = current_segment_; if (start_segment > 0) {` (local, committed only after the scan accepts the input), `a7f3dbd` has `if (current_segment_ > 0) {` plus a rewritten comment. The semantic conflict is larger and is NOT shown by git. `a7f3dbd` replaces the early return at the top of the function with

```
if (current_segment_ < 0 || segment_count == 0) return cmd_vel;
if (current_segment_ >= segment_count) current_segment_ = segment_count - 1;   // member write
```

That member write happens before the TF transform and before the `isFinitePose` check, so a cycle that ends in `ControllerTFError` or in the bad-input `NoValidControl` would leave the cursor stepped off the sentinel. That breaks part 1's guarantee (no member state changes on a cycle that ends in a bad-input `NoValidControl`; the cursor is committed only after the scan accepts the input).

### Resolution (decided; the implementer applies it while resolving the conflict)

1. Keep the early return as `a7f3dbd` has it (`current_segment_ < 0 || segment_count == 0`): no member write.
2. Do not write `current_segment_` at the top. Instead, in the resolved hunk, seed the local: `int start_segment = std::min(current_segment_, segment_count - 1);` (the sentinel, or any stale cursor above the last segment, becomes the last segment), then part 1's guard on `start_segment` as it is. Take `a7f3dbd`'s comment text but say the step-back is into the local. `current_segment_` is still assigned only at `current_segment_ = scan.segment;` after the scan accepts its input. This keeps the field change's intent (the re-localisation and the forward scan decide again every cycle from the last segment) and part 1's guarantees.
3. Keep part 1's comment "Nothing in the follower's state has changed yet this cycle" true (it is, with step 2) and the PID-failure comment (the cursor has advanced by then; unchanged).
4. After resolving, read the whole function once for any other use of `current_segment_` before the scan (grep: only the DEBUG log, the early return and the seed) and for the "current_segment_ is in [1, segment_count-1] inside this guard" comment, which must stay true for `start_segment`.
5. Behaviour difference from the field commit, intended: on a bad-input cycle while on the sentinel the cursor stays on the sentinel (the field commit would have moved it to the last segment). The next good cycle behaves identically in both.

### Steps

1. Fetch the ref (above); `git merge --no-ff a7f3dbd -m "Merge field commits 2f3879e, 55aa7b6, a7f3dbd (part 2 of #117): AvoidanceStateSink, StallMonitor, done sentinel not a latch"` with the attribution lines and `Part of #117`. Resolve as above in the merge commit; the message says how the conflict was resolved.
2. Follow-up commit (small): a controller-level test in `test_crabbing_control.cpp` (`FollowerDoneTest`, which `a7f3dbd` adds and which gives the first real-follower harness): follower on the sentinel (plan 2 poses, step past the end), then `step()` with a NaN vessel x: expect `NoValidControl` thrown and `cursor()` still on the sentinel; then a good pose alongside re-engages. Pins the resolution; runs in CI only.
3. Follow-up commit (small, optional, say so in the pull request): one throttled INFO (`RCLCPP_INFO_THROTTLE`, 10 s, no new member state) at the `scan.done` return: "past the end of the path (segment N of M), commanding zero" with the vessel position. Today this return is silent, which is why part 1's review noticed the boat sitting on zero commands. Once-per-plan would need a flag member reset in `setPlan`; the throttle gives the same diagnosis without touching header or `setPlan`. Does not change commands.
4. **What the follower does after this part** (state it in the pull request): past the end of the last segment and outside the goal tolerance, the scan reports done, the command is zero, and now this repeats every cycle without latching. If the boat drifts back so that it projects before the end of the last segment, it re-engages and tracks the last segment at the normal speed (PID on the cross-track error); if it projects behind that segment's start, the one-step relocalisation moves the cursor back one segment per cycle. A boat that stays past the end and outside tolerance still sits on zero commands and nothing aborts it: that is stall detection, part 3, and the demo's 5-minute zero-command stalls come from exactly that. This part makes the drift-back case recover; it does not end a goal.
5. **No behaviour change except `a7f3dbd`'s** (read, not run): `2f3879e` adds one header with no includes, with nothing in the tree including it (the decorator uses it in part 3). `55aa7b6` adds `stall_monitor.hpp/.cpp` (std only: `<string>`, `<algorithm>`, `<cmath>`, `<cstdio>`) and a CMake change that compiles `src/stall_monitor.cpp` into the follower library and adds `test_stall_monitor`; nothing in `crabbing_path_follower.cpp` references it (grep for "stall" at HEAD finds only an unrelated comment). The library gains an unreferenced translation unit; no parameter, topic or default changes. Confirm both by grep after the merge. `a7f3dbd`'s only runtime change is the sentinel handling; its `package.xml` and CMake edits are test-only (`test_depend tf2_ros`, test target dependencies).
6. **Review as a draft** (inventory themes N2 and N3 as leads, not facts):
   - `2f3879e`: the contract in the header (once per cycle before delegating, false on deactivate, controller thread only) is a comment, not enforced; check that the part 3 decorator can meet it; `.hpp` naming choice (uncrustify parses `.h` as C); the header is under `marine_nav_utilities/include`, check it is installed (the package installs its include dir) and has the package's include guard style; no definition needing a library. Utilities is ported to Rolling but the header is not in any target, so a build adds no evidence; a `g++ -fsyntax-only` of the header with a derived class is enough (done in this plan's check: compiles clean).
   - `55aa7b6`: the three rules and their thresholds against the message (rule 1 window and the half-of-what-is-left clause, rule 2 zero command, rule 3 hold budget cumulative since last progress, at-goal pause up to `at_goal_timeout_s`); time passed in; the restart gap and the backwards clock; the latch until `reset()`; non-finite distance handling; integer/size types; whether every test pins a rule rather than restating the code (19 cases); `-Wall -Wextra` clean; `std::` only, no ROS. No wiring yet, so the thresholds are not a vessel risk in this part.
   - `a7f3dbd`: the two `FollowerDoneTest` cases do fail on the old code per the message (review the logic: past end then back alongside; 2-pose and 3-pose); the `FrameOnlyCostmap`/`TestFollower` harness (a `Costmap2DROS` constructed with the global frame set by hand; sleeps 20 ms per step; `NeverReachedGoalChecker`); the exposure of `current_segment_` via a protected member; that the harness does not need a running executor; that `isFinitePose` accepts the identity quaternion the test uses. Also that the `current_segment_ > segment_count` case (previously a silent zero command) now clamps: reachable only if a plan is replaced by a shorter one without `setPlan` re-mapping, which `setPlan` does not allow (check `setPlan` mapping at lines ~736-749).
7. Defects found get small follow-up commits; larger improvements become proposed issues for the owner.
8. **Verification, stated plainly**: Jazzy cannot be built here (Ubuntu 26.04, Rolling only) and `marine_nav_crabbing_path_follower` does not build on Rolling (Nav2 unported), so `test_crabbing_control` (rclcpp and Nav2) and the library build are gated by Jazzy CI on the pull request; do not merge unless CI ran `test_stall_monitor` and `test_crabbing_control` and shows both new `FollowerDoneTest` cases. Extra, checked while planning: `test_stall_monitor` (field `55aa7b6` sources) compiles with `g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS` and passes 19 of 19, no warnings; the implementer reruns it and `test_cursor_scan` on the merged tree. Building `marine_nav_utilities` with build.sh/test.sh is not worth it: `2f3879e` adds a header no target compiles and no test; the syntax check above is the whole evidence. CI excludes linters (#98); do not claim CI checks them.
9. **Pull request** (opened by the host): targets `jazzy`; `Part of #117`; lists `2f3879e`, `55aa7b6`, `a7f3dbd` and any follow-up commits; says the merge conflict and its resolution; says the stall code is not wired in and no default changes; says the only behaviour change is that a bare follower no longer latches zero after the done sentinel; states merge with a merge commit; not run on water; level-2 `## Decision summary` heading. The `.agent/work-plans/issue-117/` records ride in it.
10. **Merging**: `merge_pr.sh` makes a merge commit by default; delete untracked review files first; afterwards check `2f3879e`, `55aa7b6` and `a7f3dbd` are ancestors of `jazzy`.

## Files to Change

| File | Change |
|------|--------|
| `marine_nav_utilities/include/marine_nav_utilities/avoidance_state_sink.hpp` | new, `AvoidanceStateSink` (from `2f3879e`) |
| `marine_nav_crabbing_path_follower/include/.../stall_monitor.hpp`, `src/stall_monitor.cpp` | new, `StallMonitor`, not called (from `55aa7b6`) |
| `marine_nav_crabbing_path_follower/test/test_stall_monitor.cpp` | new, 19 pure cases |
| `marine_nav_crabbing_path_follower/CMakeLists.txt`, `package.xml` | `stall_monitor.cpp` in the library, `test_stall_monitor`; test dependencies for `test_crabbing_control` |
| `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp` | sentinel no longer returns; conflict resolved with a local `start_segment` seed (merge); optional throttled INFO when done (follow-up) |
| `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp` | two `FollowerDoneTest` cases (field); bad-pose-on-sentinel case (follow-up) |
| `.agent/work-plans/issue-117/` | plan and progress records |

## Prior Art

Nothing new is being built beyond two small follow-up commits. The change is existing field code (`2f3879e`, `55aa7b6`, `a7f3dbd`) brought in by merge. Prior art: part 1's `scanForward`/local `start_segment` pattern, which the conflict resolution follows; `test_cursor_scan` and `test_path_geometry` for the pure-test CMake pattern the `test_stall_monitor` target copies.

## Serves

none (the project keeps no goals or design document).

## Design Picture

No change to the design picture.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Review before behaviour change on vessels | The stall code is not wired in; the one behaviour change (sentinel not a latch) is a defect fix; the diff is reviewed as a draft before merge. |
| Part 1's guarantees survive | No member write before the scan accepts its input; pinned by a follow-up test. |
| Verified by CI only on Jazzy | Stated above; CI is the gate, the g++ run is extra. |
| Field history kept | `--no-ff` merge of the field commit; merge-commit merge on GitHub. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | Plan and progress entries ride in the pull request. |
| Others | No | Code import only. |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| the done sentinel handling | part 3 (stall wiring) aborts a boat that stays past the end; part 5 steers it back | No, parts 3 and 5 |
| `StallMonitor` / `AvoidanceStateSink` | wiring in the follower and decorator | No, part 3 |
| Package build on Rolling | Nav2 port | No, separate issue after part 5 |

## Open Questions

- Optional throttled INFO log at the done return (step 3): included unless the owner objects; a once-per-plan flag is the alternative and needs a header and `setPlan` change.
- None blocking otherwise.

## Estimated Scope

Five pull requests; part 1 delivered; part 2 is one pull request (merge of three commits with one hand-resolved conflict, plus two small follow-up commits).
