# Plan: Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo

## Issue

https://github.com/rolker/unh_marine_navigation/issues/117

## Context

Twelve field commits (`466e7b6` to `32d6aff`) on the internal server's `jazzy` are not on GitHub. They are imported as six pull requests to `jazzy`, each a prefix of the field branch merged with GitHub `jazzy`, so the field hashes are kept and the boats' clones can fast-forward later. Imported field code is a draft until reviewed. None of it has run on water.

Owner decisions (2026-11-30, settled): six pull requests, one per slice; each is a `git merge --no-ff` of a field prefix, never a cherry-pick; each is merged on GitHub with a merge commit, never squashed or rebased; the `.agent/work-plans/issue-117/` records ride in the pull requests.

## Parts

1. `466e7b6`: cursor scan never reads past the end of the plan (detailed below)
2. `2f3879e`, `55aa7b6`: `AvoidanceStateSink`, `StallMonitor`, not wired in
3. `a7f3dbd`: done sentinel is no longer a latch
4. `ccbc9ac`, `977d8a1`: stall detection wired in
5. `cd87de8`, `c47995e`, `570a3c1`: `EndGateGoalChecker`, goal checker selection per FollowPath, READMEs, navigator test
6. `c90b552`, `6a7a5c9`, `32d6aff`: steering back to the final pose past the end

Tick each part off in progress.md as its pull request merges. Parts 2 to 6 are re-planned when their turn comes; the notes below only keep the issue review's findings with their slice.

- **Part 2**: adds behaviour-free classes and their tests. Review the code as a draft; no defaults change.
- **Part 3**: second crash/latch defect GitHub still has (`origin/jazzy` zero command for good once the cursor is on the sentinel). Review the two new cases in `test_crabbing_control.cpp`.
- **Part 4**: put the stall defaults (`stall.enabled` true, 30 s / 10 m progress rule, 5 s zero-command rule) in front of the owner with the field evidence (65 h unattended, 971 FollowPath aborts, 967 on stall rule 1, cause not identified). Check the boats' `failure_tolerance`, since the stall verdict is thrown every cycle while latched (`crabbing_path_follower.cpp` near line 926). Note the second definition of "at goal" (recomputed from `getTolerances()` rather than `isGoalReached()`) and that the end gate direction comes from the goal pose yaw (identity yaw gives an east gate).
- **Part 5**: state in the pull request text that goal checker selection relies on Jazzy's controller_server rejecting an empty `goal_checker_id` when two checkers exist (taken from library messages, not source), and make the added navigator parameters test cover the empty-id default.
- **Part 6**: put `past_end_speed_factor` 0.5 and `past_end_min_speed_factor` 0.25 in front of the owner (old behaviour is a zero command, factor 0; 72 % of the aborts had the cursor on the final segment). After this part, `jazzy` is merged into `rolling` by hand; the Rolling port of the six Nav2 packages is its own issue.

## Approach (part 1)

Scratch bare clone with the field refs: `/tmp/claude-1000/-home-roland-project11/42151452-c5e7-474d-8f77-e1082cca8d23/scratchpad/import/unh_marine_navigation.git` (refs `origin/jazzy`, `origin/rolling`, `gitcloud/jazzy`). gitcloud is read-only and is not added as a remote of the project clone. If the scratch clone is gone, re-make it from `git@gitcloud:field/unh_marine_navigation.git` branch `jazzy`.

1. **Fetch the commit**: `git fetch <scratch clone path> 466e7b6435598bc95b904f94b0f99f6e17c3a235` (by hash, not a remote). Its parent is `60e4063`, an ancestor of `jazzy` (checked).
2. **Merge it**: on `feature/issue-117`, `git merge --no-ff 466e7b6 -m "Merge field commit 466e7b6 (part 1 of #117): cursor scan never reads past the end of the plan"`. The trial merge is clean (the commit touches 5 files, none changed on GitHub since the fork point). The merge commit message ends with the attribution lines, and says `Part of #117`.
3. **Review the diff as a draft** (`git -C <scratch clone> show 466e7b6`), looking at:
   - `scanForward()` in `path_geometry.hpp`: the loop never indexes `poses[segment_count + 1]`; the done sentinel is `segment == poses.size()-1`; plans with 0, 1 or 2 poses and coincident poses (zero-length segment: `progress < segment_distance` with distance 0, can the scan stall or divide by zero?); `NaN` positions.
   - Behaviour preserved against the removed in-line loop: same `progress` definition (`vehicle_distance*cos_error_azimuth`), same sign conventions, `cos_error_azimuth` removal harmless, `segment_azimuth` wrapped in `AngleRadians` as before.
   - The `computeVelocityCommands` wrapper: the catch logs and rethrows, nothing swallowed, `%d`/`%zu` formats match types, no throw from inside the logging; the `computeVelocityCommandsImpl` declaration in `crabbing_path_follower.h`.
   - Whether "done" returns `cmd_vel` zero here, which part 3 later changes (the latch); this is expected, not a defect of part 1.
   - `test_cursor_scan.cpp` (13 cases): do they pin the old crash (overrun at the last segment) and fail on the old code; any test that only restates the implementation.
   - `CMakeLists.txt`: the new target mirrors `test_path_geometry`.
4. **Follow-up commits on the merge** for defects the review finds, kept small, each with its own message. Bigger improvements become separate issues drafted for the owner, not changes here. Record the review in progress.md.
5. **Local check (extra, not the gate)**: `test_cursor_scan.cpp` includes only `<cmath>`, `<vector>`, gtest, `geometry_msgs` Point/PoseStamped and `path_geometry.hpp`, which includes only std headers and the same two `geometry_msgs` headers; the new code has no rclcpp or Nav2 dependency (read, not built). The `geometry_msgs` C++ headers are header-only and installed under `/opt/ros/lyrical/include` and `/opt/ros/rolling`. So compile and run that test alone, in the scratchpad: `source /opt/ros/rolling/setup.bash; g++ -std=c++17 -I<package>/include $(pkg-config or -I paths for geometry_msgs, std_msgs, builtin_interfaces, rosidl_runtime_cpp, service_msgs...) test_cursor_scan.cpp -lgtest -lgtest_main -pthread`. Run it, and also run the test against the old tree for the old-crash case is not possible (the old loop is not a function), so rely on review for that. If the header search needs more than a few include paths, say so and fall back to CI alone. Delete the scratch build files afterwards.
6. **Verification, stated plainly**: Jazzy cannot be built on this machine (Ubuntu 26.04, ROS 2 Rolling only), and `marine_nav_crabbing_path_follower` does not build on Rolling yet (Nav2 packages not ported). The pull request's Jazzy CI is the build and test check; the g++ run of `test_cursor_scan` is an extra. Do not merge unless CI ran the `test_cursor_scan` target. The package's copyright, cpplint and uncrustify suites already fail on the untouched tree (per the commit message); confirm CI shows no new finding.
7. **Pull request** (opened by the host, not here): targets `jazzy`; the text says `Part of #117`, lists the commit it carries (`466e7b6`) plus any follow-up commits, notes the crash it fixes (`std::bad_alloc` at the end of every survey line at 20 m/s), states that it must be merged with a merge commit, and says tests were not run on water. The `.agent/work-plans/issue-117/` records ride in it.
8. **Merging**: `~/agent_workspace/.agent/scripts/merge_pr.sh` calls `gh pr merge ... --merge` (line 2253), so by default it makes a merge commit and no flag or hand merge is needed. Delete untracked review files before running it. After the merge, check the field hash `466e7b6` is an ancestor of `jazzy`.

## Files to Change

| File | Change |
|------|--------|
| `marine_nav_crabbing_path_follower/CMakeLists.txt` | `test_cursor_scan` target (from the field commit) |
| `marine_nav_crabbing_path_follower/include/.../path_geometry.hpp` | `CursorScan`, `scanForward()` (from the field commit) |
| `marine_nav_crabbing_path_follower/include/.../crabbing_path_follower.h` | `computeVelocityCommandsImpl` declaration |
| `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp` | use `scanForward`; exception-logging wrapper |
| `marine_nav_crabbing_path_follower/test/test_cursor_scan.cpp` | new, 13 pure cases |
| `.agent/work-plans/issue-117/` | plan and progress records |

## Prior Art

Nothing new is being built. The change is existing field code (`466e7b6`) brought in by merge; the prior art is the in-line scan it replaces and `test_path_geometry` / `test_plan_cursor`, whose CMake pattern the new target copies.

## Serves

none (the project keeps no goals or design document).

## Design Picture

No change to the design picture.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Review before behaviour change on vessels | Part 1 is a defect fix with no default change; the diff is reviewed as a draft before merge. |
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
| `scanForward` / cursor scan | part 3 (done sentinel latch) touches the same function | Yes, part 3 |
| Package build on Rolling | Nav2 port | No, separate issue after part 6 |

## Open Questions

- None blocking part 1. If the g++ build needs many ROS include paths and proves awkward, the local run is dropped and CI alone is the check (the plan says so rather than promising it).

## Estimated Scope

Six pull requests; part 1 is one small pull request (merge of one commit plus any small review fixes).
