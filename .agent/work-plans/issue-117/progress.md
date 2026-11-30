---
issue: 117
---

# Issue #117 — Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo

## Issue Review
**Status**: complete
**When**: 2026-11-30 12:00 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #117

No comment was posted: this is a dispatched phase whose host owns every push and post; the entry is the review.

### Scope Assessment

**Well-scoped?** Yes — twelve commits (466e7b6 to 32d6aff, 28 files, +4158 -64) in six slices, each a prefix of the field branch in chronological order; I checked the slice list against `git log origin/jazzy..gitcloud/jazzy` in the scratch clone and every commit is covered once, in order. Dependencies run forward only (the cursor scan, then the sentinel fix, then stall wiring that uses `distanceToGo`, then end gate, then past-end steering that needs stall rule 1), so every prefix is self-consistent. Slice 2 (sink and monitor, unwired) adds no behaviour. Each slice is reviewable alone.
**Right repo?** Yes — all changes are in this repository's packages.
**Serves**: none (the project keeps no goals or design document; checked for docs/ and PRINCIPLES.md, absent)
**Design picture?** No change — the end gate, stall abort and past-end steering change what the follower does but not how the packages fit. Two slices change defaults on vessels (slice 4 `stall.enabled`, slice 6 `past_end_speed_factor`), settled as owner decisions at those pull requests.
**Dependencies**: none on other repositories or issues. The Rolling port of the six Nav2 packages is a separate follow-up; `origin/jazzy` and the local worktree are both at ce1bf0e, so the base is current.

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Review before behaviour change on vessels | Watch | Slices 1 and 3 are defect fixes GitHub still has (read past the end of the plan; zero command latched past the end). They are small, need only the pure tests, and can go first. Slices 4 and 6 are behaviour changes on by default with no on-water run; the owner's checkpoint covers the defaults. |
| Verified by CI only on Jazzy | Watch | No build is possible here. Each pull request's CI result is the only evidence the tests pass, including the new `test_cursor_scan`, `test_stall_monitor`, `test_end_gate`, `test_past_end` and `test_wraps_crabbing_follower` targets. Do not merge on a slice whose CI did not run those targets. |
| Field history kept | OK | Prefix merges with `jazzy` keep the commits; both sides trial-merge clean per the inventory (no file touched by both). |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| ADR-0013 (progress timeline) | Yes | Carried `.agent/work-plans/issue-117/` records ride in the pull request, settled for this project. |
| Others | No | Imports of existing code; no new workspace-level mechanism. |

### Consequences

- Rolling: the merge of `jazzy` into `rolling` brings code still needing the Nav2 and `ament_target_dependencies` port (inventory lists the places); that is the separate follow-up issue, not this one.
- Slice 5's navigator selection (`task_navigator.cpp`, `run_tasks.xml`) has no test in the field commit; the issue adds a navigator parameters test, which is the only coverage for the empty-`goal_checker_id` assumption read from library messages, not source.

### Recommendations

- At the slice 4 pull request, put the stall defaults in front of the owner with the field evidence: 971 FollowPath aborts, 967 on stall rule 1, cause unidentified, rules 30 s / 10 m progress, 5 s zero command, a slow boat stemming a current may abort its line. Check the boats' `failure_tolerance`, since the stall verdict is thrown every cycle while latched (`crabbing_path_follower.cpp` near line 926).
- At the slice 6 pull request, put `past_end_speed_factor` 0.5 and `past_end_min_speed_factor` 0.25 in front of the owner; the old behaviour is a zero command (factor 0), and the field report says 72% of the aborts had the cursor on the final segment.
- In slice 5, state in the pull request description that the goal checker selection rests on the Jazzy controller_server rejecting an empty `goal_checker_id` with two checkers, taken from installed library messages, and make the added navigator test cover the empty-id default.
- Note in slice 4 the second definition of "at goal" in the follower (recomputed from `getTolerances()` instead of `isGoalReached()`), and that the end gate direction comes from the goal pose yaw (identity gives an east gate), so reviewers can judge both.
- Each slice's pull request says `Part of #117` and lists the commit hashes it carries, so the six can be matched to the issue's list.

### Actions
- [ ] At the slice 4 pull request, put the stall defaults in front of the owner with the field evidence: 971 FollowPath aborts, 967 on stall rule 1, cause unidentified, rules 30 s / 10 m progress, 5 s zero command, a slow boat stemming a current may abort its line. Check the boats' `failure_tolerance`, since the stall verdict is thrown every cycle while latched (`crabbing_path_follower.cpp` near line 926).
- [ ] At the slice 6 pull request, put `past_end_speed_factor` 0.5 and `past_end_min_speed_factor` 0.25 in front of the owner; the old behaviour is a zero command (factor 0), and the field report says 72% of the aborts had the cursor on the final segment.
- [ ] In slice 5, state in the pull request description that the goal checker selection rests on the Jazzy controller_server rejecting an empty `goal_checker_id` with two checkers, taken from installed library messages, and make the added navigator test cover the empty-id default.
- [ ] Note in slice 4 the second definition of "at goal" in the follower (recomputed from `getTolerances()` instead of `isGoalReached()`), and that the end gate direction comes from the goal pose yaw (identity gives an east gate), so reviewers can judge both.
- [ ] Each slice's pull request says `Part of #117` and lists the commit hashes it carries, so the six can be matched to the issue's list.

## Checkpoint
**Status**: complete
**When**: 2026-11-30 08:36 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: issue-actions
**Decision**: proceed

Asked: "Accept the issue review and go on to the plan for slice 1 (the cursor scan fix, `466e7b6`), carrying F1 to F5 into the plan as notes for their slices?" Owner's answer: "Proceed (Recommended)". The five actions change nothing in slice 1; they are carried into the plan as notes for slices 4, 5, 6 and for every slice's pull request text.

## Plan Authored
**Status**: complete
**When**: 2026-11-30 12:30 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-117/plan.md` at `37a93b0`

Six pull requests, one per slice, each a --no-ff merge of a field prefix with jazzy (merge-commit merge, which merge_pr.sh does by default via --merge). Part 1 is detailed: fetch 466e7b6 from the scratch clone, merge it, review the diff as a draft, small follow-ups for defects, CI on Jazzy as the gate, plus a local g++/gtest run of test_cursor_scan (header-only geometry_msgs dependency, read not built). Parts 2 to 6 are short paragraphs with the owner-checkpoint notes.

## Plan Review
**Status**: complete
**When**: 2026-11-30 08:39 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #117 — Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo
**Plan**: `.agent/work-plans/issue-117/plan.md` at `37a93b0`
**Branch**: `feature/issue-117`

Repository: rolker/unh_marine_navigation. Checked against the field commit `466e7b6` in the scratch clone, `origin/jazzy` (`ce1bf0e`), `.github/workflows/ci.yml` and `merge_pr.sh`.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Part 1 is one field commit (5 files, +286 -38) plus small follow-ups; parts 2 to 6 deliberately left for re-planning. |
| Issue alignment | Good | Six slices match the issue's list in order. All five issue-review actions are carried into the part notes (4, 5, 6) and the pull request text (`Part of #117`, commit hashes). Serves: "none (the project keeps no goals or design document)" — accepted, the project keeps neither. |
| File targeting | Good | The five files are exactly those of `466e7b6`; `60e4063` is an ancestor of `jazzy` and `git diff 60e4063 origin/jazzy -- marine_nav_crabbing_path_follower` is empty, so the merge is clean as claimed. Fetch by hash from the scratch clone works (tried in the scratchpad). One count wrong (finding 1). |
| Consequences | Good | Part 3 (latch) on the same code and the Rolling Nav2 port are named. The draft-review list in step 3 covers the real risks: zero-length segments (`atan2(0,0)` is 0, no division in `scanForward`), sentinel equal to `segment_count` as the old early return expects, `%d` matches `int current_segment_`. |
| Principle alignment | Needs work | "Test what breaks": the plan says honestly that the new test cannot be run against the old in-line loop. One verification claim cannot be met as written (finding 2). |
| ADR compliance | Good | ADR-0013 records ride in the pull request, as settled. No other ADR triggered. |
| ROS conventions | Good | No topic, QoS or parameter change in part 1; the new gtest target mirrors `test_path_geometry`. |

### Findings

1. **[File targeting]** (low) — The plan says `test_cursor_scan.cpp` has "13 pure cases"; the field file has 8 `TEST` cases (one of them loops over four overrun positions and two clamped starts). Correct the count so the draft review and the pull request text describe the file that is there.
2. **[Principle alignment]** (medium) — Step 6 says to "confirm CI shows no new finding" from the copyright, cpplint and uncrustify suites, but the Jazzy job's Test step runs `colcon test ... --ctest-args -LE linter --pytest-args -m "not linter"` (linters excluded until #98), so CI never runs those suites and cannot show that. Either drop the claim and say linters are not checked on this pull request (tracked by #98), or name a local lint run of the changed files as the check. Likewise make "CI ran the `test_cursor_scan` target" concrete: the Test step's `console_direct+` output lists the gtest's results.

### Summary

The plan is sound for part 1: the merge is clean, the commit is fetchable by hash, the merge-commit merge is what `merge_pr.sh` does (`--merge`, line 2253), and the draft-review checklist targets the right risks. Two small corrections to the verification text; neither blocks implementation.

### Recommended Actions

- [ ] Correct "13 pure cases" to 8 `TEST` cases in the plan and in the pull request text.
- [ ] Replace the step 6 linter claim: CI excludes the linter label (#98), so either say linters are not checked here or run them locally on the changed files; and say the `test_cursor_scan` check is read from the Jazzy Test step's output.

## Checkpoint
**Status**: complete
**When**: 2026-11-30 08:40 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: plan
**Decision**: proceed

Asked: "Proceed to implementation with F1 and F2 given to the implementer as corrections (8 test cases; linters not checked by CI, test result read from the Jazzy Test step's output), or send the plan back for a rewrite first?" Owner's answer: "Proceed (Recommended)". The plan file keeps its two sentences as written; the corrections are quoted in the implement handoff: `test_cursor_scan.cpp` has 8 `TEST` cases, not 13; CI excludes the linter label (#98), so linters are not checked on this pull request, and the `test_cursor_scan` result is read from the Jazzy Test step's output.

## Implementation
**Status**: complete
**When**: 2026-11-30 08:44 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-117 at `f3b246c`

Part 1 only (field commit `466e7b6`).

- Merged `466e7b6` with `git merge --no-ff` (merge commit `f3b246c`), fetched by hash from the scratch clone; no remote added. Clean merge, 5 files: `CMakeLists.txt` (new `test_cursor_scan` target, mirrors `test_path_geometry`), `path_geometry.hpp` (`CursorScan`, `scanForward()`), `crabbing_path_follower.h` (`computeVelocityCommandsImpl` declaration), `crabbing_path_follower.cpp` (uses `scanForward`; logging wrapper that rethrows), `test/test_cursor_scan.cpp` (new, 8 `TEST` cases).
- Draft review, no follow-up commit:
  - `scanForward` never indexes past `poses[last]`; done sentinel is `poses.size()-1`, equal to the follower's `segment_count` early return; 0 and 1 pose plans are done; the loop advances every iteration, so it is bounded. No division by `segment_distance` anywhere.
  - Math matches the removed loop (`progress = vehicle_distance*cos(error)`, same azimuth signs; the old `AngleRadians` subtraction only wraps, which sin/cos do not see). `cos_error_azimuth` local removal is harmless.
  - Wrapper: catches `std::exception`, logs, `throw;` (nothing swallowed); `%d` for `int current_segment_`, `%zu` for `size()`.
  - A done scan returns a zero `cmd_vel` and the cursor stays on the sentinel (the latch part 3 changes); expected, not a part 1 defect.
  - The tests pin the overrun (`VehiclePastTheEndIsDoneAtTheSentinelWithoutReadingBeyondIt`, with `shrink_to_fit` so the old read would be past the allocation). They cannot run against the old in-line loop. Coincident poses are not tested.
  - Pre-existing defect, kept as in the old loop, not fixed here: a zero-length segment (two equal consecutive poses) gets azimuth `atan2(0,0)=0` (east). On a line not heading east, a boat past the duplicate projects negative on it, so the cursor sticks there: not done, and cross-track is measured against an east line. Probed in the scratchpad: westbound `100,50,0,0` at x=-50 gives segment 2, not done, progress -50; `100,50,50,0` at x=10 sticks on segment 1. Eastbound is unaffected. The later field commits do not change this. Proposed to the host as a separate issue.
- Local check (extra, not the gate): standalone `g++ -std=c++17` build of `test_cursor_scan.cpp` against `/opt/ros/rolling/include` headers and `-lgtest -pthread`: `[  PASSED  ] 8 tests.` Scratch files removed.
- Local linters (Rolling `ament_*`; CI does not run them, #98): copyright notice missing in the new test (package-wide, as before). cpplint flags `build/include_order` for `<gtest/gtest.h>` after the C++ headers in the test. uncrustify wants `for (;; )` in `scanForward` (the old header was clean). These are minor field-code nits, reported and not reformatted. The field commit message's "adds no finding of its own" is therefore not quite true under Rolling's linters.
- No Jazzy build here and no colcon build of the follower (not ported to Rolling). The `test_cursor_scan` result has to be read from the Jazzy Test step after the host pushes.
