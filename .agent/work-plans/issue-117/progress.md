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

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-11-30 08:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-117 at `c6c6a66`
**Base**: origin/jazzy
**Depth**: Deep (reason: 567 changed lines; vessel controller code)
**Must-fix**: 1 | **Suggestions**: 5
**Round**: 1 | **Ship**: continue — round 1: 1 must-fix; first round always re-reviews after fixes

Part 1 only (field commit `466e7b6` via merge `f3b246c`). The out-of-bounds read is fixed: `scanForward` never indexes past `poses[last]`, the done sentinel equals the follower's `segment_count` early return (`==` at `crabbing_path_follower.cpp:787`), `p1`/`p2` are read only after the done check, and the math matches the removed loop. Specialists: static analysis (cppcheck clean; ament_cpplint/ament_uncrustify run locally on Rolling), governance, plan drift, Claude adversarial, cross-model gemini + codex (both complete). Not run: no colcon build or test of this package (Jazzy cannot be built here; the package does not build on Rolling); Jazzy CI is the build/test check. The implementer's standalone g++/gtest run of `test_cursor_scan` (8 passed) was not repeated.

### Findings
- [x] (must-fix) A non-finite vehicle position (NaN/Inf) makes `progress < segment_distance` false on every segment, so the scan reports done and the follower latches the sentinel and returns zero commands with no log; before this change the same input crashed and aborted the action, now it is a silent stop. Decide the handling (e.g. reject non-finite input before the scan and throw a nav2_core::ControllerException with a clear message, not advance and compute NaN commands) and add a test. Raised by Claude adversarial, gemini and codex independently. — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:416`
- [x] (suggestion) The bool return of `nav2_util::transformPoseInTargetFrame` is ignored (pre-existing); on failure `pose_in_plan` stays (0,0), and if the map origin projects past the end of the line the scan now latches done. Check it and throw `nav2_core::ControllerTFError`. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:808`
- [x] (suggestion) The wrapper logs at ERROR, unthrottled, for every `std::exception`, including `nav2_core::ControllerException`s that the controller_server already logs and may retry under `failure_tolerance`; none are thrown in part 1, but part 4's stall verdict is thrown every cycle while latched. Rethrow nav2_core exceptions without the ERROR line (or throttle it), keep it for unexpected ones. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:749`
- [x] (suggestion) Tests pin the overrun through result values only (`shrink_to_fit` does not make the old read detectable) and use eastbound lines only. Add `_GLIBCXX_ASSERTIONS` (or ASan) to the `test_cursor_scan` target, and cases for a non-east line, a 2-pose plan and non-finite input. — `marine_nav_crabbing_path_follower/test/test_cursor_scan.cpp:76`
- [x] (suggestion) The docstring says "the cursor only moves forward", but a start at or past the sentinel is clamped back to `last - 1` and can return not-done (pinned by the test at lines 90-92). Unreachable from the follower today (it returns at the sentinel first); either return done for `start_segment >= last` or document the clamp as a rewind. — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:399`
- [x] (suggestion) Confirmed: Rolling's ament linters report on the new code (no copyright notice in the test, cpplint `build/include_order` at line 14, uncrustify `for (;; )`); CI excludes linters (#98), and the field commit message's "adds no finding of its own" is not accurate. Say so in the pull request text; no reformat. — `marine_nav_crabbing_path_follower/test/test_cursor_scan.cpp:14` (deferred: no code change; handled by the host's pull request text (linter findings, CI excludes linters per #98))
- [x] (out of scope) Confirmed pre-existing: a zero-length segment (repeated pose) gets azimuth atan2(0,0)=0 and can trap the cursor on any line not heading east (gemini, codex). Codex adds a consequence: a repeated first pose with increasing stamps gives target speed 0 and can stall before the first leg. File as the separate issue already proposed. — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:406` (deferred: pre-existing; proposed as a separate issue (text in the Implementation entry); codex's speed-0 consequence confirmed by reading crabbing_path_follower.cpp:1002-1008)
- [x] (out of scope) The done path's zero command is new on the water (the old code always crashed first): if the goal checker is not satisfied when the scan reports done, the boat drifts on zero commands until the progress checker aborts. The latch is part 3 (`a7f3dbd`); consider a once-per-plan INFO log when done is reached. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:853` (deferred: the done latch is part 3 (a7f3dbd); note for part 3's plan: zero command on done and a once-per-plan INFO log)

## Implementation
**Status**: complete
**When**: 2026-11-30 08:51 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-117 at `f1064b3`
**Addressed**: Local Review (Pre-Push) at `c6c6a66` (2026-11-30 08:47 -05:00)
**Commits**: 78ebf45, 66fe969, 8d06497, 2dbcab5, 351e404, f1064b3 (deferrals)

### Actions
- [x] (must-fix) Non-finite vehicle position read as a silent done: `scanForward` stops and sets the new `CursorScan::non_finite_input` (never `done`) for a NaN/Inf vehicle or segment end point (`isFinitePoint` helper); the follower throws `nav2_core::ControllerException` for a non-finite vehicle position before the scan and `nav2_core::InvalidPath` if the scan flags a plan pose; two tests — `path_geometry.hpp:361-445`, `crabbing_path_follower.cpp` (78ebf45)
- [x] (suggestion) Ignored bool of `nav2_util::transformPoseInTargetFrame`: now throws `nav2_core::ControllerTFError` naming both frames — `crabbing_path_follower.cpp:813` (66fe969)
- [x] (suggestion) Wrapper ERROR for every exception: `nav2_core::ControllerException` is rethrown without the context line; unexpected `std::exception`s keep it — `crabbing_path_follower.cpp:749` (8d06497)
- [x] (suggestion) Tests: 135-degree line, 2-pose plan (non-finite cases in 78ebf45); `target_compile_definitions(test_cursor_scan PRIVATE _GLIBCXX_ASSERTIONS)` — `test/test_cursor_scan.cpp`, `CMakeLists.txt:82` (2dbcab5)
- [x] (suggestion) Docstring vs clamp: documented that the start clamp can move a start at or past the sentinel back to the last segment; behaviour and test unchanged — `path_geometry.hpp:383` (351e404)
- [x] (suggestion) Linter note — `test/test_cursor_scan.cpp:14` (deferred: no code change; handled by the host's pull request text)
- [x] (out of scope) Zero-length segment — `path_geometry.hpp:406` (deferred: pre-existing, proposed issue below; codex's consequence confirmed by reading `crabbing_path_follower.cpp:1002-1008`: `target_speed = segment_distance / dt` is 0 for a repeated pose with increasing stamps)
- [x] (out of scope) Zero command / INFO log on done — `crabbing_path_follower.cpp:853` (deferred: the latch is part 3, `a7f3dbd`; note for its plan)

### Verification
- Nav2 API checked against the `jazzy` branch of navigation2 (`origin/jazzy` at `c704655` in `~/project11/rolling/underlay/src/navigation2`): `nav2_core/controller_exceptions.hpp` defines `ControllerException`, `ControllerTFError`, `InvalidPath`; `nav2_util::transformPoseInTargetFrame` returns `bool`; `Costmap2DROS::getGlobalFrameID()` returns `std::string`; the controller server catches each class (TF_ERROR, INVALID_PATH, UNKNOWN).
- Standalone `test_cursor_scan` (g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS, Rolling message headers): `[  PASSED  ] 12 tests.`
- NOT compiled: `crabbing_path_follower.cpp` (no Jazzy and no Nav2 on this machine). Jazzy CI after the host's push is the check.

### Proposed issue (finding 7)
**Title**: crabbing follower: zero-length plan segment (repeated pose) traps the cursor and can zero the target speed
**Body**: A repeated pose gives a zero-length segment. `scanForward` computes its azimuth as `atan2(0, 0) = 0` (east), so on a line not heading east the along-track `progress` is measured against the wrong direction and the cursor can stay on that segment. If the repeated pose is the first one and the poses carry increasing stamps, the follower derives `target_speed = segment_distance / dt = 0` (`crabbing_path_follower.cpp`, trajectory-speed block) and the boat can stall before the first leg. Pre-existing (in the in-line scan before field commit 466e7b6). Fix candidates: skip zero-length segments in the scan, or drop repeated poses in `setPlan`; add a test for each heading.

### Note for part 3's plan (finding 8)
With the done latch (`a7f3dbd`) the zero command on done is new on the water: if the goal checker is not satisfied when the scan reports done, the boat drifts on zero commands until the progress checker aborts. Consider a once-per-plan INFO log when done is reached.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-11-30 08:58 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-117 at `bb60c0d`
**Base**: origin/jazzy
**Depth**: Deep (reason: 725 changed lines; vessel controller code; whole-diff classification at round 2)
**Must-fix**: 0 | **Suggestions**: 2
**Round**: 2 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Round 1's must-fix and suggestions are addressed by 78ebf45, 66fe969, 8d06497, 2dbcab5, 351e404. Compile read against navigation2 `origin/jazzy`: `nav2_core/controller_exceptions.hpp` has `ControllerException`, `ControllerTFError`, `InvalidPath` (explicit `std::string` ctors); `nav2_util::transformPoseInTargetFrame` returns `bool`; `computeVelocityCommandsImpl` declaration matches its definition; catch order derived-before-base; `<string>` included for `std::to_string`; `isFinitePoint`/`scanForward` used inside their namespace. No compile error found; Jazzy CI is still the first compile of the .cpp. Jazzy `controller_server.cpp` catches every class thrown (lines 552-614). Ran: standalone `test_cursor_scan` (g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS, Rolling message headers): 12 passed, no warnings; Claude adversarial (fresh subagent); cross-model gemini + codex (both complete). Not run: colcon build/test (no Jazzy here; package does not build on Rolling); linters (deferred, #98).

Notes for the pull request text (behaviour, not findings): a failed pose transform now aborts the action with TF_ERROR instead of steering from (0,0) (pose is normally already in the global frame, so low risk); a non-finite vehicle position aborts at once as UNKNOWN (plain `ControllerException`); throwing `NoValidControl` instead would let `failure_tolerance` ride through a single bad sample — the owner's call.

### Findings
- [x] (suggestion) The plan-pose finiteness check only covers poses the scan reaches; with look-ahead enabled (`lookahead_distance`/`lookahead_time` > 0, default off) a NaN pose ahead reaches `lookaheadSegmentAzimuth` -> `base_heading` -> NaN `angular.z` on `cmd_vel`; a NaN orientation in `pose_in_plan` does the same (only x/y are checked). Pre-existing; raised by Claude adversarial, gemini and codex. Validate every plan pose once in `setPlan` (throw `nav2_core::InvalidPath`) and/or check the command is finite before returning. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1000`
- [x] (suggestion) Wrapper comment says the controller server "may retry under failure_tolerance" for any `ControllerException`; in Jazzy only `NoValidControl` gets that (controller_server.cpp:675); `ControllerTFError`, `InvalidPath` and the base class abort at once. Correct the comment. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:752`
- [x] (out of scope) Zero-length segment (repeated pose) traps the cursor with an east azimuth; re-raised as must-fix by gemini and codex. Already deferred to the separate issue proposed in the Implementation entry. — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:438` (deferred: pre-existing; the zero-length-segment issue is opened (Checkpoint 2026-11-30 09:14))
- [x] (out of scope) No controller-level test of the overrun -> zero twist -> sentinel early return, or of the three new throws (gemini, codex); the package has no `computeVelocityCommands` harness in part 1 (`test_wraps_crabbing_follower` arrives with slice 5). Consider adding the case there. — `marine_nav_crabbing_path_follower/test/test_cursor_scan.cpp:76` (deferred: no computeVelocityCommands harness in part 1; the throws' helpers are covered by pure tests here, the controller-level case belongs with test_wraps_crabbing_follower in slice 5)

## Checkpoint
**Status**: complete
**When**: 2026-11-30 09:14 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: publish
**Decision**: address

Asked whether to fix F2 (the wrong wrapper comment) before publishing and leave F1 (plan-wide and command finiteness) to an issue, with the note that a non-finite vessel position now aborts the line at once where `NoValidControl` would let `failure_tolerance` ride through one bad sample. Owner's answer, verbatim: "2 and also address the non-finite vessel position item to make this all more robust" (option 2 was "Fix F1 and F2 first"). Host's reading of the second half: throw `nav2_core::NoValidControl` for a non-finite vessel position, so one bad sample does not abort the line. To address: F1 (validate every plan pose in `setPlan`, check the vessel pose's orientation, check the command is finite before returning), F2 (correct the comment), and the `NoValidControl` change.

Asked whether to open two issues; owner's answer: "Open both (Recommended)". The zero-length-segment issue is opened. The non-finite one is not opened, because his first answer has it fixed in this slice.

## Implementation
**Status**: complete
**When**: 2026-11-30 09:19 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-117 at `e741ba9`
**Addressed**: Local Review (Pre-Push) at `bb60c0d` (2026-11-30 08:58 -05:00), with the owner's addition from the Checkpoint of 2026-11-30 09:14
**Commits**: ae9b65d, d882226, b2dcc39 (F1), f010ac0 (F2), e741ba9 (owner's addition)

### Actions
- [x] (suggestion) F1, plan and command finiteness, in three commits. ae9b65d: `setPlan` checks every plan pose (x/y and all four quaternion components) before the cursor or the stored plan change, and throws `nav2_core::InvalidPath` naming the pose index; helpers `isFinitePose` and `firstNonFinitePose` in `path_geometry.hpp`. d882226: the vessel pose check covers orientation as well as x/y (`isFinitePose`), and the message prints both. b2dcc39: before returning, `isFiniteTwist(cmd_vel.twist)`; if any component is NaN/Inf, reset the PID and the slew limiter and throw `nav2_core::NoValidControl`. Tests: `PlanValidation` (2) and `CommandValidation` (1) in `test_cursor_scan.cpp`. — `crabbing_path_follower.cpp` setPlan, vessel check, end of `computeVelocityCommandsImpl`
- [x] (suggestion) F2: wrapper comment corrected. Only `NoValidControl` may be ridden through under `failure_tolerance`; every other class aborts at once. — `crabbing_path_follower.cpp:764` (f010ac0)
- [x] Owner's addition: a non-finite vessel pose (position or orientation) now throws `nav2_core::NoValidControl` instead of the base `ControllerException`. A non-finite plan pose stays `InvalidPath`. — `crabbing_path_follower.cpp` vessel check (e741ba9)
- [x] (out of scope) Zero-length segment — `path_geometry.hpp:438` (deferred: pre-existing; the issue was opened at the Checkpoint of 2026-11-30 09:14)
- [x] (out of scope) No controller-level test of the throws — `test_cursor_scan.cpp:76` (deferred: part 1 has no `computeVelocityCommands` harness; the helpers behind the throws have pure tests here, and the controller-level case belongs with `test_wraps_crabbing_follower` in slice 5)

### What the operator sees (navigation2 `origin/jazzy` at `c704655`, `nav2_controller/src/controller_server.cpp`)
- **Non-finite plan pose** (`setPlan` throws `InvalidPath`): `setPlan` is called from `setPlannerPath` when the goal starts (line 497) and from `updateGlobalPath` when a new path pre-empts it (line 767). Both calls are inside `computeControl`'s try block. The result is an ERROR log with our message ("non-finite position or orientation in plan pose N of M"), a zero velocity, and the follow_path action aborted with `INVALID_PATH` (lines 587-593). `setPlannerPath` throws before it stores `end_pose_`/`current_path_`. Under the avoidance decorator the same `InvalidPath` comes out of its `computeVelocityCommands`, which calls the inner `setPlan` every cycle. It is not a `NoValidControl`, so it also aborts with `INVALID_PATH`.
- **Non-finite vessel pose, or non-finite command** (`NoValidControl`): `computeAndPublishVelocity` catches `NoValidControl` and no other class (line 675). If `failure_tolerance > 0` or `== -1`: a WARN with our message, a zero twist published for that cycle, and the next cycle tries again. `PatienceExceeded` aborts the action (`PATIENCE_EXCEEDED`) once more than `failure_tolerance` seconds have passed since the last valid command, and `-1` never aborts. Otherwise it rethrows: an ERROR, a zero velocity, and the action aborted with `NO_VALID_CONTROL` (lines 566-572).
- **`failure_tolerance` default**: Jazzy declares it as `0.0` (line 65). With 0 or unset, the change has no ride-through effect: a bad vessel sample still aborts the line at once, as before, and only the result code changes from `UNKNOWN` to `NO_VALID_CONTROL`. On this machine both configs that load the crabbing follower already set `failure_tolerance: 0.3` (`~/project11/rolling/platforms/src/ben_project11/config/nav2_params.yaml:44`, `.../vrx_project11/config/nav2_params.yaml:35`). At 10 Hz that rides through about two consecutive bad samples, then `PATIENCE_EXCEEDED`. The echoboats' and other field configs are not on this machine and were not checked; a boat whose config leaves it unset needs `failure_tolerance` > 0 for the change to take effect.
- **Why `NoValidControl` for a non-finite command**: once the plan and the vessel pose are checked, a NaN command means an internal fault, such as a NaN PID or regulator output. That fits "no valid control this cycle". The PID and slew limiter are reset before the throw, so a poisoned integral does not fail every later cycle and a ride-through can recover. If the fault persists, `PatienceExceeded` still aborts after the tolerance. In every case the boat gets zero commands rather than NaN. I found no reason in the code to choose another class.

### Verification
- Class names, headers and signatures were read against navigation2 `origin/jazzy` (`c704655`). `nav2_core/controller_exceptions.hpp` defines `NoValidControl` and `InvalidPath`, each with an `explicit` `std::string` constructor, and it is already included. `nav2_core::Controller::setPlan(const nav_msgs::msg::Path &)` is unchanged. The new helpers use `geometry_msgs/msg/pose.hpp` and `twist.hpp`, both now included in `path_geometry.hpp`.
- Standalone `test_cursor_scan` (g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS, Rolling message headers, output in the scratchpad): `[  PASSED  ] 15 tests.`, no warnings.
- **Not compiled**: `crabbing_path_follower.cpp`, which holds the `setPlan` check, the vessel check, the command check and the comment (no Jazzy and no Nav2 on this machine; the package does not build on Rolling). Jazzy CI after the host's push is its first compile. No colcon build/test and no linters were run (#98).

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-11-30 09:27 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-117 at `feea679`
**Base**: origin/jazzy
**Depth**: Deep (reason: whole-diff classification at round 3, 922 changed lines incl. records; vessel controller code)
**Must-fix**: 0 | **Suggestions**: 3
**Round**: 3 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Round 2's F1/F2 and the owner's addition are addressed by ae9b65d, d882226, b2dcc39, f010ac0, e741ba9, and they are correct as written. Compile read against navigation2 `origin/jazzy`: `NoValidControl` and `InvalidPath` exist with `explicit std::string` constructors; `path_geometry.hpp` includes `pose.hpp`/`twist.hpp`; `pid_->reset()` is already used at cpp:920. No compile error found; Jazzy CI is still the first compile of the .cpp. Caller paths: Jazzy `computeControl` calls `setPlannerPath` (new goal, and `updateGlobalPath` on pre-emption) inside its try block, and `setPlan` throws before `end_pose_`/`current_path_` are stored; the follower throws before touching `current_segment_`, `last_goal_` or `global_plan_`. The decorator's per-cycle `setPlan(reshaped)` stays finite (stations from `resampleStations`, `setRPY` orientations, and a NaN robot position only picks station 0 in `planCorridorOffsets`), so a NaN vessel pose still reaches the follower's `NoValidControl` and is not turned into an `INVALID_PATH`. The command check only runs on a non-finite twist; NaN propagates through `std::max`/`std::clamp` to both components, so it is caught. Zero quaternions are finite and pass. No BT branches on the follow_path error code, so `UNKNOWN` -> `NO_VALID_CONTROL` changes nothing there.

Ran: standalone `test_cursor_scan` (g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS, Rolling message headers): 15 passed; `test_path_geometry` 23 passed and `test_plan_cursor` 10 passed (they include the changed header); cppcheck 2.19 clean on the .cpp and header; a tf2 check showing `adjustPathOrientations`' axis-angle quaternion is NaN for exact east/west legs (finding 4); Claude adversarial (fresh subagent); cross-model gemini + codex (both complete). Not run: colcon build/test (no Jazzy here); linters (#98).

Dismissed: publishing the path before validation (Claude, gemini, codex) — the topic is `received_global_plan`, and showing the rejected plan helps diagnose it. A zero vessel quaternion giving a yaw of 0 (gemini, codex) — the vessel pose comes from TF, which rejects denormalised quaternions. Re-raised and already deferred: the zero-length segment (#118, gemini), the done latch (part 3, codex), and controller-level tests (slice 5, gemini).

### Findings
- [x] (suggestion) Add a test for an all-zero quaternion. Today `straightLine` and the `good` pose use w=1, so nothing locks in the requirement that `isFinitePose`/`firstNonFinitePose` accept a zero quaternion; add one `EXPECT_TRUE` and one `-1` check. — `marine_nav_crabbing_path_follower/test/test_cursor_scan.cpp:249`
- [x] (suggestion) `pid_->reset()` keeps the integral when the ROS parameter `pid.save_i_term` is true (PidROS reads it in `initialize_from_ros_parameters`). The comment's claim that a poisoned integral is cleared then fails. Use `pid_->reset(false)` if Jazzy's PidROS has it; otherwise soften the comment. Not reachable with today's finite, clamped inputs. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1129`
- [x] (suggestion) Finite but huge coordinates (|x| ~ 1e308) overflow `segment_distance`/`progress` to Inf, and the scan reports done with a finite zero command (gemini, codex). Set `non_finite_input` when the derived values are not finite. Cheap, and it closes the last silent-done path. — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:473`
- [x] (out of scope) `marine_nav_utilities::adjustPathOrientations` (used by the BT's `FixPathOrientations` on `{goals}`) builds `tf2::Quaternion(x_axis.cross(dir), theta)`, which is NaN (x,y,z) for an exactly east or west leg whose input orientation was invalid, for example a zero quaternion. Smac copies the goal orientation into the plan only when start and goal share a cell (smac_planner_hybrid.cpp:429-432). In that corner the new `setPlan` check now aborts with `INVALID_PATH`; before, the orientation was ignored. Pre-existing; open an issue to use atan2/`setRPY` there. — `marine_nav_utilities/src/utilities.cpp:70`
- [x] (out of scope) `AvoidanceController::setPlan` stores `nominal_plan_`, clears `prev_offsets_` and restores the speed limit before `primary_->setPlan` can throw `InvalidPath`. This is harmless today because the server terminates the action and the next goal's `setPlan` overwrites the state, but validating first (or assigning after) would keep the decorator consistent. — `marine_nav_avoidance_controller/src/avoidance_controller.cpp:337` (deferred: opened as rolker/unh_marine_navigation#120 at the Checkpoint of 2026-11-30 09:46; outside this follower)

## Checkpoint
**Status**: complete
**When**: 2026-11-30 09:46 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: publish
**Decision**: address

Asked: "Narrow the plan check to what the follower actually reads (so F1 cannot abort a line that worked before), fix F2 to F4, and review once more before publishing?" Owner's answer: "Fix F1 to F4, then publish (Recommended)". To address: F1, the `setPlan` check rejects a non-finite orientation in a plan pose, which the follower did not read before, and `adjustPathOrientations` can produce one for an exactly east or west leg, so narrow the plan check to what the follower reads; F2, a test that a zero quaternion is accepted; F3, `pid_->reset()` keeps the integral when `pid.save_i_term` is true; F4, finite but huge coordinates overflow to Inf and the scan reports done.

Asked whether to open two issues (the NaN quaternion in `adjustPathOrientations`, the avoidance decorator's `setPlan` ordering); owner's answer: "Open both (Recommended)". Both opened.

## Implementation
**Status**: complete
**When**: 2026-11-30 09:51 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-117 at `8aa5551`
**Addressed**: Local Review (Pre-Push) at `feea679` (2026-11-30 09:27 -05:00), as decided at the Checkpoint of 2026-11-30 09:46 (F1 to F4)
**Commits**: cd5de3a (F1), bce059c (F2), f776e49 (F3), 83da116 (F4), 8aa5551 (deferral)

### Actions
- [x] F1 (out of scope finding 4 plus the owner's decision): `setPlan` now checks only the x/y position of each plan pose (`firstNonFinitePosition`, replacing `firstNonFinitePose`); a NaN plan orientation no longer aborts with `INVALID_PATH`. The root cause in `adjustPathOrientations` is #119. The vessel check (`isFinitePose`, position and orientation, `NoValidControl`) is unchanged. Tests: `PlanValidation.EveryPosePositionIsChecked`, and `PlanValidation.NonFinitePlanOrientationWithFinitePositionIsAccepted` (NaN quaternion and NaN z with finite x/y accepted, with the reason in a comment). — `path_geometry.hpp` `firstNonFinitePosition`, `crabbing_path_follower.cpp` setPlan (cd5de3a)
- [x] F2 (suggestion): `PlanValidation.ZeroQuaternionIsFiniteAndAccepted`: `isFinitePose` accepts an all-zero quaternion, and `firstNonFinitePosition` returns -1 for a plan with one. — `test_cursor_scan.cpp` (bce059c)
- [x] F3 (suggestion): the non-finite-command path calls `pid_->reset(false)`, which clears the integral whatever `pid.save_i_term` says; the staleness reset still calls `reset()` and honours the parameter. Comment says why. — `crabbing_path_follower.cpp` command check (f776e49)
- [x] F4 (suggestion): `scanForward` sets `non_finite_input` when `segment_distance`, `vehicle_distance`, `progress` or `sin_error_azimuth` is not finite (huge finite coordinates overflowing). The follower's throw there (`InvalidPath`) is now reachable for that case, so its comment and message say so and the message prints the vehicle position. Test: `ScanForward.OverflowingCoordinatesAreFlaggedNotDone` (an Inf-length segment, and a vehicle at (1.5e308, 1.5e308) that used to scan to done). — `path_geometry.hpp` scanForward (83da116)
- [x] (out of scope) `adjustPathOrientations` NaN quaternion — `marine_nav_utilities/src/utilities.cpp:70` (opened as #119; this branch's side answered by F1)
- [x] (out of scope) Avoidance decorator `setPlan` ordering — `avoidance_controller.cpp:337` (deferred: opened as #120)

### What the follower reads from a plan pose (evidence for F1)
Every use of `global_plan_.poses` / the `path.poses` passed to `setPlan` in `crabbing_path_follower.cpp` and `path_geometry.hpp`:
- `pose.position.x/y`: `setPlan` goal-move test (`poses.back()`), `mapCursorToNewPath`, the back-step `alongTrackProjection`, `scanForward`, `lookaheadPoint` / `lookaheadSegmentAzimuth` (base heading), `circumscribedRadius` (curvature regulator), and the visualization markers.
- `pose.position.z`: interpolated by `lookaheadPoint` into `la_point`/`foot_point`/`half_point`, but consumed by nothing (`circumscribedRadius` uses x/y); copied into marker points (display only). Not a control input, not checked.
- `header.stamp` of the current segment's two poses (`p1`, `p2`): segment speed. `header.frame_id` of `poses.front()`: marker frame.
- `pose.orientation`: read nowhere. The plan is also republished whole on `received_global_plan`, untouched. The follower gives nothing back to the avoidance decorator but the command (the decorator calls only `setPlan`, `computeVelocityCommands`, `setSpeedLimit` and lifecycle methods on it), and it does not use the `goal_checker` pointer. The goal checker's goal comes from the controller server (`end_pose_ = path.poses.back()`, navigation2 `origin/jazzy` `controller_server.cpp:635`), not from the follower, so the follower's check never protected it; that is unchanged from before this branch. The old `isFinitePose` comment claiming the goal checker reason was corrected.

### PidROS API (F3)
Read from ros-controls/control_toolbox on GitHub (no local Jazzy checkout; only the Rolling header under /opt/ros/rolling was local): branch `jazzy` at `8a34243` and tags 3.2.0, 4.0.0, 4.1.0, 4.4.0 to 4.11.1. Jazzy released 3.2.0-3.5.0 and 4.0.0-4.11.1 (ros2-gbp release tags; rosdistro now 4.11.1). `void reset(bool save_i_term)` exists from 4.0.0 (as `save_iterm`) on; 3.x has only `reset()`. On `jazzy`, `PidROS::reset()` reads `<prefix>save_i_term` and calls `reset(save_i_term)`; `Pid::reset(false)` zeroes the error terms and `cmd_` and calls `clear_saved_iterm()` (`i_term_ = 0`). The follower already calls `initialize_from_args(p, i, d, u_max, u_min, AntiWindupStrategy, bool)`, which first appears in 4.5.0, so every control_toolbox it compiles against has `reset(bool)`.

### Verification
- Standalone builds (g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS, Rolling message headers, -lgtest -pthread, output in the scratchpad), no warnings: `test_cursor_scan` `[  PASSED  ] 18 tests.`; `test_path_geometry` `[  PASSED  ] 23 tests.`; `test_plan_cursor` `[  PASSED  ] 10 tests.`
- cppcheck 2.19 (`--enable=warning`) on the .cpp and the header: clean.
- **Not compiled**: `crabbing_path_follower.cpp` (setPlan check, the `reset(false)` call, the scan throw message); no Jazzy and no Nav2 on this machine, and the package does not build on Rolling. Jazzy CI after the host's push is its first compile. No colcon build/test and no linters run (#98).

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-11-30 09:58 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-117 at `316e5aa`
**Base**: origin/jazzy
**Depth**: Deep (reason: whole-diff classification at round 4, 1127 changed lines incl. records; vessel controller code)
**Must-fix**: 0 | **Suggestions**: 2
**Round**: 4 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Round 3's F1-F4 are addressed by cd5de3a, bce059c, f776e49, 83da116, and they are correct. F1: by reading, no plan-pose orientation or z reaches the command; the only orientation read is `tf2::getYaw(pose_in_plan.pose.orientation)` (the vessel pose, checked first); plan z is interpolated by `lookaheadPoint` but `circumscribedRadius` uses x/y only. F3: control_toolbox has `PidROS::reset(bool)` from 4.0.0 (`save_iterm`) on; `initialize_from_args(..., AntiWindupStrategy, bool)` is absent in 4.4.0 and present in 4.5.0, so the follower already needs 4.5+; rosdistro jazzy releases 4.11.1, where `PidROS::reset(bool)` forwards to `Pid::reset`, which calls `clear_saved_iterm()` when false. F4: cannot fire on real coordinates: a probe of plans at 3e5, 5e6, 1e7, 1e8 and 1e12 m (vehicle on, ahead and behind, and at the origin) raised no flag; it fires only near 1e308. Compile read against navigation2 `origin/jazzy`: no stale `firstNonFinitePose` reference, `reset(false)` is unambiguous; no compile error found. Jazzy CI is still the first compile of the .cpp.

Ran: standalone g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS builds (Rolling message headers), no warnings: `test_cursor_scan` 18, `test_path_geometry` 23, `test_plan_cursor` 10 passed; the overflow probe; cppcheck (`--enable=warning`) clean on the .cpp and header; Claude adversarial (fresh subagent); cross-model gemini + codex (both complete). Not run: colcon build/test (no Jazzy here); linters (#98).

Dismissed or already settled: publishing the plan before validation and the zero vessel quaternion (gemini; both dismissed at round 3); zero-length segment (gemini, #118); done latch off-track (codex, part 3); controller-level tests (gemini, slice 5); the error message printing only linear.x/angular.z (gemini; the other components are never set). Codex's "NaN PID output is zeroed by `clampPostScheduleCrab` before the command check" is pre-existing, deliberate (#100). It cannot poison the integral: control_toolbox 4.11.1 `Pid::compute_command` returns NaN for a non-finite error before it updates `i_term_`, and the scan check keeps the error finite. Huge plan coordinates beyond the scan reaching the look-ahead (Claude adversarial) need |x| near 1e308; below threshold.

### Findings
- [ ] (suggestion) Overflow caused only by the vessel sample (a normal plan, vehicle near 1e308, the case in `OverflowingCoordinatesAreFlaggedNotDone`) throws `InvalidPath` and aborts at once, blaming the plan, whereas the owner's policy for a bad vessel sample is `NoValidControl` (ride-through). Throw `NoValidControl` when `scan.segment_distance` is finite (vessel-side overflow) and keep `InvalidPath` for segment overflow. Raised by Claude adversarial, gemini and codex. Pathological input; the failure is a safe abort with a clear message. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:902`
- [ ] (suggestion) The comment says `reset(bool)` exists "in every control_toolbox 4.x release (4.1 on)"; it is 4.0 on (4.0.0's `pid_ros.hpp:179`, `reset(bool save_iterm)`). One-word fix, no effect on the build: the follower needs 4.5+ anyway. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1136`
- [ ] (out of scope) A NaN orientation on the plan's final pose now steers the line, but Jazzy's controller server copies `poses.back()` into `end_pose_`, and `SimpleGoalChecker`'s yaw test (`fabs(NaN) <= tol`) is never true, so such a line ends on zero commands and the progress checker aborts it instead of succeeding. This is the same as on `origin/jazzy`; round 3's check aborted it at once with INVALID_PATH. Add it to #119; the new setPlan comment could mention it. — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:397`

## Checkpoint
**Status**: complete
**When**: 2026-11-30 10:10 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: publish
**Decision**: publish

Asked: "Publish now (push the branch and open the pull request to `jazzy`, `Part of #117`), with F1 and F2 taken in the first fix round after CI's first compile, if there is one?" Owner's answer: "Publish (Recommended)". Round 4's two suggestions (vessel-side overflow should throw `NoValidControl`; the "(4.1 on)" comment should say 4.0) stay open for the first fix round after publish. Also asked whether to post the goal-checker consequence as a comment on issue 119; owner's answer: "Post it (Recommended)". Posted.

## Integrated Review
**Status**: complete
**When**: 2026-11-30 10:17 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #121 at `eeba1a7`
**Sources**: 2 (Local Review (Pre-Push) @ `316e5aa` (covers eeba1a7 via bookkeeping), CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

No hosted review and no conversation comment on the pull request; Copilot was not requested (not a gap). CI on `eeba1a7`: `build-and-test (jazzy)` success (run 46447338729, first real compile of `crabbing_path_follower.cpp`; 281 tests, 0 failures, `test_cursor_scan` passed); `build-and-test (rolling)` skipped by design on pull requests to `jazzy`. Both open findings below were checked against the code at the head and still apply; the owner's publish checkpoint keeps them for the first fix round after publish.

### Findings
- [x] (suggestion, Local Review (Pre-Push) @ `316e5aa`) Overflow caused only by the vessel sample (a normal plan, vehicle near 1e308) throws `InvalidPath` and aborts at once, blaming the plan, whereas the owner's policy for a bad vessel sample is `NoValidControl` (ride-through). Throw `NoValidControl` when `scan.segment_distance` is finite (vessel-side overflow) and keep `InvalidPath` for segment overflow; adjust `OverflowingCoordinatesAreFlaggedNotDone` or add a follower-level note as needed. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:902`
- [x] (suggestion, Local Review (Pre-Push) @ `316e5aa`) The comment says `reset(bool)` exists "in every control_toolbox 4.x release (4.1 on)"; it is 4.0 on (4.0.0's `pid_ros.hpp:179`). Change "4.1 on" to "4.0 on". — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1136`
- [x] (out of scope, Local Review (Pre-Push) @ `316e5aa`) NaN orientation on the plan's final pose: Jazzy's `SimpleGoalChecker` yaw test never passes, so the line ends on zero commands and the progress checker aborts it (same as `origin/jazzy`). Deferred to #119; posted there as a comment with the owner's yes (Checkpoint 2026-11-30 10:10). — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:397`

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-11-30 10:18 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: findings
**Decision**: address

Asked: "Fix F1 and F2 in one fix round now (CI needed none of its own), or go to the merge steps with both deferred?" Owner's answer: "Fix F1 and F2 (Recommended)". F1: vessel-side overflow in the scan throws `NoValidControl`, segment overflow stays `InvalidPath`. F2: the comment's "4.1 on" becomes "4.0 on".

## Implementation
**Status**: complete
**When**: 2026-11-30 10:19 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #121 at `2750321`
**Addressed**: Integrated Review at `eeba1a7` (2026-11-30 10:17 -05:00)
**Commits**: 5f43d97, 2750321

### Actions
- [x] F1: `scanForward` now says which side was bad (`CursorScan::bad_segment`: true for a NaN/Inf segment end point or an overflowing segment length, false for a NaN/Inf vehicle or a vehicle distance that overflows past a finite segment). The follower throws `InvalidPath` for a bad segment and `NoValidControl` for vessel-side overflow (ride-through, cursor unmoved), each message naming the bad input. Tests: `OverflowingCoordinatesAreFlaggedNotDone` checks both sides, and the NaN vehicle / NaN plan pose tests check the flag. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:902`, `path_geometry.hpp` (5f43d97)
- [x] F2: "4.1 on" changed to "4.0 on" in the reset(bool) comment. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1136` (2750321)

### Checks
- Standalone g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS builds (no warnings): test_cursor_scan `[  PASSED  ] 18 tests.`, test_path_geometry `[  PASSED  ] 23 tests.`, test_plan_cursor `[  PASSED  ] 10 tests.`
- `crabbing_path_follower.cpp` not compiled here (no Jazzy; the package does not build on Rolling): Jazzy CI after the host's push is the compile check.

## Local Review
**Status**: complete
**When**: 2026-11-30 10:26 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**PR**: #121 at `73c0f01`
**Depth**: Deep (reason: whole-diff size, 7 files +1196 -41; fix-round re-review scoped to 5f43d97 and 2750321 per handoff)
**Must-fix**: 1 | **Suggestions**: 1

CI on `73c0f01`: `build-and-test (jazzy)` pass (run 46449135894, 5m22s); `build-and-test (rolling)` skipped by design on pull requests to `jazzy`. Ran: the six pure test binaries built standalone (g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS, Rolling message headers), 90 tests, all pass, no warnings (`test_crabbing_control` needs rclcpp and is not standalone); cppcheck clean on the touched lines; Claude adversarial pass scoped to the two commits; cross-model on the whole PR diff: gemini complete, codex complete. 2750321 (4.1 to 4.0) is correct. Already settled, not re-raised: zero-length segment (#118), zero vessel quaternion and publishing the plan before validation (dismissed at round 3), controller-level tests (slice 5). Outside the two commits and not raised as a finding: codex says `clampPostScheduleCrab` (pre-existing) turns a non-finite crab angle into 0 before the final `isFiniteTwist` check, so a NaN PID output skips the reset path that the "last line of defence" comment describes; left for triage to weigh.

### Findings
- [x] (must-fix) The new comment says "The cursor has not moved either way", but the backward re-localization runs `current_segment_--` before `scanForward`. Before this round, the overflow threw `InvalidPath` (abort), so that did not matter. With `NoValidControl` the decrement survives into the retry. Example: an eastbound line, cursor 3, vessel at (-1.5e308, ±1.5e308); the back-step projection is -Inf, so the cursor steps back, and then the scan overflows with a finite segment. Every bad sample inside `failure_tolerance` steps the cursor back one more segment, which defeats the one-step bound on a weave. Fix: compute the candidate cursor in a local and commit it only after the scan succeeds (or correct the comment). Found by Claude adversarial and codex; gemini flagged the same risk. — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:906` (back-step at :879-887)
- [x] (suggestion) "A finite segment length means the overflow came from the vehicle" does not hold when the plan itself sits at huge finite coordinates and the vessel is sane. Example: a=(1.5e308, 1.5e308), b=(1.4e308, 1.5e308), vehicle (0, 0): `segment_distance` is finite, `vehicle_distance` is Inf, so `bad_segment` is false. That gives `NoValidControl` with a message blaming the vessel for a plan fault, ridden through until `failure_tolerance` runs out (or indefinitely when it is -1). Possible fix: treat the input as plan-side when `hypot` of an end point overflows, or vessel-side only when the vehicle's own `hypot` overflows. — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:502`

## Implementation
**Status**: complete
**When**: 2026-11-30 10:28 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #121 at `4049e59`
**Addressed**: Local Review at `73c0f01` (2026-11-30 10:26 -05:00)
**Commits**: ea74cc8, c403c87, 4049e59

### Actions
- [x] (must-fix) The backward re-localization decremented `current_segment_` before a scan that could end in `NoValidControl`, so each bad sample stepped the cursor back once more. The back-step now goes into a local `start_segment`; `current_segment_` is assigned only after `scanForward` accepts the input (ea74cc8) — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp` (back-step and scan block). State checked for every cycle that ends in `NoValidControl` from bad input (the non-finite vessel pose and the vessel-side scan overflow), plus the `computeVelocityCommands` wrapper: `current_segment_` (was the only member changed; now local until accepted); `last_update_time_`, `pid_` (reset/compute), `slew_initialized_` and `slewed_cross_track_error_` (all assigned only after the scan block); `desired_speed_`, `speed_limit_`, `speed_limit_is_percentage_` (read only; the snapshot and `target_speed` are locals); `cmd_vel`, `pose_in_plan`, `p1`/`p2` (locals); the TF transform (reads `tf_` only); the wrapper's catch only logs. No member state changes on those cycles now.
- [x] (suggestion) Overflow classification: `scanForward` now blames the vessel only when every segment end point coordinate is within `kSaneCoordinateLimit` (DBL_MAX / 4) and a vehicle coordinate is beyond it; anything else, including a case it cannot tell, is plan-side (`InvalidPath`). With the plan in that bound, a distance to the vehicle can overflow only when a vehicle coordinate exceeds about 0.45 DBL_MAX. The reviewer's example (a=(1.5e308, 1.5e308), b=(1.4e308, 1.5e308), vehicle (0, 0)) and a both-huge case are a new test, `ScanForward.OverflowFromAFarPlanIsBlamedOnThePlan`; the follower comment and `InvalidPath` message updated (c403c87) — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp` (`scanForward`, `CursorScan::bad_segment`), `test/test_cursor_scan.cpp`
- [x] (triage note, not a box) A NaN PID output was zeroed by `clampPostScheduleCrab` before the final `isFiniteTwist` check, skipping its PID reset. Added a finiteness check of the PID output where it is computed, with the same `reset(false)`, slew reset and `NoValidControl`; `clampPostScheduleCrab` and its #100 design are unchanged. The final check's comment now says which state has already advanced (cursor, `last_update_time_`, slewed error, PID) and that the PID and slew limiter are reset (4049e59) — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp`

### Checks
- Standalone g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS builds against /opt/ros/rolling headers, no warnings: `test_cursor_scan` `[  PASSED  ] 19 tests.`; `test_path_geometry` `[  PASSED  ] 23 tests.`; `test_plan_cursor` `[  PASSED  ] 10 tests.`
- `crabbing_path_follower.cpp` was not compiled (no Jazzy on this machine; the package does not build on Rolling); Jazzy CI after the host's push is its compile check.

## Local Review
**Status**: complete
**When**: 2026-11-30 10:35 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #121 at `152171c`
**Depth**: Standard (reason: whole-PR diff about 1.3k lines on a cmd_vel controller; fix round scoped to ea74cc8, c403c87, 4049e59)
**Must-fix**: 0 | **Suggestions**: 0

Scope: the three fix commits since `73c0f01` and how they interact with the rest of the code. ea74cc8: with finite inputs the cursor and the command are identical to `73c0f01`. The scan starts from the same value and its result is committed the same way at `crabbing_path_follower.cpp:934`. Nothing in :885-934 reads `current_segment_`; the only other reader is the generic `std::exception` log at :780, and `scanForward` cannot throw. p1/p2, look-ahead, markers and the done return all read the cursor after the commit. 4049e59: `compute_command` is called once (:975) and the check covers it. The guard is `!std::isfinite`, so a finite output never trips it. c403c87: with every coordinate within DBL_MAX/4, every difference is at most DBL_MAX/2, so no distance can overflow. The vessel is therefore blamed only when the overflow is its own, and every case the scan cannot tell apart is plan-side.

Verified: the standalone pure tests (test_cursor_scan 19, test_path_geometry 23, test_plan_cursor 10) pass under g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS with no warnings. Jazzy CI `build-and-test (jazzy)` passes on `152171c` (4m52s); Rolling is skipped. The Claude adversarial pass found no defects. Gemini and codex both completed. Every finding they raised is settled or deferred, or is a pathological-input refinement: the zero command once done (part 3), the zero-length segment (#118), publishing before validation, the zero quaternion, and the controller-level harness (slice 5). Gemini also suggested a magnitude check in setPlan for coordinates around 1e160 to 1e307; that is unverified, pathological, and below the suggestion threshold.

### Findings
- [ ] No issues found. LGTM.

## Integrated Review
**Status**: complete
**When**: 2026-11-30 10:36 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #121 at `152171c`
**Sources**: 2 (Local Review @ `152171c`, CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

No hosted review and no conversation comment on the pull request; Copilot was not requested (not a gap). CI on `152171c`: `build-and-test (jazzy)` success (run 46450933214, 4m52s); `build-and-test (rolling)` skipped by design on pull requests to `jazzy`. Since the previous Integrated Review (at `eeba1a7`), its two open suggestions were fixed (5f43d97, 2750321); the Local Review at `73c0f01` raised one must-fix and one suggestion (and a triage note), all answered (ea74cc8, c403c87, 4049e59) and closed in the Implementation entry; the Local Review at `152171c` approved with no findings. The `sources` helper returns no open local finding at this head; the only dropped entry is the Pre-Push review at `316e5aa` (stale), whose three findings the previous Integrated Review already ruled on. Deferred with the owner's knowledge: #118 (zero-length segment), #119 (NaN plan orientation), #120 (avoidance decorator setPlan order), the zero command once done (part 3 of #117), the controller-level test harness (slice 5), linters not run by CI (#98, stated in the pull request text).

### Findings
None open.

### False positives
None.

## Local Review
**Status**: complete
**When**: 2026-11-30 10:39 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #121 at `152171c`
**Depth**: Deep (reason: cold read, cross-model only: codex, per handoff; 1373 changed lines)
**Must-fix**: 0 | **Suggestions**: 0

Cold read: Codex alone, given the title, URL and diff only (no earlier review entries or findings). Codex completed (EXIT=0) with three findings; on the lead's judgment each restates an item already tracked or decided by the owner, so none is new and none is open.

### Findings
- [x] (known; codex rated must-fix) Done sentinel latches once the boat crosses the final segment's end plane while still outside goal tolerance, and the follower then returns zero every cycle; wants controller-entry coverage — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:934` — restates the zero command once the path is done (part 3 of #117) and the missing controller-level harness (slice 5)
- [x] (known; codex rated must-fix) Vessel pose check accepts an all-zero quaternion (tf2::getYaw gives 0), so the follower steers from a fabricated heading — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:845` — considered and dismissed by the owner
- [x] (known; codex rated suggestion) `setPlan` publishes the path before validating it, so a rejected NaN/Inf plan still reaches subscribers — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:688` — considered and dismissed by the owner

## Integrated Review
**Status**: complete
**When**: 2026-11-30 10:40 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: 6115189327

**PR**: #121 at `152171c`
**Sources**: 3 (Copilot @ `152171c` could-not-review notice, Local Review @ `152171c` cold read (codex), CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

Outside reviewer: `copilot-pull-request-reviewer[bot]` review 6115189327 on `152171c` (COMMENTED) says "Copilot was unable to review this pull request because the user who requested the review has insufficient remaining quota." It holds no findings only because its own words say it could not review; no inline comments, no conversation comments. Its `copilot-pull-request-reviewer` check-run shows failure for the same reason; it is not CI. In its place the loop ran one cold read: the Local Review at `152171c` (Deep, cross-model only: codex), verdict approved. Its three Codex findings are each recorded there as checked and known: the zero command once done (part 3 of #117, with the controller-level harness in slice 5); the all-zero vessel quaternion (dismissed by the owner at round 3); `setPlan` publishing before validation (dismissed by the owner at round 3). The `sources` helper returns no open local finding at this head. The only dropped entry is the Pre-Push review at `316e5aa` (stale), already ruled on by an earlier Integrated Review. CI on `152171c`: `build-and-test (jazzy)` pass (run 46450933214, 4m52s); `build-and-test (rolling)` skipped by design on pull requests to `jazzy`. The commits after `152171c` (aa99ed5, ff18126, 2c943d3) are progress records only. Deferred with the owner's knowledge: #118, #119, #120, the zero command once done (part 3 of #117), the controller-level test harness (slice 5), linters not run by CI (#98).

### Findings
None open.

### False positives
None.

## Checkpoint
**Status**: complete
**When**: 2026-11-30 10:42 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Asked: "Merge pull request 121 into `jazzy` with a merge commit?" with CI passing on `152171c`, nothing open, Copilot requested and not available ("insufficient remaining quota"), the Codex cold read approved, and the issue staying open (`Part of #117`, five slices remain). Owner's answer: "Merge".

## Checkpoint
**Status**: complete
**When**: 2026-11-30 10:56 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: plan
**Decision**: revise

Pull request #121 (part 1) merged into `jazzy` as `d8677f5`; the issue stays open (`Part of #117`, five slices remained). Asked: "Plan slice 2 alone as the issue says, or take slices 2 and 3 together in one pull request (three field commits, still a prefix of the field branch)?" Owner's answer: "Slices 2 and 3 together (Recommended)". So the next part is field commits `2f3879e`, `55aa7b6` and `a7f3dbd` in one pull request, and the issue is delivered in five pull requests, not six. The plan is refreshed for that part.

## Plan Authored
**Status**: complete
**When**: 2026-11-30 11:20 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-117/plan.md` at `10f91a6`

Revised for part 2 (field commits 2f3879e, 55aa7b6, a7f3dbd as one pull request; five pull requests in all, part 1 marked delivered). Trial merge conflicts only in crabbing_path_follower.cpp (computeVelocityCommandsImpl, re-localisation hunk); the plan resolves it with a local start_segment seed so a7f3dbd's sentinel step-back never writes the member before the scan accepts the input. Adds a pin test and an optional throttled done log as follow-ups.

## Plan Review
**Status**: complete
**When**: 2026-11-30 11:00 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #117 — Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo
**Plan**: `.agent/work-plans/issue-117/plan.md` at `10f91a6` (revised for part 2; the earlier Plan Review covered part 1's version)
**Branch**: `feature/issue-117`
**Serves**: none (the project keeps no goals or design document).

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One pull request: a `--no-ff` merge of three field commits (one hand-resolved hunk) plus two small follow-ups. Parts 3-5 deferred with the issue review's findings kept against them. |
| Issue alignment | Good | Matches the owner's 2026-11-30 decisions (slices 2+3 as part 2, merge not cherry-pick, target `jazzy`, records ride, CI-only Jazzy verification, behaviour defaults left to parts 3 and 5). |
| File targeting | Good | Re-ran `git merge-tree --write-tree --name-only HEAD a7f3dbd`: exactly one conflicted file, `crabbing_path_follower.cpp`, as the plan says. The top-of-function early-return hunk auto-merges into the field version (with the member write), which the plan's resolution explicitly undoes. |
| Consequences | Good | Drift-back recovers; past-end-and-outside-tolerance still sits on zero with nothing aborting it, routed to part 3; part 5's past-end steering routed. |
| Principle alignment | Good | Resolution keeps part 1's guarantees; follow-up test pins them and fails on the unadjusted field resolution (cursor would read 0, not the sentinel). Verification stated plainly (Jazzy CI gate, g++ extra). |
| ADR compliance | Good | ADR-0013 records ride in the pull request; no other ADR triggered. |
| ROS conventions | Good | No parameter, topic or QoS change; `test_depend tf2_ros` and test-target deps only. |

### Resolution check (read, not run)

Read the current `computeVelocityCommandsImpl` (HEAD `45b6270`) and `a7f3dbd`'s version and diff. For finite input, seeding `int start_segment = std::min(current_segment_, segment_count - 1)` behind the early return `current_segment_ < 0 || segment_count == 0` gives the same cursor and command as the field commit in every case it handles:
- On the sentinel, boat still past the end: start = last segment; back-step does not fire (proj >= 0); `scanForward` reports done, `scan.segment` = sentinel; `current_segment_` = sentinel; zero. Same as field.
- On the sentinel, drifted back alongside the last segment: start = last; scan stays there, not done; tracks. Same.
- On the sentinel, drifted behind the last segment's start (3+ poses): start = last >= 1, proj < 0, start-- ; scan from there. Same one-step bound as field.
- 2-pose line on the sentinel: start = min(1, 0) = 0; guard `start_segment > 0` false; scan from 0. Same as field (which writes 0 to the member and skips the guard).
- New plan: `setPlan` resets to 0 or re-maps via `mapCursorToNewPath`, which clamps a sentinel/out-of-range old index to `[0, new_poses.size()-2]`; both versions then behave identically. The removed `current_segment_ > segment_count` early return was a silent zero; now clamped by the `std::min`, same as the field `>=` clamp.
- `FollowerDoneTest.DriftingBackAlongsideTheLineReEngages` (50,0 -> 110,5 -> cursor 1 -> 90,5 -> cursor 0, positive speed) and `...MultiSegmentLineReEngagesOnTheLastSegment` (75,0 -> 120,0 -> cursor 2 -> 80,2 -> cursor 1) trace to the asserted values under the resolution, unmodified. `current_segment_` is protected in the current header, so `TestFollower::cursor()` compiles; `makeNode()` has a defaulted argument.
- Reads of the cursor in the cycle: before the scan only the DEBUG log and the early return read the member; after `current_segment_ = scan.segment` every read (p1/p2, look-ahead, curvature, PID-failure message, markers) sees the accepted value, as in the field code.
Only intended divergence: a cycle ending in `ControllerTFError` or bad-input `NoValidControl` leaves the cursor on the sentinel (field would have stepped it to the last segment); the next good cycle is identical.

`2f3879e` (33-line header, include guard in package style, under the installed `include/` tree, not included anywhere) and `55aa7b6` (std-only `stall_monitor.cpp` added to the library, not referenced by the follower; `git grep -i stall` at HEAD finds only unrelated comments) change no behaviour: claim confirmed.

### Findings

1. **[Principle alignment]** (Minor) — Optional throttled INFO at the `scan.done` return: `RCLCPP_INFO_THROTTLE` throttles per call site, not per goal, so the first done of a second goal within 10 s of the previous one is silent; and it will likely also print on an ordinary arrival when the boat crosses the last pose inside goal tolerance, since Jazzy's controller_server computes the command before it checks `isGoalReached` on that cycle. Neither is a defect for a diagnostic; word the message so it does not read as a fault ("past the end of the path ... commanding zero until the goal checker or a re-plan ends the goal") and say in the pull request that it can print once on a normal arrival.
2. **[File targeting]** (Minor) — Resolution step 4's grep list of pre-scan cursor reads ("only the DEBUG log, the early return and the seed") omits the `RCLCPP_ERROR` in the `computeVelocityCommands` wrapper (~line 780), which prints `current_segment_` on an unexpected `std::exception`. Under the resolution it prints the sentinel (== segment count) where the field code would print the last segment. Harmless, arguably more accurate; note it in the merge commit message alongside resolution item 5 so a log reader is not puzzled.

### Summary

The conflict resolution reproduces `a7f3dbd`'s behaviour for finite input in every case checked, both field tests pass unmodified by trace, and part 1's no-state-change-on-bad-input and commit-after-scan guarantees hold; the follow-up test pins the one intended divergence. The no-behaviour-change claims for `2f3879e` and `55aa7b6` hold. Ready for implementation.

### Recommended Actions

- [ ] Word the optional INFO line as non-alarming and mention in the pull request that it can fire once on a normal arrival (finding 1).
- [ ] Mention the wrapper ERROR log's cursor value in the merge message with resolution item 5 (finding 2).

## Checkpoint
**Status**: complete
**When**: 2026-11-30 11:04 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: plan
**Decision**: proceed

Asked: "Proceed to implementation with F1 and F2 given to the implementer as directions (neutral wording for the log line; the note in the merge commit message)?" Owner's answer: "Proceed (Recommended)". Directions quoted in the implement handoff: the done log line is worded so it does not read as a fault, and the pull request says it can print once on a normal arrival; the merge commit message notes that the wrapper's ERROR line prints the sentinel as the cursor where the field code would print the last segment.

## Implementation
**Status**: complete
**When**: 2026-11-30 11:07 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-117 at `e19f2a6`

Part 2 (field commits `2f3879e`, `55aa7b6`, `a7f3dbd`):

- `6406846`: `git merge --no-ff a7f3dbd` (brings all three field commits). Conflict in `computeVelocityCommandsImpl` resolved per the plan: `a7f3dbd`'s early return kept, its member write at the top dropped, the local seeded `int start_segment = std::min(current_segment_, segment_count - 1)`, part 1's guard on the local; `current_segment_` is still assigned only after the scan accepts the input. `a7f3dbd`'s two `FollowerDoneTest` cases unchanged. Message notes the wrapper's ERROR line now prints the sentinel as the cursor where the field code printed the last segment.
- `86544bc`: `FollowerDoneTest.NonFinitePoseOnTheSentinelLeavesTheCursorThere` (NaN vessel x on the sentinel throws `NoValidControl`, cursor stays on the sentinel; a good pose re-engages).
- `26a368d`: `RCLCPP_INFO_THROTTLE` (10 s) at the `scan.done` return, worded as a state, not a fault; per call site, not per goal; can print once on a normal arrival.
- `e19f2a6`: draft-review fix in `StallMonitor`: a NaN/Inf first distance seeded the progress reference with 0, after which no progress could ever count (rule 1 trips on a boat making progress). First finite distance now seeds it; new test fails on the field code.

Verification: `test_stall_monitor` 20/20, `test_cursor_scan` 19/19, `test_path_geometry` 23/23, `test_plan_cursor` 10/10, `test_curvature_speed_factor` 15/15, `test_gain_schedule` 17/17, `test_turn_speed_factor` 7/7 (standalone g++ -std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS, no warnings); `avoidance_state_sink.hpp` syntax check with a derived class clean; the INFO macro call syntax-checked against Rolling rclcpp. `crabbing_path_follower.cpp` and `test_crabbing_control.cpp` NOT compiled locally (no Jazzy here, follower does not build on Rolling); Jazzy CI is the check.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-11-30 11:16 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-117 at `266262c`
**Base**: origin/jazzy
**Depth**: Standard (reason: ~1100 lines in a vessel controller package; safety-critical path, not security or cross-layer)
**Must-fix**: 0 | **Suggestions**: 7
**Round**: 1 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Merge resolution checked against `a7f3dbd`: for finite input the merged code gives the same cursor and command as the field commit in every case (on the sentinel past the end, drifted back alongside the last segment, drifted behind its start, 2-pose plan, new plan); the only difference is the intended one (a bad-input cycle on the sentinel leaves the cursor there). Jazzy API read for the harness (`Costmap2DROS(const std::string &, const bool & = false)`, protected `global_frame_`, `GoalChecker` signatures, `configure` WeakPtr) and `RCLCPP_INFO_THROTTLE(logger_, *clock_, ...)`: no compile error found; the three `FollowerDoneTest` cases traced to pass. Pure tests built with g++ -Wall -Wextra -D_GLIBCXX_ASSERTIONS: test_stall_monitor 20, test_cursor_scan 19, test_path_geometry 23, test_plan_cursor 10, all pass; cppcheck clean on the new files. Not run: the follower library and test_crabbing_control (Jazzy CI only). Cross-model: gemini and codex completed; their must-fix ratings on StallMonitor are taken as suggestions because the monitor is not wired in this part. Dismissed: shared throttle static (one control thread; per-call-site is documented), Inf timestamps, signed `segment_count` (`std::max<int>(0, ...)` covers it), header-only typeinfo across plugins, diagnostics showing 0.0 m when no distance was seen.

### Findings
- [ ] (suggestion) StallMonitor: `zero_command_s_` is not cleared on a nonzero command during an avoidance or at-goal hold, so time left from before the hold can trip rule 2 on the first cycle after it; fix before part 3 wires the monitor — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:157`
- [ ] (suggestion) StallMonitor rule 1: the reference only ratchets down (a 0 or tiny reference after a near-arrival makes later progress impossible or very hard; a same-goal plan that lengthens without the avoiding flag needs added length + 10 m in 30 s; a fixed 0.33 m/s net closure against 1-4 m/s currents); decide re-seeding and a speed-relative threshold before wiring — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:140`
- [ ] (suggestion) StallConfig is not validated: `zero_command_timeout_s <= 0` trips rule 2 at full speed, `min_progress_m <= 0` guarantees rule 1, NaN thresholds silently disable rules; validate when they become parameters in part 3 — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:113`
- [ ] (suggestion) StallMonitor minor: the cycle that records progress re-adds its dt, so the window ends one cycle early; rules 3 and at-goal use `>` while rules 1 and 2 use `>=` — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:186`
- [ ] (suggestion) Stale doc: the `scanForward` comment still says the follower never scans from the sentinel because it returns first, and that the follower checks the sentinel before computing a command; it now clamps to the last segment and scans — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:458`
- [ ] (suggestion) `NeverReachedGoalChecker` counts `isGoalReached` calls ("the follower must not call it") but no test asserts `checker_.reached_calls == 0` — `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp:458`
- [ ] (suggestion) For part 3, not this part: done is declared on the along-track projection alone, so a boat past the end with a cross-track offset larger than the xy goal tolerance (or blocked by a yaw or stopped check while crabbing) gets zero commands (rule 2 in 5 s), or dithers between re-engaging and done (rule 1 in 30 s, cursor on the final segment); the likely cause of most final-segment aborts. Also for the wiring: a goal re-sent within restart_gap_s inherits a latched verdict unless reset() is called; a NoValidControl streak over 2 s clears timers and latch; feed the node clock, not the pose stamp — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:944`

## Checkpoint
**Status**: complete
**When**: 2026-11-30 12:14 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: publish
**Decision**: publish

Asked: "Publish now, take F5 and F6 in the first fix round after CI, and carry F1 to F4 and F7 into part 3's plan (where the monitor is wired in and you decide its default)?" Owner's answer: "Publish; F5, F6 after CI (Recommended)". F5 is the stale `scanForward` comment about the sentinel; F6 is the missing assertion that `NeverReachedGoalChecker.reached_calls == 0`. For part 3's plan: the four StallMonitor suggestions (`zero_command_s_` not cleared during a hold; rule 1's reference only ratchets down and its fixed 0.33 m/s closure; StallConfig not validated; the window one cycle early and mixed `>`/`>=`), the done-on-along-track-only suggestion, and the three wiring hazards the review lists (a re-sent goal inheriting a latched verdict, a `NoValidControl` streak clearing timers, time taken from the pose stamp). Also asked whether to open the design issue "who decides a line is finished"; owner's answer: "Open it (Recommended)". Opened.

## Integrated Review
**Status**: complete
**When**: 2026-11-30 12:19 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #123 at `6d70739`
**Sources**: 2 (Local Review (Pre-Push) @ `266262c` (covers 6d70739 via bookkeeping), CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

### Findings
- [x] (suggestion, Local Review (Pre-Push) @ `266262c`) Stale doc: the `scanForward` comment still says the follower never scans from the sentinel because it returns first, and that the follower checks the sentinel before computing a command; it now clamps to the last segment and scans — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:458`
- [x] (suggestion, Local Review (Pre-Push) @ `266262c`) `NeverReachedGoalChecker` counts `isGoalReached` calls ("the follower must not call it") but no test asserts `checker_.reached_calls == 0` — `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp:458`
- [x] (suggestion, Local Review (Pre-Push) @ `266262c`) StallMonitor: `zero_command_s_` is not cleared on a nonzero command during an avoidance or at-goal hold, so time left from before the hold can trip rule 2 on the first cycle after it; fix before part 3 wires the monitor — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:157` — deferred to part 3's plan (owner, publish checkpoint), where the monitor is wired in
- [x] (suggestion, Local Review (Pre-Push) @ `266262c`) StallMonitor rule 1: the reference only ratchets down (a 0 or tiny reference after a near-arrival makes later progress impossible or very hard; a same-goal plan that lengthens without the avoiding flag needs added length + 10 m in 30 s; a fixed 0.33 m/s net closure against 1-4 m/s currents); decide re-seeding and a speed-relative threshold before wiring — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:140` — deferred to part 3's plan (owner, publish checkpoint); design question is issue #122
- [x] (suggestion, Local Review (Pre-Push) @ `266262c`) StallConfig is not validated: `zero_command_timeout_s <= 0` trips rule 2 at full speed, `min_progress_m <= 0` guarantees rule 1, NaN thresholds silently disable rules; validate when they become parameters in part 3 — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:113` — deferred to part 3's plan (owner, publish checkpoint)
- [x] (suggestion, Local Review (Pre-Push) @ `266262c`) StallMonitor minor: the cycle that records progress re-adds its dt, so the window ends one cycle early; rules 3 and at-goal use `>` while rules 1 and 2 use `>=` — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:186` — deferred to part 3's plan (owner, publish checkpoint)
- [x] (suggestion, Local Review (Pre-Push) @ `266262c`) For part 3, not this part: done is declared on the along-track projection alone, so a boat past the end with a cross-track offset larger than the xy goal tolerance (or blocked by a yaw or stopped check while crabbing) gets zero commands (rule 2 in 5 s), or dithers between re-engaging and done (rule 1 in 30 s, cursor on the final segment); the likely cause of most final-segment aborts. Also for the wiring: a goal re-sent within restart_gap_s inherits a latched verdict unless reset() is called; a NoValidControl streak over 2 s clears timers and latch; feed the node clock, not the pose stamp — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:944` — deferred to part 3's plan (owner, publish checkpoint), where the owner decides the monitor's default

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-11-30 12:19 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: findings
**Decision**: address

Not asked again: the owner answered this at the publish checkpoint of this part, before the pull request existed. Asked then: "Publish now, take F5 and F6 in the first fix round after CI, and carry F1 to F4 and F7 into part 3's plan (where the monitor is wired in and you decide its default)?" His answer: "Publish; F5, F6 after CI (Recommended)". CI has since passed on `6d70739` (306 tests, 0 failures). The two open boxes of the Integrated Review are those two: the stale `scanForward` comment about the sentinel, and the missing assertion that `NeverReachedGoalChecker.reached_calls == 0`.

## Implementation
**Status**: complete
**When**: 2026-11-30 12:20 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #123 at `9679c88`
**Addressed**: Integrated Review at `6d70739` (2026-11-30 12:19 -05:00)
**Commits**: c3779ed, 9679c88

### Actions
- [x] Stale `scanForward` doc: now says the follower seeds the scan from `min(cursor, last segment)` (stepped back at most one by re-localisation) and that the sentinel is the value it stores when the scan reports done; comment only — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:458`
- [x] `EXPECT_EQ(checker_.reached_calls, 0)` added to `FollowerDoneTest::TearDown`, covering all three cases — `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp:525`

### Checks
- Standalone g++ build of `test/test_cursor_scan.cpp` (includes the edited header, -Wall -Wextra -D_GLIBCXX_ASSERTIONS, Rolling headers): `[  PASSED  ] 19 tests.`
- `test_crabbing_control.cpp` not compiled: no Jazzy here and the package does not build on Rolling; Jazzy CI after the host's push is the check.

## Local Review
**Status**: complete
**When**: 2026-11-30 12:30 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #123 at `85bc559`
**Depth**: Standard (reason: whole-PR diff 1262 lines in a vessel controller package; fix round c3779ed + 9679c88 checked in full, cross-model kept per the fix-round rule)
**Must-fix**: 0 | **Suggestions**: 5
**CI**: build-and-test (jazzy) pass (4m45s) at `85bc559`; rolling skipped

c3779ed checked: the comment matches crabbing_path_follower.cpp (start_segment = min(current_segment_, segment_count - 1), one-segment back-step, current_segment_ = scan.segment, which is poses.size() - 1 on done). 9679c88 checked: compiles (public int member) and holds for all three FollowerDoneTest cases; the follower never dereferences goal_checker; CI's test run passed. Cross-model (gemini, codex) items on the StallMonitor reference ratchet, zero_command_s_ and config validation are the deferred part-3 items; segment_count < 0 (it is max<int>(0, ...)), a non-finite now_s (ROS time) and the per-call-site throttle static were dropped as false or not reachable.

### Findings
- [ ] (suggestion) "The follower relies on this" points at scanForward's own clamp, but the follower clamps before calling (it needs to, for its back-step), so that clamp is never used on this path; say the follower does the same clamp itself — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:460`
- [ ] (suggestion) `TheLastMetresStillCountAsProgress` runs 23 s against the default 30 s progress_window_s, so it passes with the half-of-what-is-left rule removed; run it past the window — `marine_nav_crabbing_path_follower/test/test_stall_monitor.cpp:310`
- [ ] (suggestion) The contract says both setAvoiding calls run on the controller_server's control thread, but deactivate runs on the lifecycle thread (after the action server stops); state the ordering, not one thread — `marine_nav_utilities/include/marine_nav_utilities/avoidance_state_sink.hpp:20`
- [ ] (suggestion, for part 3's plan) `avoiding` is checked before `at_goal`, so a boat inside the goal circle with avoidance asserted waits the 120 s avoid cap, not the 30 s at-goal cap; decide the precedence when wiring — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:157`
- [ ] (suggestion, for part 3's plan) A progress sample zeroes no_progress_s_ and then adds that cycle's dt, so rule 1 fires one sample period early (same for the hold caps) — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:186`

## Integrated Review
**Status**: complete
**When**: 2026-11-30 12:35 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #123 at `85bc559`
**Sources**: 2 (Local Review @ `85bc559`, CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

### Findings
- [x] (suggestion, Local Review @ `85bc559`) "The follower relies on this" points at scanForward's own clamp, but the follower clamps before calling (`std::min(current_segment_, segment_count - 1)`, crabbing_path_follower.cpp:894, needed for its back-step), so that clamp is never used on this path; say the follower does the same clamp itself — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/path_geometry.hpp:460` (deferred: carried into part 3's plan (owner, findings checkpoint 2026-11-30: "Carry into part 3"))
- [x] (suggestion, Local Review @ `85bc559`) `TheLastMetresStillCountAsProgress` runs 23 s against the default 30 s progress_window_s, and at -0.5 m/s from 12 m the boat also drops the full 10 m (to 2 m) at 20 s, so the test passes with the half-of-what-is-left rule removed; run it past the window with a drop that is under 10 m but at least half of what is left — `marine_nav_crabbing_path_follower/test/test_stall_monitor.cpp:310` (deferred: carried into part 3's plan (owner, findings checkpoint 2026-11-30: "Carry into part 3"))
- [x] (suggestion, Local Review @ `85bc559`) The contract says both setAvoiding calls run on the controller_server's control thread, but deactivate runs on the lifecycle thread (controller_server's on_deactivate, after the action server stops); state the ordering, not one thread — `marine_nav_utilities/include/marine_nav_utilities/avoidance_state_sink.hpp:20` (deferred: carried into part 3's plan (owner, findings checkpoint 2026-11-30: "Carry into part 3"))
- [x] (suggestion, Local Review @ `85bc559`) Deferred to part 3's plan (owner decision: StallMonitor rule and wiring suggestions go to part 3, design issue #122): `avoiding` is checked before `at_goal`, so a boat inside the goal circle with avoidance asserted waits the 120 s avoid cap, not the 30 s at-goal cap; decide the precedence when wiring — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:157`
- [x] (suggestion, Local Review @ `85bc559`) Deferred to part 3's plan (owner decision, as above; same item deferred in the first triage as "window one cycle early"): a progress sample zeroes no_progress_s_ and then adds that cycle's dt, so rule 1 fires one sample period early (same for the hold caps) — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:186`

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-11-30 12:46 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: findings
**Decision**: merge

Asked: "Fix F1 to F3 in one more small round, or go to the merge steps and carry them into part 3, which reworks the stall monitor and wires the avoidance flag anyway?" Owner's answer: "Carry into part 3 (Recommended)". The three open suggestions (the `scanForward` comment's "the follower relies on this"; `TheLastMetresStillCountAsProgress` not testing the half-of-what-is-left rule; the `AvoidanceStateSink` contract naming one thread) are deferred to part 3's plan. The merge itself is not decided here: the independent read (step 9a) runs first and the merge question goes to the owner again.

## Local Review
**Status**: complete
**When**: 2026-11-30 12:48 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #123 at `85bc559`
**Depth**: Deep (reason: cold read, cross-model only: codex, per handoff; 1262 changed lines, 11 files)
**Must-fix**: 0 | **Suggestions**: 4

Codex (EXIT=0) read the title, URL and diff only. Its finding 1 was must-fix; the lead downgrades it: a trailing repeated pose already left the boat on the latched sentinel before this PR, so it is not a regression, and it is the zero-length-segment defect tracked in #118. Findings 3 and 4 fall under the StallMonitor rules and timing carried into part 3 (#122). Finding 2 is the one new item, low priority.

### Findings
- [ ] (suggestion) Known, #118 (new facet): a repeated final waypoint (zero-length last segment) defeats this PR's re-engagement. The retry starts on that segment, alongTrackProjection returns 0 so there is no step back, and the scan reports done again. Codex graded this must-fix; the lead downgrades it: not a regression, add the case to #118 — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:894`
- [ ] (suggestion) New: the RCLCPP_INFO_THROTTLE timestamp is static per call site, so it is shared by every follower instance in one process. Instances can race on it, and one can suppress another's past-the-end log. Use a per-instance throttle — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:951`
- [ ] (suggestion) Known, StallMonitor rules (part 3, #122): once the progress reference reaches 0, no later progress counts. A boat that drifts off the endpoint and makes steady progress back still runs toward a latched no-progress verdict — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:148`
- [ ] (suggestion) Known, StallMonitor timing/validation (part 3, #122): a NaN timestamp clears a latched verdict and restarts the monitor, and repeated +Inf timestamps can give a NaN dt. Reject non-finite timestamps before any state changes — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:118`

## Integrated Review
**Status**: complete
**When**: 2026-11-30 12:49 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #123 at `85bc559`
**Sources**: 2 (Local Review @ `85bc559` (cold read, cross-model only: codex), CI rollup). No hosted review and no conversation comment on the PR. Copilot was not requested here: on this repository's previous PR (#121) it answered today that it could not review ("insufficient remaining quota").
**Cross-source confirmations**: 0
**CI**: all-pass (`build-and-test (jazzy)` passed at `85bc559`; `build-and-test (rolling)` skipped by design; later commits are progress records only)

### Findings
- [x] (suggestion, Local Review @ `85bc559`) Valid, deferred to #118: a repeated final waypoint (zero-length last segment, e.g. `(0,0) → (0,100) → (0,100)`) defeats this PR's re-engagement; the retry starts on that segment, `alongTrackProjection` returns 0 so there is no back-step, and the scan reports done again. Pre-existing in kind (before this PR the sentinel latched, so the boat stayed done anyway), a new facet of #118's zero-length segments, not a regression. The host will ask the owner whether to add the trailing-repeated-pose case to #118 as a comment — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:894`
- [x] (suggestion, low priority, Local Review @ `85bc559`) Valid, new: `RCLCPP_INFO_THROTTLE` keeps its last-logged time in a static per call site, shared by every follower instance in one process, so with several controller servers in one process one instance can suppress another's past-the-end log line. Log-only (no control effect). Fix: a per-instance throttle (member timestamp checked against `clock_`). Left open for the owner at the next checkpoint — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:951` (deferred: carried into part 3's plan (owner, merge answer 2026-11-30))
- [x] (suggestion, Local Review @ `85bc559`) Valid, deferred to part 3 (#122, standing owner decision on StallMonitor rules): once the progress reference reaches 0, later progress no longer counts until reset — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:148`
- [x] (suggestion, Local Review @ `85bc559`) Valid, deferred to part 3 (#122, standing owner decision on StallMonitor timing/validation): a NaN timestamp clears a latched verdict; repeated +Inf timestamps can give a NaN dt. Reject non-finite timestamps before any state change — `marine_nav_crabbing_path_follower/src/stall_monitor.cpp:118`

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-11-30 12:51 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: findings
**Decision**: merge

Asked: "Merge pull request 123 into `jazzy` with a merge commit, with F1 carried into part 3 like the others?" (F1: the past-the-end INFO line's throttle is shared by every follower instance in one process), with CI passing on `85bc559`, Copilot not requested (it answered "insufficient remaining quota" on pull request 121 the same day), and the Codex cold read approved. Owner's answer: "Merge, carry F1 into part 3". Also asked whether to post the trailing-repeated-pose case as a comment on issue 118; owner's answer: "Post it (Recommended)". Posted. The issue stays open: three parts remain.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 12:46 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (the plan is for part 2 and the direction for part 3 changed, so it is refreshed and reviewed again; run-issue step 13)
**After**: plan
**Decision**: revise

Part 2 merged as pull request 123 (`ad45b2a`); the issue stays open with parts 3 to 5 to come. Part 3 had waited for the owner's view on the design issue #122 (who decides a line is finished).

On 2026-12-02 the host put this to the owner: "Shall I import navigation parts 3 to 5 now with stall detection and past-end steering off by default, leaving the design question (unh_marine_navigation#122) open?" His answer: "contine the import". The host reads that as yes to the proposal as asked. So the plan for part 3 is rewritten on this basis: the field commits `ccbc9ac` and `977d8a1` (the stall wiring) come in with their hashes kept, and a follow-up commit sets `stall.enabled` to false by default, so no vessel's behaviour changes until #122 is decided; the field's values (30 s / 10 m progress rule, 5 s zero-command rule) stay as the defaults of the rule's own parameters, and the demo, which wants the field behaviour, sets `stall.enabled` itself. The same holds for past-end steering in part 5 (factor 0 by default).

Also changed since the plan was written: the pull request is prepared and reviewed on this machine (Rolling only; the Nav2 packages do not build here) and then built, tested and merged by an agent on the owner's Jazzy machine, which has a Jazzy test baseline for these packages at `ad45b2a` (all gtests pass; lint-only failures). The suggestions earlier parts deferred to part 3 are in this timeline and go into the new plan.

## Plan Authored
**Status**: complete
**When**: 2026-12-02 12:55 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-117/plan.md` at `0422cb5`

Part 3 rewritten: merge field `ccbc9ac` and `977d8a1` (the linear prefix `a7f3dbd..977d8a1`, 8 files, +704/-19) with `--no-ff`; the trial merge conflicts in three files (`crabbing_path_follower.cpp` in three hunks, resolved to keep parts 1 and 2's checked transform, finite-pose throw and local `start_segment` seed; two test files keep both sides). A follow-up commit sets `stall.enabled` false by default (declared parameter, member, startup fallback, tests; no YAML here sets it; part 4's READMEs must follow). Deferred suggestions: a, b, d, e, f, g and a check of validation taken up as small commits; policy items (rule 1 reference, timing, precedence, along-track done) left to #122. Includes the numbered Jazzy-agent build and test list. Nothing was built here (Nav2 absent); pure tests run in the implement pass.

## Plan Review
**Status**: complete
**When**: 2026-12-02 12:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work

**Issue**: #117 — Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo
**Plan**: `.agent/work-plans/issue-117/plan.md` at `0422cb5` (rewritten for part 3)
**Branch**: `feature/issue-117`
**Serves**: none (the project keeps no goals or design document).

Repository: rolker/unh_marine_navigation. Checked against the field branch in a scratch bare clone (tip `32d6aff`; `977d8a1` = `977d8a1337add5f30cbf0e0f30ce063100c27fea`, `ccbc9ac` = `ccbc9acca4b64bb10579644e5ef79579e1df6ddf`), and the trial merge `git merge-tree --write-tree HEAD(a4347d2) 977d8a1`, whose conflicted `crabbing_path_follower.cpp` and `test_crabbing_control.cpp` I read in full around the hunks. The scratch clone is removed.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One merge (two field commits, three conflicted files), the default-off commit, up to seven small follow-ups. Matches the owner's direction of 2026-12-02. |
| Issue alignment | Good | Field hashes kept, default off until #122, policy items routed to #122, records ride. Every deferral from parts 1 and 2 is accounted for (taken up as 3a to 3g, or left out with a reason). |
| File targeting | Needs work | The three conflicted files are right, but the test-file resolution misses that the field renamed the fixture (finding 1). |
| Consequences | Needs work | The resolution adds a behaviour change that neither `jazzy` nor the field has, with stall off (finding 2). |
| Principle alignment | Needs work | "Test what breaks": the stall-off proof rests on tests that, after the default-off commit, run with stall on (finding 1); the default-off test is not named (finding 5). |
| ADR compliance | Good | ADR-0013 records ride in the pull request; no other ADR triggered. |
| ROS conventions | Good | The default lives in the declared parameter; enabling by `FollowPath.stall.enabled` in YAML or `ros2 param set` is right (the decorator configures the inner follower under the same plugin name). Live and startup validation of the `stall.*` doubles already use `std::isfinite` (`read_validated` and the callback's `update`), so 3c is "covered", no commit. |

### Answers to the host's questions

1. The wrapper and done-return resolutions are right, and parts 1 and 2 survive: the checked transform, `isFinitePose` → `NoValidControl` and the local `start_segment` seed all still run before `current_segment_ = scan.segment`. Two caveats. First, the field's placement puts `cycle_have_pose_ = false; cycle_distance_to_go_ = 0.0;` before the transform, so the part 1 comment "Nothing in the follower's state has changed yet this cycle" is no longer literally true (stall bookkeeping only, overwritten next cycle). Second, see finding 2.
2. With stall off, `StallMonitor::update` resets and returns at once, and `avoiding_` (set every tick by `977d8a1`'s decorator) is read only into that call, so it is inert. Two things still run with stall off. `checkStall` calls `goal_checker->getTolerances()` every cycle before it looks at `enabled` (a pure query in Jazzy's checkers, but the plan's "goal checker never queried" is not literally true; `NeverReachedGoalChecker` counts only `isGoalReached`). And there is the new throw of finding 2. The plan names no test for this (finding 5).
3. 3a, 3b, 3d, 3e, 3f and 3g are real and small, and none sets #122 policy. 3c is covered, as said above. Nothing left out is unsafe with stall off, since the monitor is inert. One addition fits 3f: `avoiding_` is a plain `bool` written from the lifecycle thread (both `deactivate`s) and from the control thread, and read every cycle (finding 4).
4. The merge steps are not guarded enough for a merge that stops on conflicts (finding 3).
5. The Jazzy list names a fixture that will not exist, and it leaves out the default-off test and the avoidance sink tests (findings 1 and 5).

### Findings

1. **[File targeting]** (high) — `977d8a1`'s `test_crabbing_control.cpp` renames the fixture `FollowerDoneTest` to `FollowerStallTest` (auto-merged; the two drift-back tests become `FollowerStallTest.*`). Keeping both sides of the conflict leaves `TEST_F(FollowerDoneTest, NonFinitePoseOnTheSentinelLeavesTheCursorThere)` with no fixture, so the file does not compile. Part 2's `reached_calls == 0` check in TearDown survives in the field's fixture. Worse, once the default-off commit adds `stall.enabled: true` to `FollowerStallTest::SetUp`, the part 1 and part 2 tests (drift-back ×2, NonFinitePose) run with stall ON, so they no longer show that stall-off behaves as before, which is what Jazzy step 7.5 claims. Resolve as follows: rename the part 2 test into a stall-off fixture (for example keep `FollowerDoneTest` as the base with the default parameters, and derive `FollowerStallTest` from it, adding `stall.enabled` true plus the short timeouts), and put the drift-back and NonFinitePose tests in the stall-off one. Then correct step 7.4/7.5's names.
2. **[Consequences]** (medium; owner decides) — The resolution puts this branch's throws above the early return. A failed transform (`ControllerTFError`, aborts at once) or a non-finite pose (`NoValidControl`) with no plan or a one-pose plan therefore now throws, where both `jazzy` and the field return a zero command (the field ignores the transform result). That is a vessel behaviour change with stall off, against the stated direction "no vessel's behaviour changes until #122". The plan lists it only as a consequence. It is rare (the transform is normally identity, and a one-pose plan is short-lived), but either (a) keep `jazzy` exactly: do the checked transform at the top, and on the early return with a bad pose leave `cycle_have_pose_` false and return zero, throwing only after the early return; or (b) keep the throw and have the owner accept it explicitly, with a test (one-pose plan + NaN pose throws `NoValidControl`). I recommend (a).
3. **[Principle alignment]** (medium) — The merge steps lack the guards for a conflicted merge. Add, in order: `git status --porcelain` empty; record `PRE=$(git rev-parse HEAD)`; fetch by full hash (as part 1 did, from a scratch bare clone, or with the temporary ref) and check `git rev-parse 977d8a1^{commit}` = `977d8a1337add5f30cbf0e0f30ce063100c27fea`; merge the full hash with `--no-ff --no-commit`; if resolution cannot be finished, `git merge --abort` and check `HEAD` = `$PRE`; after the commit check `HEAD^1` = `$PRE`, `HEAD^2` = the full `977d8a1` hash, and `git diff --check`/no conflict markers (`git grep -n '^<<<<<<<\|^>>>>>>>'`); delete `refs/field-import/jazzy` on every path, including the abort. Source the agent identity in the chain that commits.
4. **[Consequences]** (low) — `avoiding_` (`crabbing_path_follower.h`, plain `bool`) is written by the decorator on the control thread, by `AvoidanceController::deactivate` → `setAvoiding(false)` and by the follower's `deactivate` on the lifecycle thread, and is read in every `checkStall`. Make it `std::atomic<bool>` (like `stall_enabled_`) in 3f's commit. One line, no policy.
5. **[Principle alignment]** (medium) — The Jazzy list must name the test that proves stall-off = `jazzy`. Name the replacement for `DisabledNeverThrows` (for example `FollowerDoneTest.StallIsOffByDefaultAndNeverThrows` and `...EnablingStallLiveMakesItThrow`). Make the default-off case also call `setAvoiding(true/false)` over the 2026-10-22 scenario, so `977d8a1`'s decorator signal is shown inert. Its comment should say `getTolerances` may still be called (or have `checkStall` return before the goal checker when disabled, as a small commit). Name the sink tests: `AvoidanceStateSink.FlagFollowsWasAvoidingEveryTickBeforeDelegating`, `AvoidanceStateSink.PrimaryWithoutTheInterfaceStillWorks`. If finding 2(b) is chosen, name its test too.
6. **[File targeting]** (low) — `test_stall_monitor.cpp` has 20 `TEST` cases at HEAD (part 2's e19f2a6 added one), not 19, in steps 6 and 7.2.

### Summary

The approach is sound and matches the owner's direction. With stall off, the field code is inert apart from a pure `getTolerances` query, and the small commits are real defects without policy. But the test conflict will not compile as planned (the field renamed `FollowerDoneTest`), and the default-off commit would move the part 1/2 tests onto stall-on, emptying the stall-off proof. The resolution also adds one stall-off behaviour change on zero/one-pose plans. Fix findings 1, 3 and 5, and decide finding 2, before implementing.

### Recommended Actions

- [ ] Resolve the test conflict into a stall-off fixture (`FollowerDoneTest`) and a stall-on fixture (`FollowerStallTest`); keep the part 1/2 tests in the stall-off one; correct Jazzy steps 7.4/7.5 (finding 1).
- [ ] Owner: keep `jazzy`'s zero command for a bad pose on a no-plan/one-pose cycle (recommended), or accept the new throw with a test (finding 2).
- [ ] Add the clean-tree, pre-merge HEAD, abort, `HEAD^1`/`HEAD^2` full-hash and conflict-marker checks to step 1, deleting the temporary ref on every path (finding 3).
- [ ] Make `avoiding_` atomic in 3f (finding 4).
- [ ] Name the default-off tests (exercising `setAvoiding`) and the avoidance sink tests in the Jazzy list (finding 5).
- [ ] Correct the `test_stall_monitor` count to 20 (finding 6).

## Checkpoint
**Status**: complete
**When**: 2026-12-02 12:54 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (the plan review's verdict is needs-work, but each of its six findings names its own concrete fix and none changes the approach; they go to implement as corrections, as at camp#249's plan checkpoint, where the owner chose "Proceed with the corrections")
**After**: plan
**Decision**: proceed

The Plan Review at `193d6ee` (plan `0422cb5`) found: (1) high, the field renamed the test fixture `FollowerDoneTest` to `FollowerStallTest`, so keeping both sides of the test conflict does not compile, and after the default-off commit the part 1 and 2 tests would run with stall on; (2) medium, the planned resolution makes a bad transform or a non-finite pose with no plan or a one-pose plan throw where `jazzy` and the field return a zero command; (3) medium, the merge steps lack guards for a merge that stops on conflicts; (4) low, `avoiding_` is a plain bool written from two threads; (5) medium, the list for the Jazzy agent does not name the test that proves stall-off equals `jazzy`; (6) low, `test_stall_monitor` has 20 cases, and the planned commit 3c is not needed. All are quoted in the implement handoff as corrections to the plan.

Host decision on finding 2, open to the owner's veto: keep `jazzy`'s behaviour. On the early path (no plan, or a one-pose plan) a bad transform or non-finite pose returns the zero command as `jazzy` does today, and the throws stay after it. Reason: the owner's direction for this part is that no vessel's behaviour changes with stall detection off; the review recommends the same. The alternative (throw there too) is recorded for him in the pull request.

## Implementation
**Status**: complete
**When**: 2026-12-02 13:05 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-117 at `c4a5d2f`

Part 3: field `ccbc9ac` and `977d8a1` merged with `--no-ff` (field hashes kept), then the default-off commit and six small commits, one fix each. Plan `0422cb5` with the host's six corrections from the Plan Review at `193d6ee`. Nothing was pushed or posted.

### Commits (for the pull request body)

| Commit | Subject |
|---|---|
| `6b5001e` | Merge field commits ccbc9ac, 977d8a1 (part 3 of #117): stall detection wired in, decorator tells the primary it deviates |
| `1e7e745` | stall.enabled defaults to false until #122 is decided |
| `f3d2def` | checkStall returns before the goal checker when stall detection is off |
| `3e5f398` | StallMonitor: a command during a hold clears the zero-command time (3a) |
| `3905f5e` | StallMonitor: ignore a non-finite time (3b) |
| `d1548d6` | test_stall_monitor: TheLastMetresStillCountAsProgress runs past the window (3d) |
| `34668a9` | path_geometry: scanForward comment says the follower clamps its own seed (3e) |
| `a06e920` | AvoidanceStateSink: state the threads; the follower's avoiding flag is atomic (3f, review finding 4) |
| `c4a5d2f` | crabbing_path_follower: throttle the past-the-end INFO line per instance (3g, part 2's F1) |

3c was not made: both validations already use `std::isfinite` (review finding 6).

Merge guards (review finding 3): the tree was clean; pre-merge `HEAD` was `9fab906f68dc0d3e59d7d9b52cc3ae06e57b46d1`. Fetched the field `jazzy` into `refs/field-import/jazzy` (tip `32d6aff`); `977d8a1337add5f30cbf0e0f30ce063100c27fea` exists and is an ancestor of that tip; merge base `a7f3dbd`. Merged the full hash with `--no-ff` and `GIT_EDITOR=true`; no conflict markers left (`git grep`) before the commit; after it, `HEAD^1` = `9fab906…` and `HEAD^2` = `977d8a1337add5f30cbf0e0f30ce063100c27fea`; `ccbc9ac` is an ancestor of `HEAD`. The temporary ref is deleted.

### Conflict resolutions (in `6b5001e`; the message names each)

- `test_cursor_scan.cpp`: both `using` blocks kept.
- `crabbing_path_follower.cpp`, wrapper: the field's `cmd_vel = Impl(...)` then `checkStall` after the try. This branch's `catch (const ControllerException &) { throw; }` stays ahead of the `std::exception` catch.
- `crabbing_path_follower.cpp`, pose transform (correction 2): the transform runs at the field's place, above the no-plan / one-pose early return, but its result is now checked (`have_transform`, `pose_ok = have_transform && isFinitePose`). The stall bookkeeping (`cycle_position_`, `cycle_have_pose_`, distance to go) is set only for a good pose. On the early return a bad transform or non-finite pose returns the zero command, as `jazzy` does. The `ControllerTFError` and `NoValidControl` throws stay after the early return, at `jazzy`'s place. The part 1 comment now says that only the per-cycle stall bookkeeping was cleared and that `checkStall` does not run on a cycle that throws. **For the owner:** the alternative (throw on the early path too) was not taken. New test: `FollowerDoneTest.NonFinitePoseWithNoLineToFollowReturnsZero`.
- `crabbing_path_follower.cpp`, done return: `jazzy`'s comment and INFO line are kept. One sentence and the log text add that with `stall.enabled` the stall monitor's rule 2 also ends the goal.
- `test_crabbing_control.cpp` (correction 1): `FollowerDoneTest` is the base fixture with a virtual `parameters()`, and `FollowerStallTest` derives from it. The two drift-back tests and `NonFinitePoseOnTheSentinelLeavesTheCursorThere` stay in `FollowerDoneTest` under their `jazzy` names. The field's stall tests use `FollowerStallTest`. In `1e7e745` the short timeouts move to the base fixture (stall still off there) and `FollowerStallTest` adds `stall.enabled: true`.
- `grep` of `current_segment_` assignments: only `setPlan` (two) and `current_segment_ = scan.segment;` after the scan. The early return's `distanceToGo` and the `start_segment` seed only read it.

### Checked here, and how

- Built with g++ 15 (`-std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS`, Rolling message headers, `-lgtest`) and run, at the merge and at `c4a5d2f`, with no warnings: `test_stall_monitor` 24 passed (20 + 4 new); `test_cursor_scan` 24; `test_path_geometry` 23; `test_plan_cursor` 10.
- Shown to fail without their fix: the two 3a cases, the two 3b cases, and 3d's tightened case (with `required = config.min_progress_m` stubbed in, then restored).
- `avoidance_state_sink.hpp` with a derived class holding a `std::atomic<bool>`: built and run, OK.
- **Not compiled:** `crabbing_path_follower.cpp`, `avoidance_controller.cpp`, `test_crabbing_control.cpp` and `test_avoidance_control.cpp` (Nav2 does not build here). Instead I read them against Nav2 `origin/jazzy` (`c7046550`, 2026-11-17) in `/home/roland/project11/rolling/underlay/src/navigation2`, whose `main` is 1.5.0 at `9113449e`; Rolling's API differs, for example `nav2::TransformBuffer`. What I relied on and found there: `nav2_util::transformPoseInTargetFrame` returns `bool` (it catches tf2 exceptions and logs an ERROR); `nav2_core::FailedToMakeProgress`, `ControllerTFError` and `NoValidControl` derive from `ControllerException`; `GoalChecker::getTolerances(Pose&, Twist&)` exists; `SimpleActionServer::deactivate` waits for the execution future before `on_deactivate` deactivates the controllers.

### For the Jazzy agent: build and run

Baseline `ad45b2a`: all gtests pass there, ament lint fails widely and uncrustify crashes on `task_navigator.h`, so lint is compared with the baseline and not required to be clean.

1. Build `marine_nav_utilities`, `marine_nav_crabbing_path_follower` and `marine_nav_avoidance_controller` with a named job count (`--parallel-workers 4`). Nothing of the follower, the decorator or their tests was compiled before this; report any new warning against the baseline.
2. `test_stall_monitor`: 24 cases pass.
3. `test_cursor_scan`, `test_path_geometry`, `test_plan_cursor`: pass.
4. `test_crabbing_control`: 24 cases pass. With stall on (`FollowerStallTest`, `stall.enabled: true`), these show the wiring works: `PastTheEndAndOffToTheSideFailsAfterTheZeroCommandTimeout`, `ANewGoalClearsTheVerdictAndASameGoalReissueDoesNot`, `AGapBetweenCyclesRestartsTheMonitor`, `SidewaysDriftNextToTheLineTripsRule1`, `AvoidingPausesTheRules`, `DisabledNeverThrows` (live off), `StallParamsAreLiveAndValidated`; and `CrabbingControlTest.StallParamsAreDeclaredWithRangesAndAcceptIntegers` (expects `stall.enabled` false and the field values for the rest).
5. Stall off equals `jazzy` (`FollowerDoneTest`, `stall.enabled` not set):
   - `StallIsOffByDefaultAndNeverThrows`: the 2026-10-22 scenario with short timeouts, `setAvoiding(true)` then `setAvoiding(false)`. It gives zero commands and no verdict, and `getTolerances` and `isGoalReached` are never called.
   - `EnablingStallLiveMakesItThrow`.
   - `DriftingBackAlongsideTheLineReEngages`, `DriftingBackOnAMultiSegmentLineReEngagesOnTheLastSegment`, `NonFinitePoseOnTheSentinelLeavesTheCursorThere` (parts 1 and 2, unchanged).
   - `NonFinitePoseWithNoLineToFollowReturnsZero`.
   - The existing non-stall `CrabbingControlTest`/`CrabbingControlChannelTest` cases.
6. `test_avoidance_control`: pass, including `AvoidanceStateSink.FlagFollowsWasAvoidingEveryTickBeforeDelegating` (one `setAvoiding` per tick before the primary computes, cleared on deactivate) and `AvoidanceStateSink.PrimaryWithoutTheInterfaceStillWorks`.
7. Run the whole project test set and compare it with the baseline: the failing set must be the lint cases only.
8. `grep` the tree: no file sets `stall.enabled` to true except the test fixture. `ccbc9ac` and `977d8a1` are ancestors of the head.
9. Merge with a merge commit (not squash). Afterwards `ccbc9ac` and `977d8a1` are ancestors of `jazzy`.

### Behaviour

- **Stall off (the default; every vessel today):**
  - Commands, cursor and exceptions are the same as `jazzy`.
  - `checkStall` returns at once: no goal-checker query, monitor held clear. `setAvoiding` from the decorator only stores a flag.
  - One difference, in the logs only: the pose transform now also runs on the no-plan / one-pose early return, so a TF failure there logs Nav2's transform ERROR line, where `jazzy` did not transform at all. The command is still zero.
  - The past-the-end INFO line is throttled per instance.
- **Stall on (`FollowPath: {stall.enabled: true}` in the controller_server parameters, or `ros2 param set /controller_server FollowPath.stall.enabled true`):** the field rules apply with the field values (30 s / 10 m progress window, 5 s zero command, 120 s avoidance hold, 30 s at goal, 2 s restart gap). The Ocean Discovery Day setup must set it explicitly to get the field behaviour back.
  - **For the owner: Nav2 Jazzy aborts the goal at the first verdict.** In Jazzy `computeAndPublishVelocity`, only `NoValidControl` is subject to `failure_tolerance`. A `FailedToMakeProgress` from the controller ends the goal with FAILED_TO_MAKE_PROGRESS. So the plan's `failure_tolerance` question is moot. The field comments in `checkStall` and in `PastTheEndAndOffToTheSideFailsAfterTheZeroCommandTimeout` ("the controller_server only aborts once controller exceptions have persisted for failure_tolerance") are wrong for Jazzy. They are left as imported (proposed issue 1).
  - A bad pose on the early path feeds the monitor a distance to go of 0 (the field's per-cycle initial value). A 0 seed can lock rule 1's reference. The field fed the distance from (0,0) there instead. This only matters with stall on, and it belongs with the rule-1 reference item for #122.

### Proposed issues (title and a few lines; none opened)

1. **Stall verdict comments and latch assume failure_tolerance; Jazzy aborts at the first FailedToMakeProgress.** Jazzy's controller_server catches only `NoValidControl` for `failure_tolerance`, so the first stall verdict ends the goal. Correct the two comments and decide whether the every-cycle re-throw while latched has any purpose (for example a `FollowPath` that is re-sent within `restart_gap_s`). It replaces the plan's open question about `failure_tolerance`. The fix is two comments, and could be a small commit in this pull request if the owner prefers.
2. (Plan's existing note, unchanged) the trailing repeated pose / zero-length segment, already in #118.

Text proposed for a comment on #122 (for the owner's approval before posting):

> Part 3 of #117 imports the field's stall detection (`ccbc9ac`, `977d8a1`) with `stall.enabled` false by default, so no vessel changes until this issue is decided. These policy points from the reviews of parts 2 and 3 are left for this issue:
> 1. Rule 1's reference only ratchets down: once it reaches 0, or a tiny value after a near arrival, later progress cannot count. This also happens with a lengthened same-goal plan, and when the distance to go is fed as 0 on a bad-pose cycle. The fixed closure needed against 1 to 4 m/s currents is also open: re-seeding, or a speed-relative threshold.
> 2. Timing semantics: the window closes one sample early, and `>` and `>=` are mixed. Both were tuned in the field; changing them moves the 30 s / 5 s behaviour the demo had.
> 3. Precedence: `avoiding` is checked before `at_goal`.
> 4. "Done" is declared on the along-track projection alone; this is the core question here.
> 5. A goal re-sent within `stall.restart_gap_s` inherits a latched verdict unless the goal moved. The BT retry waits 5 s, longer than the 2 s gap.
> 6. A second definition of "at goal": the follower recomputes it from `getTolerances()`, deliberately not from `isGoalReached()`.
> 7. In Nav2 Jazzy the first `FailedToMakeProgress` aborts the goal; `failure_tolerance` does not apply to it.
> 8. The field evidence for keeping it off by default: 65 h unattended, 971 aborts, 967 on rule 1, cause not identified.
>
> Fixed in part 3 as defects, not policy: a command during a hold now clears the zero-command time, and non-finite times are ignored.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-02 13:11 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-117 at `92c9b6a`
**Base**: origin/jazzy
**Depth**: Deep (reason: cross-layer, +1182/-95 in 13 files across three packages, safety-critical controller path)
**Must-fix**: 1 | **Suggestions**: 4
**Round**: 1 | **Ship**: continue — round 1: 1 must-fix (mechanical, comment-only); first round always re-reviews after fixes

Part 3 of the issue (merge `6b5001e` of field `ccbc9ac` and `977d8a1`, then `1e7e745`..`c4a5d2f`).

**Stall off equals `jazzy`**: yes for commands, exceptions and cursor. Read `computeVelocityCommands`, the early return, the done return, the wrapper and the decorator against `origin/jazzy`. `checkStall` resets and returns before the goal checker and the clock; `setAvoiding` only stores an atomic. Observable differences, none in commands or exceptions: (1) the pose transform now runs on the no-plan / one-pose early return, so a TF failure there logs nav2_util's transform ERROR line every such cycle, and with `transform_tolerance` > 0 the cycle can wait up to that long (the default is 0 and no YAML here sets it); (2) `distanceToGo` (O(remaining poses)) runs every cycle; (3) the past-the-end INFO line has new text and is throttled per instance; (4) the decorator logs a new configure INFO line ("primary implements the avoidance-state interface"); (5) eight `<name>.stall.*` parameters are declared, with the `stall.enabled` change INFO line.

**Parts 1 and 2 kept**: the transform result is checked (`ControllerTFError`), a non-finite pose throws `NoValidControl` once a line is followed, `current_segment_` is assigned only after the scan accepts its input, and the sentinel is not latched (`start_segment = min(cursor, segment_count - 1)`).

**Nav2 Jazzy** (`origin/jazzy` `c7046550`, `nav2_controller/src/controller_server.cpp`): only `NoValidControl` is subject to `failure_tolerance` in `computeAndPublishVelocity`; `FailedToMakeProgress` reaches `computeControl`'s catch and ends the goal with FAILED_TO_MAKE_PROGRESS at the first throw. The implementer is right.

**Checked**: the four Nav2-free tests were built and run here with g++ (Rolling headers, `-Wall -Wextra -D_GLIBCXX_ASSERTIONS`): `test_stall_monitor` 24, `test_cursor_scan` 24, `test_path_geometry` 23, `test_plan_cursor` 10, all pass. Every test named in the Jazzy list exists in the tree, and the counts match (`test_crabbing_control` 24). cppcheck finds nothing of substance. `git diff --check` is clean.

**Cross-model**: Codex ran (6 findings: the comment finding is confirmed; the latch and rule-1 geometry items are policy for #122; the parameter-transaction and upper-bound items are pre-existing patterns, see suggestion 3). Gemini ran (8 findings: the bad-pose distance is confirmed as suggestion 1; the parameter items are as for Codex; the rest are dropped as speculative or policy). The Claude adversarial pass confirmed the comments and suggestion 2.

### Findings
- [x] (must-fix) The comments say a stall verdict aborts only after `failure_tolerance`; on Jazzy the first `FailedToMakeProgress` aborts the goal. Correct them in one comment-only commit — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:886-888`, `test/test_crabbing_control.cpp:625-626`, `include/.../stall_monitor.hpp:48-52`, `test/test_stall_monitor.cpp:280-281`
- [x] (suggestion) Stall on: a bad pose on the early return feeds the monitor a made-up distance to go of 0, and the verdict ERROR line prints a stale `cycle_position_`. Initialise `cycle_distance_to_go_` to NaN (the monitor already treats NaN as no information) and print the position only when `cycle_have_pose_` is set — `crabbing_path_follower.cpp:1023,890`
- [x] (suggestion, owner call) For stall off to equal `jazzy` exactly, run the early-path transform and `distanceToGo` only when `stall_enabled_` is set. Otherwise accept differences (1) and (2) above explicitly — `crabbing_path_follower.cpp:1030-1052,1186`
- [x] (suggestion) The parameter callback has three problems, all older than this branch and shared by every tunable, which the stall.* parameters inherit: it applies each value before the later ones in the same request are validated (a rejected batch can turn `stall.enabled` on while the parameter reads false); integers bypass the descriptor's upper bound; and because the declare runs after the callback is registered, an out-of-range YAML value fails configure, where the comment says it keeps the default with a warning. Propose an issue — `crabbing_path_follower.cpp:365-575,598,659` (deferred: older than this branch and shared by every tunable; written up as proposed issue 2 for the owner (host decision))
- [x] (suggestion) Jazzy list: add a bring-up check that the decorator logs "primary implements the avoidance-state interface" in a real controller_server. The unit test links both classes into one binary, so it does not exercise `dynamic_cast` across the two plugin libraries — `.agent/work-plans/issue-117/progress.md` (Implementation, "For the Jazzy agent")

## Implementation
**Status**: complete
**When**: 2026-12-02 13:18 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-117 at `4650ced`
**Addressed**: Local Review (Pre-Push) at `92c9b6a` (2026-12-02 13:11 -05:00)
**Commits**: `2e40030`, `d26288b`, `4650ced`

Round 1 of part 3's pre-push review, worked as the host decided. Nothing was pushed or posted.

### Actions
- [x] Must-fix: the four comments that said a stall verdict aborts only after `failure_tolerance` now say that in Nav2 Jazzy `failure_tolerance` applies to `NoValidControl` only and a `FailedToMakeProgress` ends the goal at the first throw. Comment-only commit `2e40030` — `crabbing_path_follower.cpp` (checkStall), `stall_monitor.hpp`, `test_crabbing_control.cpp`, `test_stall_monitor.cpp`. The other `failure_tolerance` comments in the follower and `test_cursor_scan.cpp` are about `NoValidControl` and are correct.
- [x] Suggestion 2 (taken, host's decision): with stall off the follower no longer transforms on the early path and no longer computes `distanceToGo`; on that path it does what `origin/jazzy` does — `crabbing_path_follower.cpp` (computeVelocityCommands, computeVelocityCommandsImpl, checkStall), `d26288b`. `stall_enabled_` is read once per cycle into `cycle_stall_enabled_` at the top of `computeVelocityCommands`; the pose work and `checkStall` both use that value. A switch mid-run takes effect on the next cycle: switched on, the monitor (held reset while off) starts clean; switched off, `checkStall` resets it on that cycle. Tests: `FollowerDoneTest.StallOffDoesNoTransformOnTheEarlyPath` (a `CountingBuffer`, a `tf2_ros::Buffer` that counts `lookupTransform` calls, fails it if the early path transforms with stall off), `FollowerStallTest.StallOnTransformsOnTheEarlyPathOncePerCycle`, and `NonFinitePoseWithNoLineToFollowReturnsZero` now in both fixtures (shared helper).
- [x] Suggestion 1 (taken): `cycle_distance_to_go_` starts each cycle, and the follower, as NaN; the verdict ERROR line prints the pose only when `cycle_have_pose_` is set, otherwise "no valid pose this cycle" — `crabbing_path_follower.cpp` (checkStall, computeVelocityCommandsImpl), `crabbing_path_follower.h`, `4650ced`. Test: `FollowerStallTest.ABadPoseOnTheEarlyPathDoesNotSeedRule1` (NaN pose on a one-pose plan, then steady progress along the same-goal line past the 1 s window; with the old 0 it trips rule 1). No test that builds here can show this: the fix is in the follower, and the monitor, which is unchanged, already has its NaN cases (`NonFiniteDistanceIsNotProgress`, `NonFiniteFirstDistanceDoesNotDisableProgress`).
- [x] Suggestion 3: the parameter callback's three problems — `crabbing_path_follower.cpp` (parameter callback, configure) (deferred: older than this branch and shared by every tunable; written up as proposed issue 2 below, host's decision)
- [x] Suggestion 4: bring-up check for the decorator's `dynamic_cast` across the two plugin libraries added to the Jazzy list (step 10 below) — this entry.

### Checked here, and how
- The four tests that need no Nav2, built with g++ 15 (`-std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS`, Rolling headers, `-lgtest`) at `4650ced`, no warnings: `test_stall_monitor` 24 passed, `test_cursor_scan` 24, `test_path_geometry` 23, `test_plan_cursor` 10.
- The `CountingBuffer` class, copied into a scratch program, compiled with `-Wall -Wextra -Woverloaded-virtual` against Rolling's `tf2_ros` and run: one `transform()` through a `tf2_ros::Buffer` pointer counts one lookup. In Nav2 Jazzy, `nav2_util::transformPoseInTargetFrame` calls `tf_buffer.transform(...)`, which calls that virtual `lookupTransform` overload with no same-frame short cut (read in `origin/jazzy` `nav2_util/src/robot_utils.cpp`).
- `git diff --check` clean on each commit.
- **Still not compiled:** the follower (`crabbing_path_follower.cpp`), the decorator (`avoidance_controller.cpp`) and their two test files (`test_crabbing_control.cpp`, `test_avoidance_control.cpp`). Nav2 does not build on this machine. The three new follower tests and the helper were written against the existing fixtures and have not been run.
- The stall-off claim was checked against `git diff origin/jazzy..HEAD` of the follower, the decorator, `path_geometry.hpp` and the headers (see Behaviour).

### For the Jazzy agent: build and run

Baseline `ad45b2a`: all gtests pass there, ament lint fails widely and uncrustify crashes on `task_navigator.h`, so lint is compared with the baseline and not required to be clean.

1. Build `marine_nav_utilities`, `marine_nav_crabbing_path_follower` and `marine_nav_avoidance_controller` with a named job count (`--parallel-workers 4`). Nothing of the follower, the decorator or their tests was compiled before this; report any new warning against the baseline.
2. `test_stall_monitor`: 24 cases pass.
3. `test_cursor_scan`, `test_path_geometry`, `test_plan_cursor`: pass.
4. `test_crabbing_control`: 28 cases pass. With stall on (`FollowerStallTest`, `stall.enabled: true`), these show the wiring works: `PastTheEndAndOffToTheSideFailsAfterTheZeroCommandTimeout`, `ANewGoalClearsTheVerdictAndASameGoalReissueDoesNot`, `AGapBetweenCyclesRestartsTheMonitor`, `SidewaysDriftNextToTheLineTripsRule1`, `AvoidingPausesTheRules`, `DisabledNeverThrows` (live off), `StallParamsAreLiveAndValidated`, `NonFinitePoseWithNoLineToFollowReturnsZero`, `StallOnTransformsOnTheEarlyPathOncePerCycle`, `ABadPoseOnTheEarlyPathDoesNotSeedRule1`; and `CrabbingControlTest.StallParamsAreDeclaredWithRangesAndAcceptIntegers` (expects `stall.enabled` false and the field values for the rest).
5. Stall off equals `jazzy` (`FollowerDoneTest`, `stall.enabled` not set):
   - `StallIsOffByDefaultAndNeverThrows`: the 2026-10-22 scenario with short timeouts, `setAvoiding(true)` then `setAvoiding(false)`. It gives zero commands and no verdict, and `getTolerances` and `isGoalReached` are never called.
   - `EnablingStallLiveMakesItThrow`.
   - `StallOffDoesNoTransformOnTheEarlyPath`: no TF lookup on the no-plan / one-pose path, one per cycle with a line to follow.
   - `DriftingBackAlongsideTheLineReEngages`, `DriftingBackOnAMultiSegmentLineReEngagesOnTheLastSegment`, `NonFinitePoseOnTheSentinelLeavesTheCursorThere` (parts 1 and 2, unchanged).
   - `NonFinitePoseWithNoLineToFollowReturnsZero`.
   - The existing non-stall `CrabbingControlTest`/`CrabbingControlChannelTest` cases.
6. `test_avoidance_control`: pass, including `AvoidanceStateSink.FlagFollowsWasAvoidingEveryTickBeforeDelegating` (one `setAvoiding` per tick before the primary computes, cleared on deactivate) and `AvoidanceStateSink.PrimaryWithoutTheInterfaceStillWorks`.
7. Run the whole project test set and compare it with the baseline: the failing set must be the lint cases only.
8. `grep` the tree: no file sets `stall.enabled` to true except the test fixture. `ccbc9ac` and `977d8a1` are ancestors of the head.
9. Merge with a merge commit (not squash). Afterwards `ccbc9ac` and `977d8a1` are ancestors of `jazzy`.
10. Bring-up check (before or after the merge, on the Jazzy machine): start a real `controller_server` with the avoidance decorator wrapping the crabbing follower (as the platform launch does) and confirm its configure log has `<name>: primary implements the avoidance-state interface`. The unit test links both classes into one binary, so it does not test the `dynamic_cast` across the two plugin libraries; "does not implement" here means the decorator's avoidance signal never reaches the follower (harmless with stall off, but stall on would then not pause during avoidance).

### Behaviour
- **Stall off (the default; every vessel today):**
  - Commands, cursor, exceptions and TF use are the same as `jazzy`: on the no-plan / one-pose path no transform is done; with a line to follow the pose is transformed once, at `jazzy`'s place. `distanceToGo` is not computed. `checkStall` returns at once: no goal-checker query, monitor held clear. `setAvoiding` from the decorator only stores a flag.
  - The remaining observable differences, all in logs or parameters:
    1. The past-the-end INFO line has new text (it names the stall monitor, "with stall.enabled") and is throttled per follower instance rather than per call site.
    2. The decorator logs one new INFO line at configure: "primary implements (or does not implement) the avoidance-state interface".
    3. Eight `<name>.stall.*` parameters are declared (`stall.enabled` and seven tunables), visible in `ros2 param list`/`describe`, and the callback validates sets of them.
    4. An INFO line when `stall.enabled` is changed.
  - Checked against the diff: nothing else runs on the stall-off path. Only a misconfigured `stall.*` value adds a log line (a rejected set's reason, or configure's WARN for a non-bool `stall.enabled`), as for any other tunable.
- **Stall on (`FollowPath: {stall.enabled: true}` in the controller_server parameters, or `ros2 param set /controller_server FollowPath.stall.enabled true`):** the field rules apply with the field values (30 s / 10 m progress window, 5 s zero command, 120 s avoidance hold, 30 s at goal, 2 s restart gap). The Ocean Discovery Day setup must set it explicitly to get the field behaviour back.
  - The pose is transformed above the no-plan / one-pose early return, so the monitor sees the position on zero-command cycles; a failed transform or non-finite pose there still returns the zero command (no throw), as `jazzy` does, and logs nav2_util's transform ERROR line on a TF failure.
  - A cycle without a good pose feeds the monitor no distance (NaN), so it cannot seed or lower rule 1's reference. The verdict's ERROR line prints the pose only when the cycle had one.
  - **Nav2 Jazzy aborts the goal at the first verdict:** only `NoValidControl` is subject to `failure_tolerance`; a `FailedToMakeProgress` ends the goal with FAILED_TO_MAKE_PROGRESS. The comments now say so. The verdict still latches and is re-thrown every cycle until a new goal or a restart gap (whether that latch has a purpose is in proposed issue 1).

### Proposed issues (title and a few lines; none opened)
1. **Stall verdict latch: is the every-cycle re-throw needed when Jazzy aborts at the first FailedToMakeProgress?** The comments are corrected in this pull request (`2e40030`). What is left is to decide whether the latch has any purpose, for example a `FollowPath` re-sent within `stall.restart_gap_s` inheriting the verdict. Could also go to #122 (item 5 there) rather than a separate issue.
2. **CrabbingPathFollower parameter callback: validate the whole request before applying, enforce integer upper bounds, and declare before registering the callback.** Older than this branch and shared by every tunable; the `stall.*` parameters inherit it. (a) The callback stores each value as it goes, so a request rejected on a later parameter leaves earlier ones applied while the node reports the old values (a rejected batch can turn `stall.enabled` on while the parameter reads false). (b) Integer values skip the descriptor's upper bound. (c) The declarations run after the callback is registered, so an out-of-range YAML value fails configure, where the comment says it keeps the default with a warning. Fix: validate every parameter in the request first, then apply; check integers against both bounds; declare before registering, or make the startup path match the comment. `crabbing_path_follower.cpp` (parameter callback, configure).
3. (Plan's existing note, unchanged) the trailing repeated pose / zero-length segment, already in #118.

Text proposed for a comment on #122 (for the owner's approval before posting):

> Part 3 of #117 imports the field's stall detection (`ccbc9ac`, `977d8a1`) with `stall.enabled` false by default, so no vessel changes until this issue is decided: with it off the follower commands, throws and transforms exactly as before (the only differences are log lines and the declared `stall.*` parameters). These policy points from the reviews of parts 2 and 3 are left for this issue:
> 1. Rule 1's reference only ratchets down: once it reaches 0, or a tiny value after a near arrival, later progress cannot count. This also happens with a lengthened same-goal plan. The fixed closure needed against 1 to 4 m/s currents is also open: re-seeding, or a speed-relative threshold.
> 2. Timing semantics: the window closes one sample early, and `>` and `>=` are mixed. Both were tuned in the field; changing them moves the 30 s / 5 s behaviour the demo had.
> 3. Precedence: `avoiding` is checked before `at_goal`.
> 4. "Done" is declared on the along-track projection alone; this is the core question here.
> 5. A goal re-sent within `stall.restart_gap_s` inherits a latched verdict unless the goal moved. The BT retry waits 5 s, longer than the 2 s gap. In Nav2 Jazzy the first `FailedToMakeProgress` already aborts the goal (`failure_tolerance` does not apply to it), so whether the latch is needed at all is part of this.
> 6. A second definition of "at goal": the follower recomputes it from `getTolerances()`, deliberately not from `isGoalReached()`.
> 7. The field evidence for keeping it off by default: 65 h unattended, 971 aborts, 967 on rule 1, cause not identified.
>
> Fixed in part 3 as defects, not policy: a command during a hold now clears the zero-command time, non-finite times are ignored, and a cycle without a good pose no longer feeds rule 1 a distance of 0.

Changes to the #122 text since the previous entry: item 1 drops "when the distance to go is fed as 0 on a bad-pose cycle" (fixed in `4650ced`, now listed under the fixes); the old item 7 (Jazzy aborts at the first verdict) is folded into item 5; the opening says what stall-off still differs in.

### Next step
`/review-code --branch` (pre-push re-review of `2e40030..4650ced`).

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-02 13:25 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-117 at `62526fa`
**Base**: origin/jazzy
**Depth**: Deep (reason: whole-branch classification as round 1: cross-layer, three packages, safety-critical controller path; this round reads the fix commits `2e40030`, `d26288b`, `4650ced`)
**Must-fix**: 0 | **Suggestions**: 4
**Round**: 2 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Round 2 of part 3. Round 1's must-fix is done (`2e40030`, comment-only, the four comments now say Jazzy aborts at the first `FailedToMakeProgress`; the remaining `failure_tolerance` comments are about `NoValidControl` and are right). Taken suggestions 1 and 2 are done (`4650ced`, `d26288b`); suggestion 4 is step 10 of the Jazzy list.

**Stall off equals `jazzy` (claim 1): holds.** `computeVelocityCommandsImpl` compared line by line with `origin/jazzy`: the early return does no TF call and no `distanceToGo`; the transform runs once, at `jazzy`'s place (after the speed-limit snapshot and DEBUG line), with the same arguments; `ControllerTFError` and `NoValidControl` are thrown in the same order with the same text, both before `current_segment_ = scan.segment`; the scan, sentinel seed and done return are unchanged apart from the throttled INFO line. The wrapper's added `checkStall` only resets the monitor. **Stall on:** one transform per cycle (the upper block; the lower one is skipped and `have_transform` carries the result); on the early path a bad transform or non-finite pose returns zero without throwing; with a line the checked-transform and finite-pose throws come before any cursor change; the sentinel seed is unchanged. `cycle_stall_enabled_` is written once at the top of `computeVelocityCommands` and read only by `computeVelocityCommandsImpl` and `checkStall` (same thread); the remaining `stall_enabled_` reads are the parameter callback, configure, and `stallConfig()`, whose `enabled` `checkStall` overwrites.

**Observable differences with stall off (claim 3): true.** The reworded per-instance-throttled past-the-end INFO line, the decorator's configure INFO line, the eight declared `stall.*` parameters (validated on change), and the INFO line when `stall.enabled` changes. Only a misconfigured `stall.*` value adds more (configure WARN or a rejected-set reason), as the Implementation entry says.

**New tests read as a compiler would, against Jazzy:** tf2_ros `jazzy` `Buffer` has a template constructor (`template<typename NodeT = rclcpp::Node::SharedPtr> Buffer(Clock::SharedPtr, Duration = ..., NodeT&& = NodeT(), const QoS& = ...)`), which `using tf2_ros::Buffer::Buffer;` inherits (the pattern was built with g++ `-std=c++17 -Wall -Wextra -Woverloaded-virtual` in a stand-alone stub and ran); `lookupTransform(const std::string&, const std::string&, const tf2::TimePoint&, const tf2::Duration) const` is `override` of a virtual there; Nav2 `origin/jazzy` `c7046550` `transformPoseInTargetFrame` calls `tf_buffer.transform(...)` with no same-frame shortcut, and `BufferInterface::transform` calls that overload once. `StallOffDoesNoTransformOnTheEarlyPath` fails if `d26288b` is reverted; `ABadPoseOnTheEarlyPathDoesNotSeedRule1` fails if `4650ced` is reverted (a 0 seeds `reference_m_`, so `required` is 0 and rule 1 trips at the 1 s window). `StallOnTransformsOnTheEarlyPathOncePerCycle` and the shared `NonFinitePoseWithNoLineToFollowReturnsZero` are guards, not revert detectors. **Jazzy list (claim 4):** every name exists; `test_crabbing_control` has 28 cases (10 `FollowerStallTest`, 7 `FollowerDoneTest`, 11 `CrabbingControl*`), as listed.

**Checked**: `git diff --check` clean; cppcheck on the follower and its test: nothing in the changed lines. Not compiled: the follower and its tests (no Nav2 here).

**Cross-model** (on `9546994..HEAD`): Codex complete, 2 findings: same-frame lookup counting (its must-fix is for Rolling Nav2, which short-cuts same-frame poses; Jazzy does not, so suggestion 1) and wall-clock timing in the rule-1 test (suggestion 2). Gemini complete, 3 findings: the latch with Jazzy's first-throw abort (policy, #122 / proposed issue 1, dropped); `distanceToGo` returns 0 on an empty plan (only before the first plan, and the first `setPlan` resets the monitor, dropped); no test of the "no valid pose" ERROR branch (log only, dropped). Claude adversarial: no must-fix; confirmed claims 1 and the test analysis; its two suggestions are merged into 1 and 2.

### Findings
- [ ] (suggestion) The lookup-count tests depend on Jazzy Nav2 not short-cutting a same-frame transform (Rolling Nav2 does; a backport would make `StallOffDoesNoTransformOnTheEarlyPath` pass vacuously and the stall-on count fail). Give those steps a pose in `anchor` (identity child of `map`, already in the fixture) — `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp:830-855`
- [ ] (suggestion) `ABadPoseOnTheEarlyPathDoesNotSeedRule1` is wall-clock bound: steps over 50 ms fail the fixed code, a pause over 0.5 s after the NaN step hides a regression, and a latched verdict prints ~50 identical failures. Use 1.0 m per step and `ASSERT_NO_THROW` (or break on the first throw); tell the Jazzy agent a flake here means load — `test_crabbing_control.cpp:814-828`
- [ ] (suggestion) The plan still describes the superseded resolution (throw on the early path, transform above it in all cases); bring it in line with the stall-on/off split per AGENTS.md (plan kept in sync) — `.agent/work-plans/issue-117/plan.md:49`
- [ ] (suggestion) The `stall.enabled` descriptor (field text) says "see the package README"; the package has none. Point it at `stall_monitor.hpp` or #122 — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp` (`declareCrabbingStallParams`)

## Checkpoint
**Status**: complete
**When**: 2026-12-02 13:26 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (round 2 of the pre-push review approved with no must-fix; the four suggestions go into the pull request for the Jazzy agent)
**After**: publish
**Decision**: publish

Round 2 (`2abe7d2`) approved the branch: stall off matches `jazzy` line by line, the round-1 must-fix and taken suggestions are done. Its four suggestions are not fixed here and are listed in the pull request: (1) the two lookup-count tests rely on Jazzy Nav2 not short-cutting a same-frame transform (Rolling Nav2 does), so they should use a pose in the fixture's `anchor` frame; (2) `ABadPoseOnTheEarlyPathDoesNotSeedRule1` depends on wall-clock timing; (3) `plan.md` line 49 still describes the superseded resolution (throw on the early path): the checkpoint of 12:1x and this pull request's text are what was done; (4) the `stall.enabled` parameter description points at a package README that does not exist (part 4 brings the READMEs). Reason for not fixing 1 and 2 here: those tests have never been compiled on this machine; the Jazzy agent compiles them first and is better placed to change them with a compiler at hand. Suggestion 1 must be done before the Rolling port of this package at the latest.

After the push the branch is handed to the agent on the owner's Jazzy machine, which builds, tests, re-reviews and merges on the owner's word; this host does not push to it again.

## Integrated Review
**Status**: complete
**When**: 2026-12-02 13:45 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #124 at `6e0be85`
**Sources**: 3 (Local Review (Pre-Push) @ `62526fa` (covers `6e0be85` via bookkeeping), the Jazzy build-and-test pass at `6e0be85` (host scratch `BUILD_TEST.md`), CI rollup)
**Cross-source confirmations**: 0 (no GitHub review or comment; the Jazzy build pass re-checked all four pre-push suggestions at the head)
**CI**: all-pass (`build-and-test (jazzy)` success; `build-and-test (rolling)` skipped)

No pull-request review and no conversation comment exist; that is the ordinary case. Owner directions taken as settled and not re-opened: no big changes during the port, `stall.enabled` false by default and past-end steering off until #122, stall off must behave exactly as `jazzy`. Two drafts already wait for the owner and are not repeated here: the parameter-callback issue (proposed issue 2 of the Implementation entry at `4650ced`) and the comment for #122.

Fix here (test or text only, nothing changes with stall off):

### Findings
- [x] (suggestion, Local Review (Pre-Push) @ `62526fa`; Jazzy build pass) S1. The two TF-lookup-count tests pose the vessel in `map`, the costmap frame, so they depend on Nav2 not short-cutting a same-frame transform. Jazzy's nav2_util 1.3.14 has no short-cut, so they pass for the right reason here. On a Nav2 that short-cuts they would fail (positive controls at `test_crabbing_control.cpp:843`, `:852`, `:855`), not pass vacuously as the pre-push text said; only the negative check at `:840` would be vacuous. Fix: change the fixture's `step(double x, double y)` (`test_crabbing_control.cpp:570`) to `step(double x, double y, const std::string & frame = "map")` and set `pose.header.frame_id = frame` (`:573`). Pass `"anchor"` (the fixture's identity child of `map`, `:551-555`) in every `step` call of `StallOffDoesNoTransformOnTheEarlyPath` (`:834-844`) and `StallOnTransformsOnTheEarlyPathOncePerCycle` (`:848-856`), with one comment line saying why. The expected counts stay the same. Proof: `test_crabbing_control` 28/28 on Jazzy. Mutation check: temporarily change `if (stall_on) {` at `crabbing_path_follower.cpp:1050` to `if (true) {`, confirm `StallOffDoesNoTransformOnTheEarlyPath` fails at the `:840` assertion, then restore — `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp`
- [x] (suggestion, Local Review (Pre-Push) @ `62526fa`; Jazzy build pass) S2. `ABadPoseOnTheEarlyPathDoesNotSeedRule1` depends on wall-clock time. It needs steps of 50 ms or less on average; this machine measured about 22 ms at load 7, and it is the machine that gates merges. A pause over 0.5 s after the NaN step hides a regression, and a latched verdict prints about 50 identical failures. A deterministic form exists with the existing fixtures: the follower and the stall monitor read only `clock_ = node->get_clock()` (`crabbing_path_follower.cpp:276`, `:872`), an `RCL_ROS_TIME` clock, and the test can inject time through rcl's ROS-time override (present in Jazzy `rcl/time.h`). Fix (test only, in that test, `test_crabbing_control.cpp:814-828`): add `#include "rcl/time.h"`. Before the first step, read `int64_t t = node_->get_clock()->now().nanoseconds();`, then `auto * h = node_->get_clock()->get_clock_handle();`, `ASSERT_EQ(rcl_enable_ros_time_override(h), RCL_RET_OK)` and `rcl_set_ros_time_override(h, t)`. Before each later `step` call, advance `t += 20'000'000` and set it again; the NaN step and the first line step are then exactly 20 ms apart. Inside the loop use `ASSERT_NO_THROW` so a verdict stops the test at the first throw. At the end, call `rcl_disable_ros_time_override(h)`. The fixture's real 20 ms sleep stays but no longer matters. The test then covers exactly 1.5 s of clock time at 25 m/s against 10 m per 1 s window. The fixed code never trips, and with the old 0 seed rule 1 trips at the window every run. Proof: 28/28; mutation check: set `cycle_distance_to_go_` to `0.0` instead of NaN at `crabbing_path_follower.cpp:1037`, confirm the test fails every run (`--gtest_filter=FollowerStallTest.ABadPoseOnTheEarlyPathDoesNotSeedRule1 --gtest_repeat=5`), then restore. If the override is not wanted, the fallback that loosens the dependence: 1.0 m per step, `ASSERT_NO_THROW`, and set `FollowPath.stall.restart_gap_s` to 5.0 live at the start of the test. That allows 100 ms steps, but it is still not deterministic. Other wall-clock tests in the file were read: they only wait for an expected throw within a generous deadline, or expect no throw where none can happen (stall off, avoiding, live off), so load cannot make them fail falsely — `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp`
- [x] (suggestion, Local Review (Pre-Push) @ `62526fa`; Jazzy build pass) S3. `plan.md:49` ("Pose transform") still describes the superseded resolution, the throw on the early path and the transform above it in every case. The repo's AGENTS.md (lines 34-37) keeps the plan in sync with the implementation. Fix (text only): rewrite that bullet to what was done. With stall on, the transform runs above the early return; on the early path a failed transform or non-finite pose returns the zero command (no throw) and feeds the monitor no distance (NaN). With stall off, the early path does no transform and the transform runs at `jazzy`'s place. In both modes `ControllerTFError` and `NoValidControl` are thrown only once there is a line to follow. Delete the sentence "Consequence to state in the pull request: a bad transform or non-finite pose now throws even with no plan or a one-pose plan …". Keep the last sentence (the `current_segment_` check). Proof: not built; `NonFinitePoseWithNoLineToFollowReturnsZero` (both fixtures) is the behaviour the new text describes — `.agent/work-plans/issue-117/plan.md`
- [x] (suggestion, Local Review (Pre-Push) @ `62526fa`; Jazzy build pass) S4. The `stall.enabled` description (`crabbing_path_follower.cpp:237`) and the header comment (`crabbing_path_follower.h:58`) point to a package README that does not exist yet (part 4 adds it). Fix (text only): in the description, replace "(see the package README)" with "(rules in stall_monitor.hpp)"; in the header, replace "see stall_monitor.hpp and the package README" with "see stall_monitor.hpp". Part 4 can point back to the README when it lands. No test asserts the description. Proof: the package builds; `git grep -n README marine_nav_crabbing_path_follower/src marine_nav_crabbing_path_follower/include` is empty — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp`

Not fixed here:
- O1 (Jazzy build pass): the on-set-parameters callback is registered (`crabbing_path_follower.cpp:365`) before `declareCrabbingStallParams` runs (`:659`), so declaring an overridden `stall.*` value runs the callback, which logs "`<name>` updated a -> b" at configure. It logs only when the override differs from the member default, so a configuration that sets no `stall.*` value (every platform today, step 8 of the build pass) logs nothing; the test log shows the lines because the fixtures override. This is item (c) of the pending parameter-callback draft and not a new finding. Suggest adding this symptom as one sentence to that draft when the owner takes it up. Not fixed here: the callback is shared by every tunable, and the change waits for his word.
- O2 (Jazzy build pass): no test compares the commanded twist values with `jazzy` for the same inputs with stall off. This is not a defect. The equality rests on the diff. Its hunks in `computeVelocityCommandsImpl` only clear the per-cycle bookkeeping, move the transform under `stall_on` (`:1050`, `:1102`), add `distanceToGo` under `stall_on` (`:1212`) and reword the throttled INFO line. The steering code from `p1 = global_plan_.poses[current_segment_]` on is untouched. Two pre-push reviews read it line by line, and the stall-off tests (zero command, cursor, exceptions, TF count) pass. A golden test needs the `jazzy` build to produce reference values, which is more than a fix during the port. Follow-up draft for the owner's approval: "CrabbingPathFollower: characterization test pinning commanded twists (surge, crab, yaw) for fixed poses and plans".

### False positives
- (Local Review (Pre-Push) @ `62526fa`, S1 wording) "a backport would make `StallOffDoesNoTransformOnTheEarlyPath` pass vacuously" — on a Nav2 that short-cuts same-frame transforms, the `before + 1` checks at `test_crabbing_control.cpp:843`, `:852`, `:855` would see 0 lookups and fail. The test cannot pass vacuously; only its `:840` sub-check would. The finding itself stands (S1 above); only this consequence was wrong.

### Next step
`/address-findings` (S1 to S4; test and text only, then `review-code`).

## Checkpoint
**Status**: complete
**When**: 2026-12-02 13:47 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (the four open findings are test or text only and change nothing with stall off; fixing them here is what the pull request asked of this machine)
**After**: findings
**Decision**: address

The Integrated Review at `54baeea` classifies S1 to S4 as fix here: the two lookup-count tests step with a pose in the `anchor` frame; `ABadPoseOnTheEarlyPathDoesNotSeedRule1` moves to an injected clock; the plan's "Pose transform" bullet is rewritten to what was done; the `stall.enabled` description stops naming a README the package does not have. The first Jazzy build at `6e0be85` compiled all 9 packages without a change and every functional test passed. O1 (the parameter callback firing during declare) belongs to the parameter-callback draft that waits for the owner; O2 (no test pins commanded twists) is a follow-up draft for him.

## Implementation
**Status**: complete
**When**: 2026-12-02 14:00 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #124 at `2068315`
**Addressed**: Integrated Review at `6e0be85` (2026-12-02 13:45 -05:00)
**Commits**: `d5a4f24`, `7949cf0`, `5ab0867`, `2068315`

### Actions
- [x] S1: `step()` takes the pose frame (default `map`, `test_crabbing_control.cpp:571`, `:574`); the two lookup-count tests step in `anchor` with a comment saying why (`:852-864`, `:868-878`); counts unchanged. Mutation `if (stall_on) {` -> `if (true) {` at `crabbing_path_follower.cpp:1050`: `StallOffDoesNoTransformOnTheEarlyPath` fails at `:860` (the old `:840`; 2 lookups, expected 0) and `:863` (4, expected 1); source restored, `git diff` empty — `d5a4f24`
- [x] S2: `ABadPoseOnTheEarlyPathDoesNotSeedRule1` runs on the node's ROS-time clock set through rcl's override, 20 ms per cycle (`test_crabbing_control.cpp:31` include, `:817-846`): `get_clock_type() == RCL_ROS_TIME` and every rcl return code asserted, `ASSERT_NO_THROW` in the loop (`:843`), and a scope guard (`:826-830`) disables the override on every exit, a failed assertion included (its return code checked with `EXPECT_EQ`). Checked: the follower and monitor read only that clock; the step path is monotone 20 ms (no restart gap, no PID reset, no past-end throttled log on this path); the TF buffer's jump handler logs "Detected time source change. Clearing TF buffer." at enable and disable, harmless here (the test steps in `map`; each test builds its own node, clock and buffer). Mutation NaN -> `0.0` at `crabbing_path_follower.cpp:1037`, `--gtest_repeat=5`: 5/5 fail, each once at the first throw ("stall rule 1 ... not reduced for 1.0 s (window 1.0 s); best 0.0 m, current 75.5 m"), with the guard's disable seen after each failure; source restored, `git diff` empty — `7949cf0`
- [x] S3: `plan.md:49` "Pose transform" bullet rewritten to what was done (stall on: transform above the early return, a bad pose there returns zero and feeds NaN; stall off: no transform on the early path; throws only with a line to follow, a throwing cycle does not reach `checkStall`); the "Consequence to state in the pull request" sentence removed; the `current_segment_` sentence kept — `5ab0867`
- [x] S4: description at `crabbing_path_follower.cpp:237` says "(rules in stall_monitor.hpp)"; header comment at `crabbing_path_follower.h:57-58` says "see stall_monitor.hpp"; `git grep -n README` over the package's `src` and `include` is empty; package builds — `2068315`

### Checks
- Build: `MAKEFLAGS=-j4 timeout -k 30 1800 ./build.sh --packages-select marine_nav_crabbing_path_follower --parallel-workers 2`, clean (only the existing `-Wunused-parameter` warnings in the source).
- `test.sh --packages-select marine_nav_crabbing_path_follower --parallel-workers 1 --ctest-args -j 2 --timeout 300` (domain 93): all 8 gtest binaries pass per XML, `test_crabbing_control` 28/28 (148 gtests). copyright, cpplint and uncrustify fail as on `jazzy`; none on a changed line.
- Lint before/after for the three touched code files (`ament_uncrustify`, `ament_cpplint`, `ament_cppcheck`): identical output; the test file stays uncrustify-clean.
- `test_crabbing_control --gtest_repeat=10`: 10/10 passes at load average about 7 (other agents); 10/10 passes again with six `timeout 120 yes` running (load average 8.2 on 16 CPUs; stress-ng not installed). The S2 test pinned with six `yes` to one CPU (`taskset -c 5`), `--gtest_repeat=3`: 3/3. The S2 test takes 1.55-1.67 s unpinned, 2.0-2.2 s pinned.
- Behaviour: no change in non-test code beyond the two description strings of S4.

## Local Review
**Status**: complete
**When**: 2026-12-02 14:27 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #124 at `b828b43`
**Depth**: Deep (reason: safety-critical controller path, three packages, about 1,650 changed lines; first PR-mode review, run on the Jazzy machine that compiles it)
**Must-fix**: 0 | **Suggestions**: 3

**Stall off equals `jazzy`: shown by running both, not only by reading.** A throwaway driver (scratch `review_pr1/equiv/driver.cpp`, built twice: once against the main tree's follower at `ad45b2a`, once against this head's) configures the real `CrabbingPathFollower` on a bare lifecycle node with an injected ROS clock. It feeds both the same inputs and prints every command at full precision (surge, crab, yaw, frame, stamp), every exception class and its text, the cursor, and the TF lookup count per cycle. The inputs: 16 runs, eight scenarios each with the default tunables and with twelve tuned ones (look-ahead, heading loop, gain schedule, turn-speed and curvature regulation, slew limit). The scenarios are closed-loop straight, lawnmower, arc and timestamped-trajectory lines with a current; a same-goal re-issue every cycle, and alternating sparse and dense re-issues as the decorator does; a 0.5 s control period; and edge cases. The edge cases are no plan, a one-pose plan, an empty plan, a plan with NaN, a NaN pose, a NaN yaw, an unknown frame with and without a line, a pose in another frame, ±1e308 coordinates, past the end, drift back, a PID-reset gap, time running backwards, speed limits, live parameter sets and a trailing repeated pose. Result: 22,120 commands and 8 step exceptions, byte-identical between the two builds; `ldd` confirmed each binary loaded its own follower library. Warn-and-above logs are identical. The only log difference is the expected INFO change: the reworded past-the-end line, which is now throttled per follower instance, so a second follower in the same process logs it where `jazzy`'s per-call-site throttle did not. The changed decorator lines were read: `setAvoiding` only stores an atomic, there is one configure INFO line, and the `reshapeAroundObstacles` override is now virtual.

**Stall on, against Nav2 Jazzy 1.3.14 source (`controller_server.cpp`, fetched upstream; it matches the installed version).** `FailedToMakeProgress` propagates out of `computeAndPublishVelocity`, where only `NoValidControl` is caught. It aborts the goal at once with FAILED_TO_MAKE_PROGRESS and an ERROR line (`:573-579`, `:646-693`), never crashes, and does not count against `failure_tolerance`. Thread use:
- The action thread runs `computeVelocityCommands`, `checkStall`, `setPlan` and the decorator's per-cycle `setAvoiding`.
- The parameter callback runs on the executor and touches atomics only.
- `activate`/`deactivate` run on the lifecycle thread, but they cannot overlap a control cycle. `on_activate` activates the controllers before the action server. `SimpleActionServer::deactivate` waits for the running execution without a bound before the controllers deactivate (`nav2_util/simple_action_server.hpp:294-326`). The plain `stall_monitor_` resets there are therefore safe.

Enabling or disabling mid-goal is consistent through the per-cycle snapshot. A replaced plan resets the monitor only when the goal moves.

**Tests.** The new tests test what they say.
- `ABadPoseOnTheEarlyPathDoesNotSeedRule1`: the clock-type assertion is right (a node without sim time has an `RCL_ROS_TIME` clock). The guard disables the override on every exit, and every test builds its own node, clock and buffer, so later tests are unaffected.
- The TF buffer's clear on the time-source change keeps static transforms (`StaticCache::clearList` is a no-op), and the test steps in `map` anyway.
- One assertion passes for a reason other than its branch (suggestion 2).

**Merge `6b5001e`.** Every code line `ccbc9ac`/`977d8a1` added is at the head, except deliberate replacements (the default false, the NaN seed, the atomic `avoiding_`, the fixture split). Nothing is doubled. One coverage note, not a finding: the field ran the two drift-back tests in its stall-on fixture, and they now run in `FollowerDoneTest` (stall off) only.

**Outside readers.** Claude adversarial subagent, given the worktree path, the diff command and the owner's stall-off requirement (no other reviewer's findings): no must-fix stands. Its F1 is suggestion 1 here. F2, an empty plan feeding 0, is unreachable because `setPlannerPath` throws `InvalidPath` on an empty path before `setPlan` (`:625-631`). F4 is the existing callback draft. F6's threading doubt is answered above. F3, F5, F7 and F8 are by design or covered. Gemini (agy), given the PR title, URL and diff without `.agent/work-plans` (no plan context): 6 findings. Its 1 is the same unreachable empty-plan case. Its 2 and 3 are items (b) and (a) of the pending parameter-callback draft. Its 4 is suggestion 1. Its 5 is the plan's known `NoValidControl`-streak restart. Its 6 is the wall-clock tests, which have deadlines generous enough and did not flake in the 23 repeats recorded. Codex, given the same prompt as Gemini: the 14:04 run hit its usage limit ("You've hit your usage limit ... try again at 2:25 PM"); rerun alone at 14:26 completed with 2 must-fix: a rejected `SetParametersAtomically` batch can leave `stall.enabled` on while the parameter reads false, and integer values skip every stall upper bound (e.g. `stall.max_avoid_hold_s=86400`). Both are items (a) and (b) of the parameter-callback draft that already waits for the owner, so they are referred there, not duplicated; both arise only when someone sets `stall.*` values, and neither changes a vessel that sets none. Two outside readers (Gemini and Codex) independently rated these must-fix; the owner may want that draft opened before stall detection is enabled anywhere.

Not checked: a full `controller_server` goal run with the follower (configure-only bring-up was done at `6e0be85`), the decorator wrapping the real follower over many cycles, and on-water behaviour.

### Findings
- [ ] (suggestion) Jazzy's controller_server calls `Controller::reset()` at every goal end (`publishZeroVelocity`, `controller_server.cpp:779-799`). Neither the follower nor the decorator overrides it (the decorator would also have to forward it), so with stall on a latched verdict survives the goal's end and a same-goal retry inside `stall.restart_gap_s` aborts on its first cycle (controller_server still logs it). Add this hook to item 5 of the #122 comment draft as an open fix direction, not a change here — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/crabbing_path_follower.h:66`, `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:954-958`
- [ ] (suggestion) The `stall.enabled` non-bool handling never runs. rclcpp checks a statically typed parameter's type before the on-set callbacks, and declare throws `InvalidParameterTypeException` (rclcpp jazzy `node_parameters.cpp:266-298`, `:398-415`, `:550-558`). The callback branch and configure's "keeping false" WARN are therefore dead, a YAML `stall.enabled: 1` fails configure, and the test's `stall.enabled = 1` rejection is rclcpp's, not the follower's. Also, rclcpp's `set_parameters` applies one parameter at a time (`:669-680`), so draft item (a) is reachable only through `SetParametersAtomically`. Add both to the pending parameter-callback draft — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:547-551`, `:666-676`, `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp:913`
- [ ] (suggestion) `plan.md` still says a verdict aborts "above 0 after the tolerance with PATIENCE_EXCEEDED" and proposes an issue on that basis. The Jazzy source shows `FailedToMakeProgress` aborts at the first throw regardless of `failure_tolerance`, as the code comments and the PR body now say. Text only — `.agent/work-plans/issue-117/plan.md:77`, `:148`

## Integrated Review
**Status**: complete
**When**: 2026-12-02 14:41 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #124 at `594e9b5`
**Sources**: 2 (Local Review @ `b828b43` (covers `594e9b5` via bookkeeping), CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

GitHub has no reviews and no conversation comments on the pull request. CI: `build-and-test (jazzy)` success at `594e9b5`; `build-and-test (rolling)` skipped (concluded, not a failure). The pre-push review at `62526fa` is stale; its four findings were fixed in `d5a4f24`, `7949cf0`, `5ab0867` and `2068315` and confirmed by the PR-mode review. The three suggestions of that review are ruled on below under the owner's standing directions: no big changes during the port, a defect left alone becomes an issue draft for his approval, stall detection stays off by default until he decides #122. No finding is fixed on this branch and none is left open.

Fact for the merge question: Codex and Gemini both rated items (a) and (b) of the pending parameter-callback draft must-fix (a rejected `SetParametersAtomically` batch can leave `stall.enabled` on while the parameter reads false; integer values skip every `stall.*` upper bound). With `stall.enabled` false by default no vessel is affected. The owner should have that issue opened before stall detection is enabled anywhere.

### Findings
- [x] (suggestion, Local Review @ `b828b43`) No `Controller::reset()` override, so with stall on a latched verdict survives a goal end and a same-goal retry inside `stall.restart_gap_s` aborts on its first cycle. Valid; deferred, not fixed here (stall is off by default, owner decides #122). Sentence for item 5 of the #122 comment draft: "Jazzy's controller_server calls `Controller::reset()` at every goal end, and neither the follower nor the decorator overrides it (the decorator would have to forward it), so with stall on a latched verdict survives the goal's end and a same-goal retry within `stall.restart_gap_s` aborts on its first cycle; a `reset()` override that clears the stall monitor is one fix direction." — `marine_nav_crabbing_path_follower/include/marine_nav_crabbing_path_follower/crabbing_path_follower.h:66`, `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:954-958`
- [x] (suggestion, Local Review @ `b828b43`) The non-bool `stall.enabled` branch is dead code, because rclcpp rejects a type mismatch on a statically typed parameter before the on-set callbacks run; and `set_parameters` applies one parameter at a time. Valid; deferred, not fixed here. Sentences for the parameter-callback draft: "The callback's non-bool `stall.enabled` branch and configure's 'keeping false' warning never run, because rclcpp checks a statically typed parameter's type before the on-set callbacks and throws `InvalidParameterTypeException` at declare, so a YAML `stall.enabled: 1` fails configure and the test's rejection of `stall.enabled = 1` is rclcpp's, not the follower's. Item (a) is reachable only through `SetParametersAtomically`, since rclcpp's `set_parameters` applies one parameter at a time." — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:547-551`, `:666-676`, `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp:913`
- [x] (suggestion, Local Review @ `b828b43`) `plan.md:77` and `:148` say a verdict aborts "after the tolerance with PATIENCE_EXCEEDED"; Jazzy Nav2 aborts at the first throw with FAILED_TO_MAKE_PROGRESS regardless of `failure_tolerance`. Valid as a statement about the plan text, not fix-here: the plan is the pre-implementation record, and the code comments and the PR body already state the Jazzy behaviour correctly; this entry records the correction. Consequence for the owner: the issue proposed at `plan.md:148` ("check what failure_tolerance a boat needs") rests on the wrong premise and should not be opened as written. — `.agent/work-plans/issue-117/plan.md:77`, `:148`

### False positives
- (none)

## Local Review
**Status**: complete
**When**: 2026-12-02 14:41 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**PR**: #124 at `594e9b5`
**Depth**: Deep (reason: cold read, cross-model only: codex, per handoff)
**Must-fix**: 2 | **Suggestions**: 0

Codex (codex-cli) was run by the host at 14:39 through `_cli_review.sh codex` with one cold prompt: the pull request's title, URL and the diff `origin/jazzy...594e9b5` without `.agent/` files (70,695 characters), nothing from earlier reviews. It completed with 2 findings, both rated must-fix. This entry records the lead's judgment of each against the code at `594e9b5`. Both are real, and both are already recorded in the parameter-callback issue draft (Implementation entry, "CrabbingPathFollower parameter callback", items (a) and (b)), which the newest Integrated Review flags for the owner before stall detection is enabled anywhere. Whether they are fixed here or go into that follow-up issue is the owner's decision; no change is made by this entry.

Reachability, checked against rclcpp source on this machine (rolling `node_parameters.cpp:718-729`, `parameter_service.cpp:78-119`, the same shape as the Jazzy lines the earlier review cited): `NodeParameters::set_parameters` and the `SetParameters` service call `set_parameters_atomically` once per parameter, so only a `SetParametersAtomically` request carries more than one parameter into the callback. The earlier review's statement is confirmed.

| Finding | Codex | Lead | Recorded |
|---|---|---|---|
| 1 `crabbing_path_follower.cpp:554` | must-fix | real, must-fix | yes, draft item (a) |
| 2 `crabbing_path_follower.cpp:570`, `:663` | must-fix | real, must-fix | yes, draft item (b) |

Finding 1, real: the callback stores each value as it walks the request (`stall_enabled_.store` at `:554`, `update()`'s `target.store` at `:395-398`), so a `SetParametersAtomically` request rejected on a later parameter leaves earlier ones applied while the node reports the old values. With stall off by default, Codex's example (`stall.enabled=false` first) changes nothing; the reverse order (`stall.enabled=true`, then an invalid `stall.*` value) turns stall detection on while the parameter still reads false. That is reachable only through `SetParametersAtomically`, never through `SetParameters`, `ros2 param set` or `ros2 param load`. The same partial apply hits every live tunable in the callback and is older than this branch.

Finding 2, real: the `stall.*` parameters are declared with `dynamic_typing = true` and only a `floating_point_range` (`:231-262`); rclcpp range-checks an integer value against `integer_range` only, and both `update()` (`:385-394`) and startup `read_validated` (`:604-631`, used at `:663`) check finite and the lower bound only. An integer such as `stall.min_command_speed: 100` or `stall.max_avoid_hold_s: 86400` is accepted, through any set service, `ros2 param set` with an integer literal, or YAML. With stall off it changes no command (the atomics are read only when stall is enabled), but the out-of-range value stays stored and takes effect the moment `stall.enabled` is set true.

### Findings
- [ ] (must-fix) A rejected `SetParametersAtomically` request leaves earlier parameters applied; with stall off, a batch that sets `stall.enabled=true` and then an invalid `stall.*` value turns detection on while the parameter reads false. Codex: must-fix; lead: real. Already recorded as item (a) of the parameter-callback draft; owner decides fix here or follow-up — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:554`, `:395-398`
- [ ] (must-fix) Integer `stall.*` values bypass every upper bound, live and at startup; with stall off the value is stored and acts once stall is enabled. Codex: must-fix; lead: real. Already recorded as item (b) of the parameter-callback draft; owner decides fix here or follow-up — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:570`, `:663`

## Checkpoint
**Status**: complete
**When**: 2026-12-02 14:44 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: findings
**Decision**: merge

Asked: "navigation import: merge with the two parameter findings deferred to the drafted issue, or fix them here first? Recommendation: merge." The owner's answer: "go with your recomendations". The two must-fix findings of the Codex cold read at `1b8eb3f` (a rejected atomic parameter batch leaves earlier values applied; integer stall values skip their upper bounds) are deferred to the parameter-callback issue draft, items (a) and (b), which waits for his word. He was told that neither changes a command while `stall.enabled` is false, that an atomic request setting stall on together with an invalid stall value turns it on while the parameter reads false, and that an out-of-range integer is stored until stall is enabled.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 14:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (the plan covers part 3, which is merged; part 4 needs its own plan)
**After**: plan
**Decision**: revise

Part 3 merged as pull request 124 (`56898c6`, on the owner's word, on his Jazzy machine) after a Jazzy build with every test passing and a run showing stall-off byte-identical to `jazzy`. Two Codex must-fix items on the parameter callback were deferred by the owner to the proposed parameter-callback issue. The issue stays open with parts 4 and 5.

Part 4 is field commits `cd87de8`, `c47995e`, `570a3c1` (the end-gate goal checker and the READMEs). Direction carried over, settled: imported as a prefix of the field branch with `--no-ff` so the hashes are kept; behaviour defaults that change what a vessel does stay off until design issue #122 is decided; the READMEs must say `stall.enabled` defaults to false; small defects are small commits, larger points proposed issues. Also new since part 3, by the owner: the outreach demo need not keep working; the ben single-boat simulator is the reference for real-boat behaviour.

## Plan Authored
**Status**: complete
**When**: 2026-12-02 14:58 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Plan**: `.agent/work-plans/issue-117/plan.md` at `69c0fb2`

Part 4: merge field `570a3c1` (with `cd87de8`, `c47995e`; 3 commits, 11 files, +879/-2) with `--no-ff` under part 3's merge guards; the trial merge against `7e5682a` is clean (only the follower's `CMakeLists.txt` is touched by both sides). Neither the end-gate goal checker (loaded only when listed in `goal_checker_plugins`) nor the navigator's two goal checker ids (default `""`, the tree's old literal, every SubTree on the path autoremapped) changes an unconfigured vessel, so no default-off commit; follow-ups are README corrections checked against the merged code and Nav2 Jazzy source (`stall.enabled` false and how to turn it on, abort at the first verdict with FAILED_TO_MAKE_PROGRESS, startup validation, the goal checker rejection message, the fixed `run_tasks.` prefix) and a navigator test (an XML port test runnable here, a configure gtest for Jazzy). The stale part 3 lines on PATIENCE_EXCEEDED are corrected in the Parts list and the proposed failure_tolerance issue is dropped.

## Plan Review
**Status**: complete
**When**: 2026-12-02 15:05 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #117 — Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo
**Plan**: `.agent/work-plans/issue-117/plan.md` at `69c0fb2` (part 4)
**Branch**: `feature/issue-117`
**Serves**: none (the project keeps no goals or design document).

Repository: rolker/unh_marine_navigation. Checked against the field branch in a scratch bare clone (tip `32d6aff`, `570a3c1` = `570a3c16f8ef269975b7678bf78801b0a8b5094c`), a trial merge `git merge-tree --write-tree 127b1a0 570a3c1` (clean, tree `ff13e12`), Nav2 `origin/jazzy` (`nav2_controller` 1.3.14: `controller_server.cpp`, `bt_action_server_impl.hpp`, `follow_path_action.{hpp,cpp}`, `FollowPath.action`), ben_project11 and vrx_project11 configurations on every local branch, and `unh_marine_autonomy` `origin/jazzy`. The scratch clone is removed.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One clean `--no-ff` merge of three field commits, three README correction commits, one or two test commits. |
| Issue alignment | Good | Field hashes kept, no vessel behaviour change (verified below), the issue's request for a navigator test taken up, records ride. |
| File targeting | Good | Complete except `ament_cmake_gtest` as a test dependency for 3b (finding 7). |
| Consequences | Good | The part 5 README conflict is foreseen. Part 5's default-off commit has more to change than the preview says (finding 8). |
| Principle alignment | Good | "Never document from assumptions": four of the six README findings are exact. One replacement text is itself wrong (finding 1) and two need extending (findings 2, 3). "Test what breaks": 3a can fail, but it misses a C++/XML key mismatch (finding 6). |
| ADR compliance | Good | ADR-0013 records ride in the pull request. No other ADR is triggered. |
| ROS conventions | Good | Parameters are namespaced by the navigator's fixed `getName()` and read at configure. The blackboard is seeded the same way as `default_deceleration`. |

### Answers to the host's questions

1. **Central claim holds.** With both parameters `""`, configure puts `std::string("")` under `transit_goal_checker_id` and `survey_line_goal_checker_id` on the BtActionServer's root blackboard. That blackboard is created in `BtActionServer::on_configure` and reused by `loadBehaviorTree` (activate and goal; the tree is not reloaded unless `always_reload_bt_xml`). Both FollowPath nodes are Nav2's `FollowPathAction`, with port `InputPort<std::string>("goal_checker_id", "")`. `on_tick` and `on_wait_for_result` both `getInput` the port, so the goal and the goal-updated comparison see `""` exactly as with the literal. All 21 instantiated SubTrees have `_autoremap="true"`, and none remaps either key explicitly. The chains are NavigatorSequence → HoverTask/GotoTask → GotoPose → NavigateThroughWaypoints, and SurveyLineTask → TransitAndSurveyLine → NavigateThroughWaypoints/SurveyLine, directly and through SurveyLineSetTask and SurveyAreaTask → RunSurveyAreaSubTasks. The only node without it is the `TreeNodesModel` entry, which is not instantiated. The RecoveryNode retry re-ticks the same FollowPath. The new key names collide with nothing in the tree. No port becomes required, and the port type is unchanged (string entry, string port). Even a missing key would leave `goal_.goal_checker_id` at `""`. The only observable differences are two declared parameters, one INFO line, and the WARN when exactly one id is set. In the platform repositories, `goal_checker_plugins` is `["general_goal_checker"]` in ben_project11 and vrx_project11 on every branch. Nothing sets either id, `EndGateGoalChecker` or `stall.enabled`. The field-server demo configuration was not checked: it is not local, and the demo is out of scope.
2. **README findings.** The six are right: `stall.enabled` true; the `failure_tolerance` table (`FailedToMakeProgress` is not a `NoValidControl`, so `computeControl` catches it and terminates with 105; tolerance applies to `NoValidControl` only); startup validation (descriptor range fails at declare, `read_validated` warns and keeps the default); the rejection message (fresh goal: ERROR "FollowPath called with goal_checker name … which does not exist", `ControllerException` → `UNKNOWN` 100; preempt: INFO "Terminating action, invalid goal checker"); the navigator prefix (`getName()` is fixed `"run_tasks"`); the avoidance stall-pause qualification. Checked as correct: `kStallTunables` defaults and ranges, the 5 s Wait and 3 retries, `alignPoses` (the last pose keeps the last segment's yaw), `SetPathFromTask` copying poses unchanged, ben's 5 Hz `controller_frequency`, the example YAML's node name `bt_task_navigator`, the avoidance `dynamic_cast` and its log line, and `setAvoiding` before the primary's compute and on deactivate. New items are in findings 1 to 5.
3. **Tests.** 3a can fail: removing any `_autoremap` on the chain breaks it. It cannot see a C++/XML key mismatch, which the `""` default hides (finding 6). 3b is feasible on Jazzy. `BehaviorTreeNavigator::on_configure` does not load the tree (`BtActionServer::on_activate` does), so no BT plugin list is needed. It does need the node parameters that `BtActionServer::on_configure` reads with `get_parameter` (finding 7).
4. **Merge guards and Jazzy list.** The guards are sound and the hashes are right. Baseline `56898c6` is part 3's merge and contains `977d8a1`. Test names are real: `test_end_gate` has 6 `EndGate.*` and the 5 named `EndGateCheckerTest.*`, with its own `rclcpp::init` environment, and the six listed targets exist. `test_gain_schedule`, `test_turn_speed_factor` and `test_curvature_speed_factor` are covered by item 5.
5. **Part 5 preview.** `past_end_speed_factor` 0 is exactly today's command. In `pastEndCommand`, `!(speed_factor > 0)` returns the untouched zero `cmd_vel` before any heading or speed is set, with no visualization publish, as the old `return cmd_vel;`. The remaining differences are not motion: two new marine_control panel controls (control set 15) and throttled INFO lines. See finding 8 for what the default-off commit must touch.

### Findings

1. **[Principle alignment, medium]** Step 2's replacement for "End of the path" and "What a boat sees" with stall off says a boat past the end "sits on a zero command until the goal checker or a re-plan ends the goal". That is wrong in still water. The controller_server's own progress checker ends it: ben has `SimpleProgressChecker` 0.5 m / 10 s, and `computeAndPublishVelocity` throws `FailedToMakeProgress` → 105, after which the SurveyLine RecoveryNode waits and retries. Only when a current keeps moving the boat (the 2026-10-22 case) does it sit until the goal checker or a re-plan ends the goal. Say both cases.
2. **[Principle alignment, low]** For the rejection message, also give the preempt path's result. `terminate_current()` with no result sends `error_code` 0 (NONE), not 100, so `{follow_path_error_code}` is 0. This is the likely path for the survey FollowPath, which preempts a live transit goal (`run_tasks.xml` comments, #28).
3. **[Principle alignment, low]** The end-gate parameter paragraph (field README lines 163-164) needs the same startup-validation correction as the follower's. A double outside [0, 1000] fails at declare, and the controller_server's configure fails. A negative integer is warned and the default kept. An integer above 1000 is accepted (the noted callback item). Step 2 lists startup validation only for the follower.
4. **[Principle alignment, low]** The navigator README should name `default_task_navigator_bt_xml`: a node-level parameter, not under `run_tasks.`, that selects the tree. The two ids take effect only in a tree that carries the two ports.
5. **[Principle alignment, low]** The follower README Tests section says test_crabbing_control covers "the done latch". Since `a7f3dbd` the `FollowerDoneTest` cases test re-engagement, not a latch: reword.
6. **[Principle alignment, low]** In 3a, also assert that the two key strings appear in `task_navigator.cpp`'s blackboard `set` calls (3b is Jazzy-only and may fall back). A typo there is invisible with the `""` default (`getInput` fails, the id stays `""`) and breaks only a configured vessel. Also assert that no node writes either key (no output port, no `Script` assignment). The new `.py` is linted by `ament_lint_auto` (flake8, pep257), so keep it clean against the baseline.
7. **[File targeting, low]** 3b: add `<test_depend>ament_cmake_gtest</test_depend>`, plus any test-only dependency such as `tf2_ros` for `FeedbackUtils`. Declare on the test node the parameters `BtActionServer::on_configure` reads without declaring: `action_server_result_timeout`, `bt_loop_duration`, `default_server_timeout`, `default_cancel_timeout`, `wait_for_service_timeout`, `always_reload_bt_xml`, `error_code_names`. Override `default_task_navigator_bt_xml` to avoid the ament index lookup. Pass an empty `plugin_lib_names`. With these, the fallback should not be needed.
8. **[Consequences, low, part 5]** The default-off commit must change the declared default in `kTunables` as well as the header's `std::atomic<double> past_end_speed_factor_{0.5}`: the declare uses `kTunables`, and `read_validated` sees the declared value. Several field tests assume steering by default and must set 0.5 explicitly: `test_past_end`'s closed-loop cases, `test_crabbing_control`'s "default steering back" case, and `6a7a5c9`'s `test_wraps_crabbing_follower`. Belongs in part 5's plan.

### Summary

The central claim is verified line by line: with both ids unset, every FollowPath gets exactly the `""` that `jazzy` passes today, on every path including the retry. No platform configuration selects the end gate. The plan is ready. Findings 1 to 7 refine steps 2 and 3 and can be applied during implementation; finding 8 is for part 5.

### Recommended Actions

- [ ] Step 2: fix the stall-off wording (finding 1), add the preempt result code (2), the end-gate startup validation (3), `default_task_navigator_bt_xml` (4) and the Tests wording (5).
- [ ] Step 3a: add the C++ key check and the no-writer check (6). Step 3b: add the dependencies and parameter set-up (7).
- [ ] Part 5 plan: carry finding 8.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 14:58 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (plan review verdict ready; its findings are corrections applied during implementation)
**After**: plan
**Decision**: proceed

Plan `69c0fb2`, Plan Review `3b484e0` (ready; the central claim, that a vessel whose configuration does not mention the end gate changes nothing, confirmed line by line). Findings 1 to 7 are corrections for the implementation (README wording for still water and the progress checker, result code 0 on a preempting goal, the end gate's startup-validation sentence, `default_task_navigator_bt_xml`, the follower README's "done latch", the pytest checking the C++ key strings and that no node writes the keys, the configure gtest's setup). Finding 8 belongs to part 5's plan and is carried there.

## Implementation
**Status**: complete
**When**: 2026-12-02 15:06 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-117 at `ee85ac2`

Part 4 of #117: plan `69c0fb2`, with Plan Review `3b484e0` findings 1 to 7 applied (finding 8 is for part 5).

### Commits (for the pull request body)

| Commit | What |
|---|---|
| `108a47f` | Merge of field `570a3c1` (with `cd87de8`, `c47995e`) from `git@gitcloud:field/unh_marine_navigation.git` branch `jazzy`. `--no-ff`, no conflicts (git auto-merged the follower's `CMakeLists.txt`, which now lists both `stall_monitor.cpp` and `end_gate_goal_checker.cpp` and both tests) |
| `8daa96e` | docs(crabbing_path_follower): README matches the merged code and Nav2 Jazzy |
| `b21509c` | docs(bt_task_navigator): README matches the merged code and Nav2 Jazzy |
| `c1869ed` | docs(avoidance_controller): the stall pause applies only with stall.enabled |
| `4514975` | test(bt_task_navigator): the goal checker ids reach both FollowPath nodes (pytest) |
| `ee85ac2` | test(bt_task_navigator): configure puts the goal checker ids on the blackboard (gtest) |

Merge guards: the tree was clean and the pre-merge HEAD recorded (`5d7b620`). The field branch was fetched to `refs/field-import/jazzy` (tip `32d6aff`). `570a3c1` resolved to `570a3c16f8ef269975b7678bf78801b0a8b5094c` and is an ancestor of the tip. After the merge, `HEAD^1` = `5d7b620` and `HEAD^2` = `570a3c16…`; `cd87de8` and `c47995e` are ancestors of HEAD; no conflict markers. The temporary ref is deleted.

README corrections, each checked against the merged code and Nav2 `origin/jazzy` (`nav2_controller` 1.3.14, `controller_server.cpp`):
- **Follower README** (`8daa96e`):
  - `stall.enabled` defaults to `false`; the README says how to turn it on (YAML under `controller_server: FollowPath: stall: enabled: true`, or `ros2 param set /controller_server FollowPath.stall.enabled true`) and that it stays off until #122 is decided.
  - "End of the path" and "What a boat sees" cover both settings. With stall on, rule 2 applies. With stall off, in still water the progress checker (ben 0.5 m in 10 s, `:646-654`) aborts with 105; when a current keeps moving the boat, it sits until the goal checker or a re-plan ends the goal.
  - The latch paragraph is corrected, and the `failure_tolerance` table is replaced. Jazzy aborts at the first `FailedToMakeProgress` with 105, whatever the tolerance (`:573-579`, `:665-693`).
  - Startup and live validation of the stall parameters and of the end gate's two parameters are described as the code does them. A double outside the range fails at declare. A value in range that validation rejects, a NaN or a non-numeric value is warned and the default kept. An integer is checked against the lower bound only. A non-bool `stall.enabled` fails at declare.
  - The end-gate paragraph "the stall monitor then ends that goal" is qualified.
  - The invalid goal checker id case is corrected. A new goal gets the ERROR "FollowPath called with goal_checker name … which does not exist" and `UNKNOWN` (100) (`:393-417`, `:481-486`, `:601-607`). A preempting goal gets the INFO "Terminating action, invalid goal checker … requested." and error code 0 (`:740-747`).
  - Tests: "the done latch" becomes "re-engagement past the end (`FollowerDoneTest`)".
- **Navigator README** (`b21509c`): the prefix is always `run_tasks.` (`getName()` is fixed); it names `default_task_navigator_bt_xml` (node-level, picks the tree; the ids act only in a tree with the two ports); the same rejection correction.
- **Avoidance README** (`c1869ed`): the stall pause applies only with `stall.enabled` true. With false, the follower only stores the flag.
- Checked and left as they were: `kStallTunables` defaults and ranges, the end gate's defaults and its [0, 1000] range, the 5 s Wait and 3 retries, the example YAML, the avoidance `dynamic_cast` and its log line, and `setAvoiding` before the primary's compute and on deactivate.

Tests:
- `test_run_tasks_goal_checker_ports.py` (`4514975`): standard library only, 5 cases. They check:
  - there are exactly two FollowPath nodes, each reading its key;
  - both trees are reachable from `main_tree_to_execute`;
  - every SubTree leading to a FollowPath has `_autoremap="true"` and no explicit remap of either key;
  - no node writes either key (no other attribute references `{key}`, and no script assignment);
  - `task_navigator.cpp` seeds exactly those two keys with `getBlackboard()->set("<key>", <key>)` and declares `getName() + ".<key>"`.

  CMake uses `ament_add_pytest_test`, and `package.xml` adds `ament_cmake_pytest`.
- `test_task_navigator_params.cpp` (`ee85ac2`): `TaskNavigator::on_configure` on a bare `rclcpp_lifecycle::LifecycleNode`. It passes empty `plugin_lib_names`, overrides `default_task_navigator_bt_xml` (no ament index lookup) and reads the blackboard through a subclass. Three cases: `UnsetIdsAreEmptyOnTheNodeAndTheBlackboard`, `BothIdsReachTheBlackboard`, `OneIdSetStillConfigures`. `package.xml` adds `ament_cmake_gtest`, `rclcpp_lifecycle` and `tf2_ros`.
  - Differs from review finding 7: on Jazzy, `BtActionServer`'s constructor already declares `bt_loop_duration`, `default_server_timeout`, `default_cancel_timeout`, `action_server_result_timeout`, `always_reload_bt_xml`, `wait_for_service_timeout` and `error_code_names` when they are not declared (`bt_action_server_impl.hpp:57-106`), so the test does not declare them.
  - The test does not call `on_cleanup()`. It destroys the navigator instead, so it does not rely on halting a tree that was never loaded.

Not changed: no code outside tests. No vessel's behaviour changes.

### Checked here (Rolling-only machine; Nav2 does not build)

- The six `EndGate.*` cases of `test_end_gate.cpp`, copied with `end_gate.hpp` into a scratch file and built with g++ (`-std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS`, `-lgtest`) at the merge tree: 6 passed, no warnings.
- The four stand-alone tests of parts 1 to 3, built the same way: `test_stall_monitor` 24 passed, `test_cursor_scan` 24, `test_path_geometry` 23, `test_plan_cursor` 10.
- `python3 -m pytest marine_nav_bt_task_navigator/test/test_run_tasks_goal_checker_ports.py`: 5 passed. `ament_flake8` and `ament_pep257` (Rolling): no problems. The test was shown to fail (1 failed, 4 passed each time) on five mutations, each reverted:
  - `_autoremap` removed on `TransitAndSurveyLine -> SurveyLine`;
  - `_autoremap="false"` on `NavigatorSequence -> HoverTask`;
  - the C++ key `"survey_line_goal_checker_id"` misspelt;
  - a `Script` writing `transit_goal_checker_id :=`;
  - the transit FollowPath back to `goal_checker_id=""`.
- `test_task_navigator_params.cpp`:
  - `ament_uncrustify` clean; `ament_cpplint` reports only the missing copyright line, as for every file in the package.
  - `g++ -fsyntax-only` against Rolling headers and a stub of the Nav2 Jazzy API it uses (`FeedbackUtils`, `NavigatorMuxer`, `on_configure`'s signature, a protected `bt_action_server_` with `getBlackboard()`): no errors. The only warning is Rolling's `tf2_ros/buffer.h` deprecation; Jazzy's header is `buffer.h`, and the Rolling port must switch to `.hpp`.
- `git diff --check` on the merge and on each follow-up commit: clean.
- `git grep`: no configuration outside comments sets `goal_checker_plugins`, either id, or `stall.enabled: true`.
- **Not compiled:**
  - `end_gate_goal_checker.cpp` and the five `EndGateCheckerTest.*` cases;
  - `task_navigator.cpp` with `c47995e`;
  - `test_task_navigator_params.cpp` against real Nav2;
  - both new CMake blocks (not even configured: `find_package(nav2_core)` fails here).

### For the Jazzy agent: build and run (baseline `56898c6`, part 3's merge; lint compared with the baseline, not required clean)

1. Build `marine_nav_crabbing_path_follower` and `marine_nav_bt_task_navigator` (and what they need) with a named job count (`--parallel-workers 4`). Report any new warning against the baseline.
2. `test_end_gate`: all 11 cases pass: 6 `EndGate.*` and 5 `EndGateCheckerTest.*` (`DefaultsAndGoalYawGiveTheGate`, `DegenerateGoalOrientationLeavesOnlyTheRadius`, `IntegerYamlValuesAreAccepted`, `InvalidStartupValueFallsBackToTheDefault`, `LiveUpdatesAreValidated`).
3. `test_run_tasks_goal_checker_ports` (5 pytest cases) and `test_task_navigator_params` pass: `TaskNavigatorParamsTest.UnsetIdsAreEmptyOnTheNodeAndTheBlackboard`, `BothIdsReachTheBlackboard` and `OneIdSetStillConfigures`. If the gtest cannot be built or run, report why and do the bring-up line in item 6 instead.
4. `test_crabbing_control`, `test_stall_monitor`, `test_cursor_scan`, `test_path_geometry`, `test_plan_cursor`, `test_avoidance_control`: pass as at the baseline (nothing in them changed).
5. Whole project test set against the baseline: only lint cases fail. The new `.py` and `.cpp` add only the copyright and cpplint copyright cases the package already fails.
6. Bring-up with ben's configuration (one goal checker, ids unset):
   - the controller_server's one-time WARN "No goal checker was specified … will use only plugin loaded general_goal_checker" appears as before;
   - a FollowPath goal runs;
   - the navigator logs "TaskNavigator: goal checkers: transit '', survey line ''".
7. Plugin load: `marine_nav_crabbing_path_follower::EndGateGoalChecker` loads by name (pluginlib lists it, or a controller_server started with it as a goal checker logs "EndGateGoalChecker <id>: corridor_half_width 20.0 m, xy_goal_tolerance 5.0 m").
8. `grep`: no configuration in the repository sets `goal_checker_plugins`, the two ids or `stall.enabled: true` (test fixtures excepted). `cd87de8`, `c47995e`, `570a3c1` are ancestors of the head.
9. Merge with a merge commit (not squash). Afterwards the three are ancestors of `jazzy`.

### Behaviour

- **A vessel that does not configure the end gate (ben, vrx, every vessel today): no change.**
  - `EndGateGoalChecker` is instantiated only when listed in the controller_server's `goal_checker_plugins`. Nothing lists it, and ben_project11 and vrx_project11 list only `general_goal_checker`.
  - The two navigator ids default to `""`. Every FollowPath goal gets the `""` the tree passed as a literal before (review `3b484e0` traced every SubTree on the path; the new pytest pins it).
  - Observable differences: two declared parameters, `run_tasks.transit_goal_checker_id` and `run_tasks.survey_line_goal_checker_id`, and one INFO line at configure.
  - Stall detection stays off (part 3).
- **A vessel that configures the end gate:**
  - It lists the checker in `goal_checker_plugins` (for example `["general_goal_checker", "end_gate_goal_checker"]` with `plugin: marine_nav_crabbing_path_follower::EndGateGoalChecker`) and sets both navigator ids, spelled exactly as in that list (`transit_goal_checker_id: general_goal_checker`, `survey_line_goal_checker_id: end_gate_goal_checker`).
  - Survey lines then end when the boat is within `xy_goal_tolerance` (5 m) of the end, or on or past the perpendicular through the end pose within `corridor_half_width` (20 m) of the line's extension. An overshoot completes the line instead of leaving it to the progress checker or (stall on) rule 2.
  - Transits keep `SimpleGoalChecker`.
  - Preconditions: the goal pose's yaw must point along the line (an identity orientation gives an east-pointing gate), and only straight two-pose lines are safe (an earlier leg of a multi-leg pattern can cross the corridor beyond the gate).
  - With two checkers loaded, an empty or misspelt id aborts the FollowPath: `UNKNOWN` (100) on a new goal, error code 0 on a preempting goal.
  - No vessel selects it until #122 is decided.

### Proposed issues (none opened; the owner approves each)

1. **Add to the pending parameter-callback issue draft**: `EndGateGoalChecker`'s parameter callback (`end_gate_goal_checker.cpp:98-126`) has the same two flaws as the follower's.
   - (a) A `SetParametersAtomically` request rejected on its second parameter leaves the first applied, because the callback stores as it walks.
   - (b) An integer value skips the descriptor's 1000 upper bound, at startup (`:88`) and live (`:112`), since rclcpp range-checks only doubles against a `floating_point_range`.

   Neither matters until a vessel configures the checker.
2. No other new issue. The README's "known gap" lines point at item (b) for both classes.

### Comment for #122 (text only; the owner approves before posting)

> The end-gate goal checker from the 2026-10-22 field work is now on `jazzy` (part 4 of #117) as one answer to "who decides a line is finished": `marine_nav_crabbing_path_follower::EndGateGoalChecker` accepts a survey line as finished when the boat is within a radius of the end or has crossed the perpendicular through the end pose inside a corridor around the line, so an overshoot completes the line. It stays off unless configured: a controller_server must list it in `goal_checker_plugins` and the navigator must set `run_tasks.survey_line_goal_checker_id` (and `transit_goal_checker_id`); no vessel does. It assumes the end pose's yaw points along the line and suits straight two-pose lines only. Whether to select it, and how it fits with stall detection (also off), is left to this issue.

### For the owner

- Nothing differed from the plan beyond the review's corrections. Exceptions: the configure gtest does not declare the BtActionServer parameters, because the Jazzy constructor declares them itself, and it does not call `on_cleanup()`.
- The two README fixes were folded into one commit per README before any push (a `fixup!` autosquashed onto `8daa96e`; the merge commit was the rebase base and is unchanged).
- No pre-commit hook is installed in this clone, so the commits ran none.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-02 15:14 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-117 at `252aaa2`
**Base**: origin/jazzy (`56898c6`)
**Depth**: Standard (reason: 17 files, +1465/-91, new Nav2 plugin and navigator parameters; Deep adds no specialist)
**Must-fix**: 1 | **Suggestions**: 4
**Round**: 1 | **Ship**: continue — round 1: 1 must-fix (mechanical); first round always re-reviews after fixes

Part 4 (merge `108a47f` of field `570a3c1` with `cd87de8`, `c47995e`; follow-ups `8daa96e`, `b21509c`, `c1869ed`, `4514975`, `ee85ac2`). Checked against Nav2 `origin/jazzy` (`nav2_controller` 1.3.14: `controller_server.cpp`, `nav2_core/goal_checker.hpp`, `controller_exceptions.hpp`, `behavior_tree_navigator.hpp`, `bt_action_server_impl.hpp`, `simple_action_server.hpp`, `nav2_util` CMake exports).

- **Unconfigured vessel (ids `""`, end gate not listed): no change confirmed.** The new configure code declares two string parameters with `""`, reads them, logs one INFO (WARN only when exactly one is set), and seeds two blackboard keys; nothing on that path can throw with the defaults. Every SubTree to both FollowPaths is autoremapped; `findGoalCheckerId` with `""` and one checker picks it as before.
- **EndGateGoalChecker vs Jazzy `GoalChecker`**: signatures match; `reset()` (called from `setPlannerPath`) is a correct no-op for a stateless checker; `getTolerances()` reporting `xy_goal_tolerance` and `lowest()` elsewhere fits the interface and its only in-repo user (`checkStall`, which needs xy > 0); thresholds are atomics. The callback's atomicity and integer-above-1000 gaps are the settled proposed issue, not findings.
- **READMEs**: every statement checked was correct (prefix `run_tasks.`, `default_task_navigator_bt_xml`, 100 on a new goal, 0 on a preempt, 105 at the first `FailedToMakeProgress` whatever `failure_tolerance`, startup/live validation, stall defaults and ranges, avoidance sink). Incomplete points are suggestions below.
- **Tests**: the pytest is registered with `ament_add_pytest_test`, runs from source under `colcon test` (5 passed here). The gtest's headers, `on_configure` signature, protected `bt_action_server_`, BtActionServer self-declared parameters and empty plugin list all fit Jazzy; it can fail for the reasons it names, except for the must-fix.
- **Jazzy list**: complete; the 11 `test_end_gate` names and 3 `TaskNavigatorParamsTest` names are real; `test_gain_schedule`, `test_turn_speed_factor`, `test_curvature_speed_factor` are covered by item 5.
- **Cross-model**: Codex failed (usage limit). Gemini ran: its must-fixes are the settled parameter-callback items or teardown/startup-consistency points outside policy; nothing new of substance.

### Findings
- [x] (must-fix) The test's `default_task_navigator_bt_xml` override does not skip the ament index lookup: an override is not a declared parameter, so `getDefaultBTFilepath`'s `!has_parameter` branch still calls `get_package_share_directory`, which throws in a `colcon test` whose environment does not hold this package's own install prefix (colcon sets up dependencies only); declare it on the node before `on_configure` (or `automatically_declare_parameters_from_overrides(true)`) so the comment is true — `marine_nav_bt_task_navigator/test/test_task_navigator_params.cpp:35-37`
- [x] (suggestion) Preempt path in both READMEs is incomplete: Jazzy also logs the ERROR "FollowPath called with goal_checker name …" (`findGoalCheckerId`, `controller_server.cpp:405-408`) before the INFO, and after `terminate_current()` `updateGlobalPath` returns without `setPlannerPath`, so `computeControl` keeps driving the previous (transit) path with no goal handle until it ends (`:540-547`, `:733-747`); say so, since "aborted" reads as stopped — `marine_nav_crabbing_path_follower/README.md` "Selecting it for survey lines only", `marine_nav_bt_task_navigator/README.md` "Goal checker selection"
- [x] (suggestion) `survey_line_goal_checker_id` is navigator-wide, so it applies to every SurveyLine including multi-pose TrackLines and coverage lines; the "use it for straight (two-pose) lines" advice cannot be followed per line — say so, and state that an identity goal orientation on a westward line counts as reached at once — `marine_nav_crabbing_path_follower/README.md` EndGateGoalChecker section
- [x] (suggestion) "transits and gotos" leaves out the Hover approach, which also runs `GotoPose → NavigateThroughWaypoints` and so uses `transit_goal_checker_id` — `marine_nav_bt_task_navigator/README.md` table, `task_navigator.cpp:41`
- [x] (suggestion) A non-string YAML value for either id makes `as_string()` throw and fails the navigator's configure (as the existing parameters do); low, only for a configured vessel — `marine_nav_bt_task_navigator/src/task_navigator.cpp:51-58` (deferred: not fixed, same as the existing parameters; added to the proposed parameter-handling issue (host decision))

## Implementation
**Status**: complete
**When**: 2026-12-02 15:16 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-117 at `518aa34`
**Addressed**: Local Review (Pre-Push) at `252aaa2` (2026-12-02 15:14 -05:00)
**Commits**: `7530265`, `e15519f`, `9766fe6`, `518aa34`

Part 4 of #117, round 1 fixes. Host decisions applied as given: the must-fix fixed, the three README suggestions taken (one commit per README, plus the `task_navigator.cpp` comment on its own), the non-string-id suggestion not fixed and added to the proposed parameter-handling issue. No rebase or amend; the merge commit `108a47f` and its field parent are unchanged.

### Actions
- [x] (must-fix) The configure gtest now declares `default_task_navigator_bt_xml` on the node before `on_configure` (`test_task_navigator_params.cpp:42`), so our `getDefaultBTFilepath`'s `!has_parameter` branch (`task_navigator.cpp:105-112`) is skipped and `get_package_share_directory` is never called; the comment says why (an override alone is not a declared parameter). Declaring was the smaller change: Jazzy's `BehaviorTreeNavigator::on_configure` calls `getDefaultBTFilepath(parent_node)` before anything else touches the node (`nav2_core/behavior_tree_navigator.hpp:202` on `origin/jazzy`), and `automatically_declare_parameters_from_overrides` would also declare the two id overrides, which `declare_parameter_if_not_declared` copes with but which would change what the test exercises. — `7530265`
- [x] (suggestion) Preempt path in both READMEs, checked against Nav2 `origin/jazzy` (`nav2_controller` 1.3.14): a preempting goal with an invalid id logs `findGoalCheckerId`'s ERROR (`controller_server.cpp:405-408`), then the INFO and `terminate_current()` (`:743-747`), which aborts the new goal with a default result (error code 0) and resets the handle (`simple_action_server.hpp:579-596`). `updateGlobalPath` returns before `setPlannerPath` (`:767`), so the loop (`:534-541`) keeps the previous path and previous goal checker with no goal handle; it ends at that path's end ("Reached the goal!" `:537`, `succeeded_current` a no-op), on an exception caught at `:551-614`, or when a valid goal preempts. Each cycle logs "Checking for cancel but current goal is not available" (`simple_action_server.hpp:459`, from `controller_server.cpp:512`) and "Trying to publish feedback when the current goal handle is not active" (`simple_action_server.hpp:520`, from `controller_server.cpp:718`). A retry while that loop runs is a preempt again, since `handle_goal` queues it while `is_running()` (`simple_action_server.hpp:205`). — follower README `e15519f` (`README.md:239-251`), navigator README `9766fe6` (`README.md:41-48`)
- [x] (suggestion) Survey line id is navigator-wide: the follower README now says the end gate is usable only where every survey line is straight, because `survey_line_goal_checker_id` applies to every `SurveyLine` (`run_tasks.xml:585` via `TransitAndSurveyLine`, reached from `SurveyLineTask` `:519` on its own, in `SurveyLineSetTask` `:493`, and as a `survey_area` sub-task `:312`, sonar coverage lines included `:362`); and that an identity orientation on a westward line is reached at once (along-track offset > 0, cross-track ≈ 0: `end_gate.hpp:52-57`). — `e15519f` (`README.md:194-205`)
- [x] (suggestion) "transits and gotos" → every `NavigateThroughWaypoints` (FollowPath `run_tasks.xml:188`): the survey-line lead-in (`:580`), `GotoTask` (`:63`) and `HoverTask`'s approach (`:108`), both through `GotoPose` (`:32-34`). — follower README `e15519f` (`README.md:227-229`), navigator README table `9766fe6` (`README.md:23-24`), comment `task_navigator.cpp:40-44` `518aa34`
- [x] (suggestion) A non-string YAML value for either id makes `as_string()` throw and fails configure — `task_navigator.cpp:52-59` (deferred: not fixed, same as the existing parameters; added to proposed issue 1 below, host decision)

### Commits (for the pull request body)

| Commit | What |
|---|---|
| `108a47f` | Merge of field `570a3c1` (with `cd87de8`, `c47995e`) from `git@gitcloud:field/unh_marine_navigation.git` branch `jazzy`. `--no-ff`, no conflicts (git auto-merged the follower's `CMakeLists.txt`, which now lists both `stall_monitor.cpp` and `end_gate_goal_checker.cpp` and both tests) |
| `8daa96e` | docs(crabbing_path_follower): README matches the merged code and Nav2 Jazzy |
| `b21509c` | docs(bt_task_navigator): README matches the merged code and Nav2 Jazzy |
| `c1869ed` | docs(avoidance_controller): the stall pause applies only with stall.enabled |
| `4514975` | test(bt_task_navigator): the goal checker ids reach both FollowPath nodes (pytest) |
| `ee85ac2` | test(bt_task_navigator): configure puts the goal checker ids on the blackboard (gtest) |
| `7530265` | test(bt_task_navigator): declare the BT XML parameter so configure skips the ament index |
| `e15519f` | docs(crabbing_path_follower): end gate README covers the preempt path and the navigator-wide id |
| `9766fe6` | docs(bt_task_navigator): README covers the preempt path and what each goal checker id selects |
| `518aa34` | docs(bt_task_navigator): the transit goal checker id also covers a hover's approach (comment only) |

Merge guards (unchanged from the implementation entry): `HEAD^1` of `108a47f` = `5d7b620`, `HEAD^2` = `570a3c16f8ef269975b7678bf78801b0a8b5094c`; `cd87de8` and `c47995e` are ancestors; no conflict markers.

### Checked here (Rolling-only machine; Nav2 does not build)

- The six `EndGate.*` cases of `test_end_gate.cpp` (with `end_gate.hpp`, copied into a scratch file, g++ `-std=c++17 -Wall -Wextra -D_GLIBCXX_ASSERTIONS`, `-lgtest`): 6 passed, no warnings.
- The four stand-alone tests, built the same way: `test_stall_monitor` 24 passed, `test_cursor_scan` 24, `test_path_geometry` 23, `test_plan_cursor` 10.
- `python3 -m pytest marine_nav_bt_task_navigator/test/test_run_tasks_goal_checker_ports.py`: 5 passed. `ament_flake8` and `ament_pep257` (Rolling): no problems.
- `ament_uncrustify` on `test_task_navigator_params.cpp`: no problems. On `task_navigator.cpp` it reports only divergences that predate this part (none in the comment hunk).
- `git diff --check` on each new commit: clean. No pre-commit hook is installed in this clone, so the commits ran none.
- **Not compiled:**
  - `end_gate_goal_checker.cpp` and the five `EndGateCheckerTest.*` cases;
  - `task_navigator.cpp` (with `c47995e`, and the comment change);
  - `test_task_navigator_params.cpp` against real Nav2, including the new `declare_parameter` line (not re-run even under the stub this round);
  - both new CMake blocks (not even configured: `find_package(nav2_core)` fails here).

### For the Jazzy agent: build and run (baseline `56898c6`, part 3's merge; lint compared with the baseline, not required clean)

1. Build `marine_nav_crabbing_path_follower` and `marine_nav_bt_task_navigator` (and what they need) with a named job count (`--parallel-workers 4`). Report any new warning against the baseline.
2. `test_end_gate`: all 11 cases pass: 6 `EndGate.*` and 5 `EndGateCheckerTest.*` (`DefaultsAndGoalYawGiveTheGate`, `DegenerateGoalOrientationLeavesOnlyTheRadius`, `IntegerYamlValuesAreAccepted`, `InvalidStartupValueFallsBackToTheDefault`, `LiveUpdatesAreValidated`).
3. `test_run_tasks_goal_checker_ports` (5 pytest cases) and `test_task_navigator_params` pass: `TaskNavigatorParamsTest.UnsetIdsAreEmptyOnTheNodeAndTheBlackboard`, `BothIdsReachTheBlackboard` and `OneIdSetStillConfigures`. The gtest declares `default_task_navigator_bt_xml` itself, so it must pass under `colcon test` without the package's own install prefix on the ament index; its log shows "TaskNavigator: Default BT XML file: unused.xml". If the gtest cannot be built or run, report why and do the bring-up line in item 6 instead.
4. `test_crabbing_control`, `test_stall_monitor`, `test_cursor_scan`, `test_path_geometry`, `test_plan_cursor`, `test_avoidance_control`: pass as at the baseline (nothing in them changed).
5. Whole project test set against the baseline: only lint cases fail. The new `.py` and `.cpp` add only the copyright and cpplint copyright cases the package already fails.
6. Bring-up with ben's configuration (one goal checker, ids unset):
   - the controller_server's one-time WARN "No goal checker was specified … will use only plugin loaded general_goal_checker" appears as before;
   - a FollowPath goal runs;
   - the navigator logs "TaskNavigator: goal checkers: transit '', survey line ''".
7. Plugin load: `marine_nav_crabbing_path_follower::EndGateGoalChecker` loads by name (pluginlib lists it, or a controller_server started with it as a goal checker logs "EndGateGoalChecker <id>: corridor_half_width 20.0 m, xy_goal_tolerance 5.0 m").
8. `grep`: no configuration in the repository sets `goal_checker_plugins`, the two ids or `stall.enabled: true` (test fixtures excepted). `cd87de8`, `c47995e`, `570a3c1` are ancestors of the head.
9. Merge with a merge commit (not squash). Afterwards the three are ancestors of `jazzy`.

### Behaviour

- **A vessel that does not configure the end gate (ben, vrx, every vessel today): no change.**
  - `EndGateGoalChecker` is instantiated only when listed in the controller_server's `goal_checker_plugins`. Nothing lists it, and ben_project11 and vrx_project11 list only `general_goal_checker`.
  - The two navigator ids default to `""`. Every FollowPath goal gets the `""` the tree passed as a literal before (review `3b484e0` traced every SubTree on the path; the pytest pins it).
  - Observable differences: two declared parameters, `run_tasks.transit_goal_checker_id` and `run_tasks.survey_line_goal_checker_id`, and one INFO line at configure.
  - Stall detection stays off (part 3).
  - This round changes only a test, two READMEs and a comment: no behaviour change.
- **A vessel that configures the end gate:**
  - It lists the checker in `goal_checker_plugins` (for example `["general_goal_checker", "end_gate_goal_checker"]` with `plugin: marine_nav_crabbing_path_follower::EndGateGoalChecker`) and sets both navigator ids, spelled exactly as in that list (`transit_goal_checker_id: general_goal_checker`, `survey_line_goal_checker_id: end_gate_goal_checker`).
  - Survey lines then end when the boat is within `xy_goal_tolerance` (5 m) of the end, or on or past the perpendicular through the end pose within `corridor_half_width` (20 m) of the line's extension. An overshoot completes the line instead of leaving it to the progress checker or (stall on) rule 2.
  - Everything that runs `NavigateThroughWaypoints` (the survey-line lead-in, gotos, a hover's approach) keeps `SimpleGoalChecker`.
  - Preconditions: the goal pose's yaw must point along the line (an identity orientation gives an east-pointing gate, and a westward line is then reached at once), and only straight two-pose lines are safe (an earlier leg of a multi-leg pattern can cross the corridor beyond the gate). The survey line id applies to every survey line the navigator runs, so the vessel's survey lines must all be straight; it cannot be chosen per line.
  - With two checkers loaded, an empty or misspelt id aborts the FollowPath: `UNKNOWN` (100) on a new goal. On a preempting goal, error code 0 after the ERROR and the INFO, and the controller_server keeps following the previous (usually transit) path with no goal handle until that path ends, the loop otherwise ends, or a valid goal preempts it; the boat does not stop at the rejection.
  - No vessel selects it until #122 is decided.

### Proposed issues (none opened; the owner approves each)

1. **Add to the pending parameter-handling (parameter-callback) issue draft**:
   - (a) `EndGateGoalChecker`'s parameter callback (`end_gate_goal_checker.cpp:98-126`): a `SetParametersAtomically` request rejected on its second parameter leaves the first applied, because the callback stores as it walks.
   - (b) An integer value skips the descriptor's 1000 upper bound, at startup (`:88`) and live (`:112`), since rclcpp range-checks only doubles against a `floating_point_range`.
   - (c) `TaskNavigator`: a non-string YAML value for `run_tasks.transit_goal_checker_id` or `run_tasks.survey_line_goal_checker_id` makes `as_string()` throw and fails the navigator's configure (`task_navigator.cpp:52-59`), as the existing string and bool parameters there already do (`:20-29`).

   None matters until a vessel configures the checker or sets the ids.
2. No other new issue. The README's "known gap" lines point at item (b) for both classes.

### Comment for #122 (text only; the owner approves before posting)

> The end-gate goal checker from the 2026-10-22 field work is now on `jazzy` (part 4 of #117) as one answer to "who decides a line is finished": `marine_nav_crabbing_path_follower::EndGateGoalChecker` accepts a survey line as finished when the boat is within a radius of the end or has crossed the perpendicular through the end pose inside a corridor around the line, so an overshoot completes the line. It stays off unless configured: a controller_server must list it in `goal_checker_plugins` and the navigator must set `run_tasks.survey_line_goal_checker_id` (and `transit_goal_checker_id`); no vessel does. It assumes the end pose's yaw points along the line and suits straight two-pose lines only; since the survey line id applies to every survey line the navigator runs, that means a vessel whose survey lines are all straight. Whether to select it, and how it fits with stall detection (also off), is left to this issue.

### For the owner

- Nothing differed from the host's decisions. The must-fix used an explicit declare rather than `automatically_declare_parameters_from_overrides`, the smaller change (reason under Actions).
- New commits only; no rebase or amend this round.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-02 15:24 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-117 at `af9a1b1`
**Base**: origin/jazzy (`56898c6`)
**Depth**: Standard (reason: whole diff 17 files, +1616/-91, new Nav2 plugin and navigator parameters; fix-round rule keeps the whole-diff tier)
**Must-fix**: 1 | **Suggestions**: 3
**Round**: 2 | **Ship**: recommended — round 2: 1 mechanical must-fix (prev 1), not rising; fix and ship rather than another full round

Round 2 of part 4: the four fix commits (`7530265`, `e15519f`, `9766fe6`, `518aa34`) against round 1 (`b0a5fc8`), checked against Nav2 `origin/jazzy` (`c7046550`, `nav2_controller` 1.3.14). Round 1's settled items not re-reviewed.

- **Round 1 must-fix: done.** The test declares `default_task_navigator_bt_xml` on a fresh node before `on_configure`; nothing else declares it first. Jazzy `BehaviorTreeNavigator::on_configure` calls `getDefaultBTFilepath` before constructing the `BtActionServer` (`behavior_tree_navigator.hpp:202`), the `BtActionServer` constructor and `on_configure` declare only `bt_loop_duration`, `default_server_timeout`, `default_cancel_timeout`, `action_server_result_timeout`, `always_reload_bt_xml`, `wait_for_service_timeout`, `error_code_names`, `global_frame`, `robot_base_frame`, `transform_tolerance` (`bt_action_server_impl.hpp:58-89,141-146`), and our `getDefaultBTFilepath` declares it only when `!has_parameter` (`task_navigator.cpp:106`). No `ParameterAlreadyDeclaredException`; the tree is read only in `on_activate` (`bt_action_server_impl.hpp:202`). `ament_uncrustify` clean; cpplint only the known copyright case.
- **Taken suggestions: done**, and the new README statements check out against `controller_server.cpp` (ERROR `:405-408`, INFO `:744`, `terminate_current()` default result = 0, `updateGlobalPath` returns before `setPlannerPath` `:767`), `simple_action_server.hpp` (`:458-461`, `:519-520`, `:579-595`, `:205`), `end_gate.hpp:52-57`, and `run_tasks.xml` (`:32-34`, `:63`, `:108`, `:188`, `:312`, `:362`, `:446`, `:493`, `:519`, `:580`, `:585`), except the must-fix below.
- **Jazzy list: complete, real names.** The 11 `test_end_gate` names, the 3 `TaskNavigatorParamsTest` names and the 5 pytest cases exist; the log lines in items 3, 6 and 7 match the code (`task_navigator.cpp:117`, `:71` (item 6 quotes a prefix), `end_gate_goal_checker.cpp:129`); `test_gain_schedule`, `test_turn_speed_factor`, `test_curvature_speed_factor` are covered by item 5.
- **Cross-model**: Codex failed (usage limit, "try again at 7:26 PM"). Gemini completed: its findings are the settled parameter-callback and integer-bound items, teardown and both-zero points on code outside this round's commits, and a pytest robustness point; none bears on the fix commits.

### Findings
- [x] (must-fix) "usually the transit's" is not supported: in the normal flow the transit `FollowPath` is the last child of its `PipelineSequence` (`run_tasks.xml:150-196`), so it has succeeded (the controller_server has ended that goal) before `SurveyLine` sends its goal, and a BT halt cancels a running goal first (Nav2 Jazzy `bt_action_node.hpp:313-317`); the survey goal is then a new goal (`UNKNOWN`, 100), not a preempt. Drop "usually the transit's" and "the survey FollowPath usually preempts the transit's" (say "the previous goal's path", whichever FollowPath sent it) — `marine_nav_bt_task_navigator/README.md:46`, `marine_nav_crabbing_path_follower/README.md:239,244`
- [x] (suggestion) Safety omission: in the no-handle state a cancel cannot stop the boat (`is_cancel_requested` returns false with no current handle, `simple_action_server.hpp:458-461`; the aborted goals cannot be canceled), so `CancelFollowPath`, including `CancelAllNavigation`'s hard stop, does not stop it; say so where the READMEs list what ends that state — `marine_nav_crabbing_path_follower/README.md:245-247`, `marine_nav_bt_task_navigator/README.md:46-48`
- [x] (suggestion) "on a line heading west … inside the corridor" holds only for a line close to due west (start within `corridor_half_width` of the east-west line through the goal, `end_gate.hpp:56`); a long west-north-west line starts outside the corridor — `marine_nav_crabbing_path_follower/README.md:194-196`
- [x] (suggestion) "keeps following the previous goal's path" assumes the controller is unchanged: `updateGlobalPath` switches `current_controller_` to the new goal's controller before the goal-checker check (`controller_server.cpp:730-731`); true while both FollowPaths use the same `{selected_controller}` — `marine_nav_crabbing_path_follower/README.md:242-244`, `marine_nav_bt_task_navigator/README.md:45-46`

## Implementation
**Status**: complete
**When**: 2026-12-02 15:31 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-117 at `23291a4`
**Addressed**: Local Review (Pre-Push) at `af9a1b1` (2026-12-02 15:24 -05:00)
**Commits**: `fb40da3`, `1f44c84`, `724dc62`, `a800dd7`, `c5d5aa2`, `e69c4ee`, `23291a4`

Part 4 of #117, round 2 fixes. Host decisions applied as given: the must-fix fixed and all three suggestions taken, README text only, one fix per README per commit (seven commits). Gemini's three points on code outside this round verified and not fixed; the real ones are under Proposed issues. No rebase or amend; the merge commit `108a47f` and its field parent are unchanged.

### Actions
- [x] (must-fix) "usually the transit's" dropped. Both READMEs now say the survey line's goal is normally a new goal, aborted with `UNKNOWN` (100): the transit FollowPath is the last child of its `PipelineSequence` (`run_tasks.xml:150-196`), so its goal has succeeded before `SurveyLine` sends one, and a FollowPath the tree halts cancels its goal first (Nav2 `origin/jazzy` `bt_action_node.hpp:313-317`). The preempt path is described as the exception (a goal reaching the controller_server while another FollowPath goal still runs), and the path kept is "the previous goal's path, whichever FollowPath sent it". — follower `fb40da3` (`README.md:241-251`), navigator `1f44c84` (`README.md:41-46`)
- [x] (suggestion) No-goal-handle state: a cancel cannot stop the boat. Verified on Nav2 `origin/jazzy` (`c7046550`): `is_cancel_requested` returns false when `current_handle_` is null (`nav2_util/simple_action_server.hpp:458-461`), and that is the control loop's only cancel path (`controller_server.cpp:512-516`, which would `publishZeroVelocity`); the aborted goals are terminal and no longer cancelable. So `CancelFollowPath`, including `CancelAllNavigation`'s operator hard stop (`run_tasks.xml:4-16`, used by GotoPose), does not stop the boat. Both READMEs say so where they list what ends that state. `724dc62` also rewraps the follower paragraph `fb40da3` had left with one long line (no wording change there). — follower `724dc62` (`README.md:260-264`), navigator `a800dd7` (`README.md:53-56`)
- [x] (suggestion) Identity orientation on a westward line: with an east-pointing gate a pose counts as past it when the boat is east of the end and within `corridor_half_width` of the east-west line through it (`end_gate.hpp:54-56`). The README now says any westward line ends early: at once on a line close to due west (start within `corridor_half_width` north or south of the end), otherwise once the boat comes within that distance of the east-west line through the end, short of the end. — `c5d5aa2` (`README.md:193-200`)
- [x] (suggestion) "keeps following the previous path" now carries its condition: both goals name the same controller, as both FollowPaths do (`{selected_controller}`, unless the `controller_selector` topic changed it in between), because `updateGlobalPath` switches `current_controller_` before the goal checker check (`controller_server.cpp:730-731`); a goal naming another controller leaves that controller driving on whatever path it last received (follower README). — follower `e69c4ee` (`README.md:253-257`), navigator `23291a4` (`README.md:49-51`)

### Gemini's points outside this round (verified, not fixed, host decision)
- **End-gate destructor does not unregister the parameter callback: real, narrow.** `~EndGateGoalChecker() = default` (`end_gate_goal_checker.hpp:42`) just drops `params_cb_handle_`. rclcpp keeps on-set callbacks as weak pointers, so the callback is not left registered after destruction; but a parameter set running on another thread at that moment has already locked the handle and would call into the destroyed checker (the lambda captures `this`, `end_gate_goal_checker.cpp:98-99`). An explicit `remove_on_set_parameters_callback` in the destructor takes the node's parameter mutex and so waits for an in-flight call. In the controller_server, cleanup and parameter services share the node's default callback group, so this needs a set from outside that executor; Nav2's own `SimpleGoalChecker` has the same pattern. Added to proposed issue 1 as (d).
- **Both parameters at 0 means a line never counts as reached: real.** `xy_goal_tolerance` 0 disables the radius and `corridor_half_width` 0 disables the gate (`end_gate.hpp:42-50`), so `evaluateEndGate` always returns `kNotReached`; nothing warns or rejects it at startup or live (`end_gate_goal_checker.cpp:66-126`). The survey line then runs until the progress checker trips, and after `SurveyLineFollowRecovery`'s three retries the line is recorded failed. Added to proposed issue 1 as (e).
- **Gap in the pytest's key check: real, minor.** `test_no_node_writes_either_key` catches a `{key}` port reference and a Script assignment, but not a node that names the key bare, such as BT.CPP's `SetBlackboard output_key="transit_goal_checker_id"`, which would overwrite the seeded id. No such node exists in `run_tasks.xml` today. The other gap one might read into the seeding check (it pairs variable and parameter names by presence only) is covered by the gtest `BothIdsReachTheBlackboard`, which sets distinct values per id and checks each blackboard key. Proposed as issue 2.

### Commits (for the pull request body)

| Commit | What |
|---|---|
| `108a47f` | Merge of field `570a3c1` (with `cd87de8`, `c47995e`) from `git@gitcloud:field/unh_marine_navigation.git` branch `jazzy`. `--no-ff`, no conflicts (git auto-merged the follower's `CMakeLists.txt`, which now lists both `stall_monitor.cpp` and `end_gate_goal_checker.cpp` and both tests) |
| `8daa96e` | docs(crabbing_path_follower): README matches the merged code and Nav2 Jazzy |
| `b21509c` | docs(bt_task_navigator): README matches the merged code and Nav2 Jazzy |
| `c1869ed` | docs(avoidance_controller): the stall pause applies only with stall.enabled |
| `4514975` | test(bt_task_navigator): the goal checker ids reach both FollowPath nodes (pytest) |
| `ee85ac2` | test(bt_task_navigator): configure puts the goal checker ids on the blackboard (gtest) |
| `7530265` | test(bt_task_navigator): declare the BT XML parameter so configure skips the ament index |
| `e15519f` | docs(crabbing_path_follower): end gate README covers the preempt path and the navigator-wide id |
| `9766fe6` | docs(bt_task_navigator): README covers the preempt path and what each goal checker id selects |
| `518aa34` | docs(bt_task_navigator): the transit goal checker id also covers a hover's approach (comment only) |
| `fb40da3` | docs(crabbing_path_follower): a survey line's goal is normally new, not a preempt |
| `1f44c84` | docs(bt_task_navigator): a survey line's goal is normally new, not a preempt |
| `724dc62` | docs(crabbing_path_follower): a cancel cannot stop the boat in the no-goal-handle state |
| `a800dd7` | docs(bt_task_navigator): a cancel cannot stop the boat in the no-goal-handle state |
| `c5d5aa2` | docs(crabbing_path_follower): an identity orientation ends a westward line at once only near due west |
| `e69c4ee` | docs(crabbing_path_follower): the previous path is kept only while the controller is unchanged |
| `23291a4` | docs(bt_task_navigator): the previous path is kept only while the controller is unchanged |

Merge guards (unchanged): `HEAD^1` of `108a47f` = `5d7b620`, `HEAD^2` = `570a3c16f8ef269975b7678bf78801b0a8b5094c`; `cd87de8` and `c47995e` are ancestors; no conflict markers.

### Checked here (Rolling-only machine; Nav2 does not build)

- This round changes README text only. Every new statement checked against Nav2 `origin/jazzy` (`c7046550`) in `/home/roland/project11/rolling/underlay/src/navigation2` (`simple_action_server.hpp:452-468`, `controller_server.cpp:503-516,724-769`, `bt_action_node.hpp:313-317`) and against this branch (`run_tasks.xml:1-30,133-196,404-450`, `end_gate.hpp:40-58`).
- `git diff --check` on each new commit: clean. No pre-commit hook is installed in this clone, so the commits ran none. No suite touches the READMEs; none run this round.
- Earlier rounds' checks stand (unchanged code): the six `EndGate.*` cases and the four stand-alone tests built with g++ and passed; the pytest 5 passed; `ament_flake8`/`ament_pep257` clean.
- **Not compiled** (unchanged from round 1): `end_gate_goal_checker.cpp` and the five `EndGateCheckerTest.*` cases; `task_navigator.cpp`; `test_task_navigator_params.cpp` against real Nav2; both new CMake blocks.

### For the Jazzy agent: build and run (baseline `56898c6`, part 3's merge; lint compared with the baseline, not required clean)

1. Build `marine_nav_crabbing_path_follower` and `marine_nav_bt_task_navigator` (and what they need) with a named job count (`--parallel-workers 4`). Report any new warning against the baseline.
2. `test_end_gate`: all 11 cases pass: 6 `EndGate.*` and 5 `EndGateCheckerTest.*` (`DefaultsAndGoalYawGiveTheGate`, `DegenerateGoalOrientationLeavesOnlyTheRadius`, `IntegerYamlValuesAreAccepted`, `InvalidStartupValueFallsBackToTheDefault`, `LiveUpdatesAreValidated`).
3. `test_run_tasks_goal_checker_ports` (5 pytest cases) and `test_task_navigator_params` pass: `TaskNavigatorParamsTest.UnsetIdsAreEmptyOnTheNodeAndTheBlackboard`, `BothIdsReachTheBlackboard` and `OneIdSetStillConfigures`. The gtest declares `default_task_navigator_bt_xml` itself, so it must pass under `colcon test` without the package's own install prefix on the ament index; its log shows "TaskNavigator: Default BT XML file: unused.xml". If the gtest cannot be built or run, report why and do the bring-up line in item 6 instead.
4. `test_crabbing_control`, `test_stall_monitor`, `test_cursor_scan`, `test_path_geometry`, `test_plan_cursor`, `test_avoidance_control`: pass as at the baseline (nothing in them changed).
5. Whole project test set against the baseline: only lint cases fail. The new `.py` and `.cpp` add only the copyright and cpplint copyright cases the package already fails.
6. Bring-up with ben's configuration (one goal checker, ids unset):
   - the controller_server's one-time WARN "No goal checker was specified … will use only plugin loaded general_goal_checker" appears as before;
   - a FollowPath goal runs;
   - the navigator logs "TaskNavigator: goal checkers: transit '', survey line ''".
7. Plugin load: `marine_nav_crabbing_path_follower::EndGateGoalChecker` loads by name (pluginlib lists it, or a controller_server started with it as a goal checker logs "EndGateGoalChecker <id>: corridor_half_width 20.0 m, xy_goal_tolerance 5.0 m").
8. `grep`: no configuration in the repository sets `goal_checker_plugins`, the two ids or `stall.enabled: true` (test fixtures excepted). `cd87de8`, `c47995e`, `570a3c1` are ancestors of the head.
9. Merge with a merge commit (not squash). Afterwards the three are ancestors of `jazzy`.

### Behaviour

- **A vessel that does not configure the end gate (ben, vrx, every vessel today): no change.**
  - `EndGateGoalChecker` is instantiated only when listed in the controller_server's `goal_checker_plugins`. Nothing lists it, and ben_project11 and vrx_project11 list only `general_goal_checker`.
  - The two navigator ids default to `""`. Every FollowPath goal gets the `""` the tree passed as a literal before (review `3b484e0` traced every SubTree on the path; the pytest pins it).
  - Observable differences: two declared parameters, `run_tasks.transit_goal_checker_id` and `run_tasks.survey_line_goal_checker_id`, and one INFO line at configure.
  - Stall detection stays off (part 3).
  - Rounds 1 and 2 change only a test, two READMEs and a comment: no behaviour change.
- **A vessel that configures the end gate:**
  - It lists the checker in `goal_checker_plugins` (for example `["general_goal_checker", "end_gate_goal_checker"]` with `plugin: marine_nav_crabbing_path_follower::EndGateGoalChecker`) and sets both navigator ids, spelled exactly as in that list (`transit_goal_checker_id: general_goal_checker`, `survey_line_goal_checker_id: end_gate_goal_checker`).
  - Survey lines then end when the boat is within `xy_goal_tolerance` (5 m) of the end, or on or past the perpendicular through the end pose within `corridor_half_width` (20 m) of the line's extension. An overshoot completes the line instead of leaving it to the progress checker or (stall on) rule 2.
  - Everything that runs `NavigateThroughWaypoints` (the survey-line lead-in, gotos, a hover's approach) keeps `SimpleGoalChecker`.
  - Preconditions: the goal pose's yaw must point along the line. An identity orientation gives an east-pointing gate, and any westward line then ends early: at once if it runs close to due west, otherwise short of its end. Only straight two-pose lines are safe (an earlier leg of a multi-leg pattern can cross the corridor beyond the gate). The survey line id applies to every survey line the navigator runs, so the vessel's survey lines must all be straight; it cannot be chosen per line. Setting both checker parameters to 0 makes a line never count as reached (proposed issue 1 (e)).
  - With two checkers loaded, an empty or misspelt id aborts the FollowPath. Normally the survey line's goal is a new goal (the transit's has already succeeded), aborted with `UNKNOWN` (100). The exception is a goal that preempts a running one: error code 0 after the ERROR and the INFO, and the controller_server keeps following the previous goal's path, whichever FollowPath sent it (while both name the same controller), with no goal handle until that path ends, the loop otherwise ends, or a valid goal preempts it; the boat does not stop at the rejection.
  - **In that no-goal-handle state a cancel cannot stop the boat**: the controller_server's cancel check answers no without a goal handle (Nav2 Jazzy `simple_action_server.hpp:458-461`), so `CancelFollowPath`, including the operator hard stop in `CancelAllNavigation`, does nothing. Only the path's end, the loop ending otherwise (the progress checker, for example) or a valid goal ends it. Both READMEs say so.
  - No vessel selects it until #122 is decided.

### Proposed issues (none opened; the owner approves each)

1. **Add to the pending parameter-handling (parameter-callback) issue draft**:
   - (a) `EndGateGoalChecker`'s parameter callback (`end_gate_goal_checker.cpp:98-126`): a `SetParametersAtomically` request rejected on its second parameter leaves the first applied, because the callback stores as it walks.
   - (b) An integer value skips the descriptor's 1000 upper bound, at startup (`:88`) and live (`:112`), since rclcpp range-checks only doubles against a `floating_point_range`.
   - (c) `TaskNavigator`: a non-string YAML value for `run_tasks.transit_goal_checker_id` or `run_tasks.survey_line_goal_checker_id` makes `as_string()` throw and fails the navigator's configure (`task_navigator.cpp:52-59`), as the existing string and bool parameters there already do (`:20-29`).
   - (d) `EndGateGoalChecker`'s destructor (`end_gate_goal_checker.hpp:42`, `= default`) does not call `remove_on_set_parameters_callback`; the weak registration lapses, but a parameter set in flight on another thread during cleanup can call the `this`-capturing callback on a destroyed checker. Same pattern as Nav2's `SimpleGoalChecker`; reachable only with a set from outside the controller_server's executor.
   - (e) `EndGateGoalChecker` accepts `corridor_half_width` and `xy_goal_tolerance` both 0 (at startup and live) with no warning, and then never reports a line reached (`end_gate.hpp:42-50`): reject the pair or at least warn.

   None matters until a vessel configures the checker or sets the ids.
2. **pytest: catch a bare-key write of either goal checker id.** `test_no_node_writes_either_key` (`test_run_tasks_goal_checker_ports.py`) misses a node that names the key without braces, such as `SetBlackboard output_key="transit_goal_checker_id"`. Small; no such node exists today.
3. No other new issue. The README's "known gap" lines point at item 1 (b) for both classes.

### Comment for #122 (text only; the owner approves before posting)

> The end-gate goal checker from the 2026-10-22 field work is now on `jazzy` (part 4 of #117) as one answer to "who decides a line is finished": `marine_nav_crabbing_path_follower::EndGateGoalChecker` accepts a survey line as finished when the boat is within a radius of the end or has crossed the perpendicular through the end pose inside a corridor around the line, so an overshoot completes the line. It stays off unless configured: a controller_server must list it in `goal_checker_plugins` and the navigator must set `run_tasks.survey_line_goal_checker_id` (and `transit_goal_checker_id`); no vessel does. It assumes the end pose's yaw points along the line and suits straight two-pose lines only; since the survey line id applies to every survey line the navigator runs, that means a vessel whose survey lines are all straight. Whether to select it, and how it fits with stall detection (also off), is left to this issue.

### For the owner

- Nothing differed from the host's decisions. One fix per README per commit gave seven commits; `724dc62` also rewraps the lines `fb40da3` left long in the same paragraph.
- Safety fact made visible: with two goal checkers and a bad id on a preempting goal, the boat keeps going and a cancel (including `CancelAllNavigation`) does not stop it. No vessel can reach this today (none loads two checkers).
- New commits only; no rebase or amend this round.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-02 15:30 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-117 at `08e2ea5`
**Base**: origin/jazzy
**Depth**: Light (reason: round 3 convergence check per handoff; README text only)
**Must-fix**: 0 | **Suggestions**: 1
**Round**: 3 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Round 3 of part 4: only the seven README commits since round 2 (`fb40da3`, `1f44c84`, `724dc62`, `a800dd7`, `c5d5aa2`, `e69c4ee`, `23291a4`), each statement checked against this branch and Nav2 `origin/jazzy` (`c7046550`). Earlier rounds not re-reviewed.

- **Round 2 must-fix: done.** The survey line's goal is normally new: the transit `FollowPath` is the last child of `NavigateWithReplanning` (`run_tasks.xml:150-195`), `TransitAndSurveyLine` runs `SurveyLine` only after it (`run_tasks.xml:569-589`), and a halted `BtActionNode` cancels and waits for the result (`bt_action_node.hpp:313-332`). New-goal path: `computeControl` throws on the id (`controller_server.cpp:469-474`, ERROR `:405-408`).
- **Cancel in the no-handle state: correct.** `is_cancel_requested` returns false with no current handle (`simple_action_server.hpp:458-461`), the loop's only cancel path (`controller_server.cpp:512-521`); `handle_cancel` rejects inactive handles (`simple_action_server.hpp:174-178`); `CancelAllNavigation` holds `CancelFollowPath` (`run_tasks.xml:4-16`).
- **Controller condition: correct.** `updateGlobalPath` sets `current_controller_` before the goal checker check and returns before `setPlannerPath` (`controller_server.cpp:730-767`); both FollowPaths take `{selected_controller}` from `ControllerSelector` (`run_tasks.xml:151-153,188,414-416,446`).
- **Identity orientation on a westward line: correct** (`end_gate.hpp:52-57`: gate yaw 0 gives along = dx, cross = dy); see the suggestion for what it leaves out.
- New lines over 80 columns (`marine_nav_bt_task_navigator/README.md:52`, `marine_nav_crabbing_path_follower/README.md:258`): wrap only, below the suggestion threshold. No static analysis profile for `.md`.
- **Cross-model**: skipped (round-3 convergence check, per handoff; README text only, Codex out of quota).

### Findings
- [ ] (suggestion) Identity orientation also ends north-south lines early: with yaw 0, a due-north or due-south line (common survey layout) counts as reached up to `corridor_half_width` short of the end whenever the boat is at or east of the line, and near-N/S lines likewise once the cross-track error puts it east of the end; the text implies only westward lines are affected, and "longer west-north-west or west-south-west" means start offset more than `corridor_half_width`, any heading up to north (`end_gate.hpp:54-56`) — `marine_nav_crabbing_path_follower/README.md:194-201`

## Checkpoint
**Status**: complete
**When**: 2026-12-02 15:31 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (round 3 approved with no must-fix)
**After**: publish
**Decision**: publish

Round 3 (`a0a05da`, README text only) approved. Its one suggestion (an identity orientation also ends north-south lines early, not only westward ones) and two over-long README lines are listed in the pull request for the Jazzy agent, not fixed here. After the push the branch is handed to the agent on the owner's Jazzy machine; this host does not push to it again.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:05 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Recorded after the fact (run-issue step 13, a merge made with no `merge` answer on the timeline): the owner merged PR #125 (part 4 of 5) into jazzy on 2026-12-03 at 20:23 UTC, merge commit 991cfe4, after the Jazzy build and test on deadpool. His words at that merge are not on this timeline. This entry draws the part boundary so part 5's reviews do not count with part 4's.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:05 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (post-merge plan checkpoint: plan.md's Approach, Steps and Files sections describe part 4 only; part 5 is named in Parts but has no reviewed approach, so proceed is not offered)
**After**: plan
**Decision**: revise

PR #125 (part 4) merged; the issue stays open because part 5 is still to come (plan.md Parts, item 5: field commits c90b552, 6a7a5c9, 32d6aff, steering back to the final pose past the end; past_end_speed_factor defaulting to 0 in a follow-up commit by part 3's rule; expected README conflict with part 4's corrections). The owner asked for part 5 on 2026-12-04 ("Can you orchestrate P1 while doing the garmin work?"). Plan-task writes part 5's approach; review-plan follows. Open from part 4's last review round, for part 5's README commit if it touches the same text: the identity-orientation note should also cover north-south lines (crabbing_path_follower README ~194-201), and two README lines exceed 80 columns.

## Plan Authored
**Status**: complete
**When**: 2026-12-04 09:07 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-117/plan.md` at `d3c2531`

Part 5: merge field `32d6aff` (with `c90b552`, `6a7a5c9`; 3 commits, 11 files, +1457/-42) with `--no-ff` under the guards of parts 3 and 4. The field remote was added here as `field` (`git@gitcloud:field/unh_marine_navigation.git`), reachable, tip `32d6aff`. Trial merge against `1649876`: one conflicted file, the follower README, four hunks (End of the path, What a boat sees, the end gate's "not done" paragraph, Tests); resolved keeping part 4's corrections and adding the field's past-end text. Steering back changes what a boat commands past the end (zero before), so by part 3's rule a follow-up commit defaults `past_end_speed_factor` to 0 (`kTunables` and the header's atomic; `pastEndCommand` returns the untouched zero twist at 0), with the field tests that assumed 0.5 setting it explicitly (part 4 plan review finding 8) and a test that pins the zero default; field values 0.5 and 0.25 documented as the way to turn it on. README follow-ups from part 4 ride in: the identity-orientation note also covers north-south lines, two lines over 80 columns re-wrapped. This machine is Jazzy with Nav2, so the plan builds and runs the follower, decorator and navigator tests here (job counts named) and compares with the baseline `991cfe4`.

## Plan Review
**Status**: complete
**When**: 2026-12-04 09:10 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work

**Issue**: #117 — Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo
**Plan**: `.agent/work-plans/issue-117/plan.md` at `d3c2531` (part 5 of 5)
**Branch**: `feature/issue-117`
**Serves**: none (the project keeps no goals or design document).

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One PR: merge of 3 field commits, a default-off code commit, a README commit. |
| Issue alignment | Good | Part 5 is the field tail `570a3c1..32d6aff` (verified: linear, 3 commits, tip `32d6aff`, `570a3c1` the merge base). Serves: "none (the project keeps no goals or design document)". |
| File targeting | Needs work | The merge conflicts in three files, not one (finding 1); `marine_nav_avoidance_controller/README.md` is not in the default-off README commit (finding 6). |
| Consequences | Needs work | HEAD's stall-off gating of `cycle_distance_to_go_` (d26288b) breaks the field's `test_past_end` harness, unplanned (finding 2). |
| Principle alignment | Good | Default-off rule and the default-is-zero test follow part 3's precedent; README checks against code planned. |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Good | Parameters declared with descriptors, live via the existing callback; no topic or QoS change. |

### Findings

1. **[File targeting] Must-fix: the trial merge has three conflicted files, not one.** `git merge-tree --write-tree HEAD 32d6aff` (same at `1649876`) reports conflicts in `marine_nav_crabbing_path_follower/README.md` (the four hunks the plan names), `src/crabbing_path_follower.cpp` and `test/test_crabbing_control.cpp`.
   - `.cpp`: the `scan.done` branch. HEAD has part 3/4's past-end log (`last_past_end_log_s_`, once per 10 s per instance, "commanding zero until the goal checker, a re-plan or (with stall.enabled) the stall monitor ends the goal") then `return cmd_vel;`. The field has `return pastEndCommand(...)` plus the `past_end_active_` "back alongside" log. The plan must say how this is resolved: which past-end log survives at factor 0 (HEAD's per-instance timer was a deliberate fix for `RCLCPP_INFO_THROTTLE`'s per-call-site state, which the field's two new logs use again), and whether `last_past_end_log_s_` is removed. The plan's "remaining differences at the default" (one INFO line) also has to be restated: the field adds a second INFO line ("back alongside segment ... following the path") that fires at factor 0 as well.
   - test: HEAD split the fixtures into `FollowerDoneTest` (stall off) and `FollowerStallTest : FollowerDoneTest` (stall on) and moved the drifting-back tests to `FollowerDoneTest`; the field keeps them under `FollowerStallTest` and expects the 0.25 floor. The conflict is at `DriftingBackAlongsideTheLineReEngages` (HEAD's `StallIsOffByDefaultAndNeverThrows` / `EnablingStallLiveMakesItThrow` sit in the same hunk and must be kept). `DriftingBackOnAMultiSegment...` auto-merged into `FollowerDoneTest` with the field's 0.25 body. Step 3 names these as `FollowerStallTest` cases; at HEAD they are `FollowerDoneTest`.
2. **[Consequences] Must-fix: `test_past_end` stops testing what the field meant once merged.** Its harness feeds its own sim-time `StallMonitor` from `follower_.distanceToGoThisCycle()` (`cycle_distance_to_go_`) with `FollowPath.stall.enabled` false in both profiles. On HEAD, d26288b computes `cycle_distance_to_go_` only when `stall_on`, otherwise it is NaN every cycle. Effects: the four closed-loop "converges, no verdict" tests (`EXPECT_LT(r.verdict_time_s, 0.0)`, lines ~579-630) pass vacuously, because a NaN distance never sets a rule-1 reference (`stall_monitor.cpp:83,144`); `AnOrbitAroundTheEndTripsStallRule1` and `ClosedLoopNotConvergingTripsStallRule1` fail (no verdict); the `distanceToGoThisCycle()` checks at ~455, 661, 717 and 723 fail. The plan needs a step for this. Fix directions, for the owner: turn `stall.enabled` on in the profiles (the follower's own wall-clock monitor then runs alongside); compute the distance to go in the test from `distanceToGo(...)` and the cursor; or expose the value some other way. Step 6's "run as the field wrote them, to see the field's claims hold" should expect these failures and not read them as the field being wrong.
3. **[Principle alignment] Confirmed: factor 0 reproduces the zero command.** In `pastEndCommand`, `!(speed_factor > 0.0)` returns the `cmd_vel` it was handed (header set, twist untouched) before any twist field is written or visualization is published. `pastEndSteering` is pure, and the validation keeps the factor finite. The only side effects are `past_end_active_` and the logs (finding 1). This holds only if the `.cpp` conflict is resolved to the field's `return pastEndCommand(...)` path, or to an equivalent.
4. **[Principle alignment] Suggestion: extend the existing test.** HEAD's `FollowerDoneTest.StallIsOffByDefaultAndNeverThrows` already asserts an exact zero twist past the end with stall off and the default factor. Adding `EXPECT_DOUBLE_EQ(past_end_speed_factor default, 0.0)` there gives the default-off guarantee test that fails at 0.5, so a near-duplicate new test is not needed.
5. **[Verification] Suggestion: make step 6 concrete.**
   - Build: `cd /home/roland/project11/worktrees/issue-project11-rolker-unh_marine_navigation-117 && MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to marine_nav_crabbing_path_follower marine_nav_avoidance_controller marine_nav_bt_task_navigator`.
   - Test: `./test.sh --packages-select <the three> --parallel-workers 2` (optionally with `--ctest-args -R <test>`).
   - Watch out: `test.sh` runs an uncounted `colcon build` when `core_ws/install` is missing, so always build with `build.sh` first.
   - Say how the `991cfe4` baseline build and warning count are obtained (for example, build and test at `991cfe4` first and keep the log in the session scratchpad).
6. **[File targeting] Suggestion: restate the decorator test's README text.** Field `6a7a5c9`'s `marine_nav_avoidance_controller/README.md` text says "the follower keeps steering back to the final pose"; after the default-off commit that holds only with the factor set in the test. Add that README to step 4.
7. **[Consequences] Suggestion: two more README claims to check.** The merged follower README keeps the field's "Rule 2 normally does not fire past the end any more" and "ended by stall rule 1" in the new section. Both are true only with `stall.enabled` and steering on; step 4's restatement should cover them. Also check the claim that the progress checker never ends an orbit: it holds for an orbit radius above about 0.25 m with ben's 0.5 m `SimpleProgressChecker`, and a sub-0.5 m echoboat circle is close to that.

### Summary

The approach is right: merge the field tip, then switch steering off by default. Factor 0 does give the exact zero command. But the plan's merge picture is wrong: the code and the test file conflict too, and HEAD's stall-off gating silently turns the field's closed-loop stall assertions into no-ops or failures. Both need planned resolutions before implementing.

### Recommended Actions

- [ ] Re-run the trial merge and plan the `.cpp` conflict: which past-end log survives, and the fate of `last_past_end_log_s_`. Restate the default-state differences (two INFO lines).
- [ ] Plan the `test_crabbing_control.cpp` conflict: keep HEAD's `FollowerDoneTest`/`FollowerStallTest` split and its two stall-default tests; set factor 0.5 where 0.25 is expected; fix the fixture names in step 3.
- [ ] Add a step that gives `test_past_end` a real distance to go with HEAD's stall-off gating (owner picks the direction), and note the expected failures in the "as the field wrote them" run.
- [ ] Optional: extend `StallIsOffByDefaultAndNeverThrows` rather than add a new test; concrete build/test/baseline commands; avoidance README in step 4.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:11 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (plan review needs-work with two must-fixes; revise is the host's answer at plan; the test-fix choice is mechanism, decided here and listed for the owner's veto)
**After**: plan
**Decision**: revise

Take in from the Plan Review at b080d79:
- Must-fix 1: the merge conflicts in three files (follower README, src/crabbing_path_follower.cpp past-the-end branch, test/test_crabbing_control.cpp), checked with `git merge-tree --write-tree HEAD 32d6aff`. Resolve the .cpp to the field's `return pastEndCommand(...)` path, keeping HEAD's per-instance log timer (`last_past_end_log_s_`) and moving the field's new "back alongside segment" log onto a per-instance timer too, not RCLCPP_INFO_THROTTLE (whose throttle is shared across instances, what HEAD's timer fixed). State the INFO lines a vessel sees at the default (two, not one). In the test file keep HEAD's FollowerDoneTest/FollowerStallTest split, StallIsOffByDefaultAndNeverThrows and EnablingStallLiveMakesItThrow; place the field's drifting-back cases where HEAD put them, with the factor set explicitly where they expect the 0.25 floor.
- Must-fix 2 (host decision, owner may veto): test_past_end runs its closed-loop cases with `stall.enabled` true in its test profiles, so `distanceToGoThisCycle()` is computed as it was in the field and the "no stall verdict" cases are not vacuous. Undoing it: compute the distance in the test harness instead, one test-file change. Add a guard that fails if `distanceToGoThisCycle()` is NaN in a case that expects a verdict check, so this cannot pass vacuously again.
- Suggestions, take all: extend StallIsOffByDefaultAndNeverThrows with the factor-default check instead of a new test; name packages and job counts in the build and test commands (`MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to marine_nav_crabbing_path_follower marine_nav_avoidance_controller marine_nav_bt_task_navigator`, then `./test.sh --parallel-workers 2 --packages-select ...`, build first) and say how the 991cfe4 baseline build and warning count are obtained; add the avoidance_controller README to the default-off README commit; cover "rule 2 normally does not fire past the end" and "ended by stall rule 1" as true only with stall and steering on.

## Plan Authored
**Status**: complete
**When**: 2026-12-04 09:12 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-117/plan.md` at `6a5afed` (revision of `d3c2531`)

Part 5 plan revised after the plan review (needs-work) and the host checkpoint. Re-checked `git merge-tree --write-tree HEAD 32d6aff`: three conflicted files (follower README, `src/crabbing_path_follower.cpp` past-the-end branch, `test/test_crabbing_control.cpp`). Resolutions: field's `pastEndCommand` path; per-instance log timers for both past-end logs (HEAD's `last_past_end_log_s_` kept, a new one for the "back alongside" log; no `RCLCPP_INFO_THROTTLE`); HEAD's `FollowerDoneTest`/`FollowerStallTest` split kept, drifting-back cases stay in `FollowerDoneTest` with the factor set explicitly. Host decision (owner may veto): `test_past_end` profiles run with `stall.enabled` true plus a NaN guard on `distanceToGoThisCycle()`. Default state shows two INFO lines, not one. All four suggestions taken: default check folded into `StallIsOffByDefaultAndNeverThrows`; named packages, job counts, build before test, `991cfe4` baseline method; avoidance_controller README restated; stall-and-steering-on qualifiers (including the progress-checker orbit claim). Rest of the plan unchanged.

## Plan Review
**Status**: complete
**When**: 2026-12-04 09:14 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #117 — Field import: unh_marine_navigation (2026-10-22), crabbing follower end-of-line work from the Ocean Discovery Day demo
**Plan**: `.agent/work-plans/issue-117/plan.md` at `6a5afed` (part 5, revision of `d3c2531`; second review)
**Branch**: `feature/issue-117`
**Serves**: none (the project keeps no goals or design document).

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Unchanged: one PR, merge plus default-off code commit plus README commit. |
| Issue alignment | Good | All items of the b080d79 review and the 5d1a66f checkpoint are taken in. Serves: "none (the project keeps no goals or design document)". |
| File targeting | Good | Three conflicts named and planned; re-ran `git merge-tree --write-tree HEAD 32d6aff` here: exactly `marine_nav_crabbing_path_follower/README.md`, `src/crabbing_path_follower.cpp`, `test/test_crabbing_control.cpp`, merge base `570a3c1`. Avoidance README now in step 4. |
| Consequences | Good | `test_past_end` stall-on profiles plus NaN guard planned (host decision, owner veto noted, undo path stated). One log-count detail left (finding 1). |
| Principle alignment | Good | Default-off check folded into `StallIsOffByDefaultAndNeverThrows`; concrete build/test commands with job counts; baseline method stated. |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Good | No change from the first review. |

### Findings

1. **[Consequences] Direction for implement: the field adds three `RCLCPP_INFO_THROTTLE` past-end logs, not two.** Besides the conflicted "back alongside segment" log, `pastEndCommand` (auto-merged, outside the conflict) has two latched entry logs on `RCLCPP_INFO_THROTTLE`: the factor-0 one ("past_end_speed_factor is 0, commanding zero") and the steering one. The plan moves only "back alongside" to a per-instance timer, and keeps HEAD's "commanding zero until ..." line in the done branch. At the default that gives a vessel two near-duplicate "past the end, commanding zero" lines on entry plus "back alongside" (three, not the two the plan states), and two call sites still on the shared throttle the checkpoint ruled out. Resolve in the merge commit: one past-end line at factor 0 (HEAD's per-instance 10 s line, or the field's entry line, not both); every remaining past-end log on a per-instance timer; HEAD's "commanding zero" wording only where the command is zero. Restate the README log text and the PR's "INFO lines at the default" to match. (Root of this: the first review said "the field's two new logs"; there are three.) Minor wording: `past_end_active_` is set inside each branch of `pastEndCommand`, not "before the factor test"; the effect the plan draws (back-alongside fires at factor 0) is right.
2. **[Consequences] Direction for implement: the merge commit is not green with HEAD's own stall-off tests.** At the merge commit the factor is still the field's 0.5, so HEAD's `StallIsOffByDefaultAndNeverThrows` (exact zero past the end) and any other HEAD case that expects zero past the end at the default fail until the default-off commit. Step 6's "as the field wrote them" run should expect this, as it now does for `test_past_end`, and not read it as a regression.
3. **[Principle alignment] Direction for implement: update `test_past_end`'s fixture comment.** Lines ~273-274 ("Stall detection is off in the follower (it runs on the wall clock); the tests feed their own StallMonitor with the simulated time") become false with `stall.enabled` true. Say that the follower's own monitor runs on the wall clock and cannot reach its 30 s window in a sim that finishes in well under a second, so only the sim-time monitor gives verdicts. Make the NaN guard per cycle in `simulate()` and the orbit loop (for example, a count of non-finite `distanceToGoThisCycle()` cycles asserted 0), so a single NaN cycle cannot hide.
4. **[Scope] Cosmetic:** step 2's README sub-bullets sit at the same level as "README conflict (four hunks)"; "The PR says so. Say so in the PR." repeats.

### Summary

Every item of the first part-5 review is closed as the 5d1a66f checkpoint directed: the three-file conflict is re-verified and each file has a stated resolution, `test_past_end` runs with `stall.enabled` true plus a NaN guard, and all four suggestions are in. The revision adds nothing wrong except an undercount of the field's past-end logs, inherited from the first review. All remaining items are mechanical and can go to the implement handoff as directions; no third plan round is needed.

### Recommended Actions

- [ ] Implement handoff carries findings 1 to 3 as directions (log dedup and per-instance timers with the INFO-line count restated; expected red at the merge commit; `test_past_end` comment and per-cycle NaN guard).

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:15 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: plan
**Decision**: proceed

Owner's answer: "Proceed (Recommended)" — implement now, with the second plan review's (cfc06f1) three directions in the implement handoff:
- At factor 0 a vessel sees one past-end line; every past-end log (the field's two pastEndCommand entry logs and the "back alongside" log, plus HEAD's line) goes on a per-instance timer, none on RCLCPP_INFO_THROTTLE; "commanding zero" wording only where the command is zero; README log text and the PR's INFO-line count match.
- The merge commit alone fails HEAD's default-zero tests (factor still 0.5 until the default-off commit); expected, not a regression.
- test_past_end: rewrite the fixture comment (~273-274) for stall on (the follower's own monitor runs on the wall clock and cannot reach its 30 s window in the sim); the NaN guard checks every cycle in simulate() and the orbit loop.

## Implementation
**Status**: complete
**When**: 2026-12-04 09:34 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-117 at `f43c087`

Part 5 of #117: field `c90b552`, `6a7a5c9`, `32d6aff` merged (`--no-ff`, field hashes kept), past-end steering switched off by default, READMEs restated. Plan `6a5afed` with the owner's directions from the cfc06f1 review applied.

### Commits

| Commit | What |
|---|---|
| `0acfa33` | Merge of field `32d6aff` (with `c90b552`, `6a7a5c9`). Three conflicts resolved by hand: `src/crabbing_path_follower.cpp`, `test/test_crabbing_control.cpp`, follower `README.md` |
| `a199395` | test(crabbing_path_follower): `test_past_end` runs with `stall.enabled` so its distance to go is real; per-cycle NaN guard; fixture comment rewritten |
| `d0b50b4` | fix(crabbing_path_follower): `past_end_speed_factor` defaults to 0 (kTunables and header); tests that assume steering set 0.5 |
| `f43c087` | docs: past-end steering is off by default; three READMEs match the merged code |

Merge guards: `HEAD^1` of `0acfa33` = `be1d0cf` (the branch head before the merge), `HEAD^2` = `32d6affbf76b452ba419b09c6ddd28e3a95c4d16`; `c90b552`, `6a7a5c9` ancestors; `git grep` finds no conflict markers. No `refs/field-import/*` was created (the `field` remote was already fetched).

### The owner's directions, as done

- **One past-end line at factor 0, every past-end log on a per-instance timer.** The field's two `pastEndCommand` entry logs and HEAD's line are now one call site in `pastEndCommand`, on HEAD's `last_past_end_log_s_` (10 s per follower instance): "past the end of the path (segment cursor, vessel position, distance to the final pose), commanding zero until the goal checker, a re-plan or (with stall.enabled) the stall monitor ends the goal" at factor 0; with steering on, the heading error and "steering back to it at X m/s (path speed Y m/s)". The "back alongside" log has its own `last_back_alongside_log_s_` (5 s per instance). No `RCLCPP_INFO_THROTTLE` left in the package. At the default a vessel past the end sees that one line every 10 s, plus "back alongside" when it drifts back alongside (new with this import). README Logs section says exactly that.
- **Red merge commit.** At `0acfa33` alone (factor still 0.5) `test_crabbing_control` failed 2 of 30: `FollowerDoneTest.StallIsOffByDefaultAndNeverThrows` and `FollowerDoneTest.NonFinitePoseOnTheSentinelLeavesTheCursorThere` (both expect the exact zero past the end). Expected; green from `d0b50b4` on.
- **`test_past_end`.** Both profiles `stall.enabled` true; the fixture comment says the follower's own monitor runs on the node's wall clock and cannot reach its 30 s window or 5 s timeout in a sub-second sim. `simulate()` and the orbit loop count non-finite `distanceToGoThisCycle()` cycles and assert 0. Mutation check: profiles set back to false gave 8 failures (the guard caught the 5 `simulate()` cases and the orbit; 2 single-cycle cases failed on their own distance checks); restored, 18/18.

### Checked here (deadpool, Jazzy with Nav2)

Build: `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to marine_nav_crabbing_path_follower marine_nav_avoidance_controller marine_nav_bt_task_navigator`, then a full `--parallel-workers 2` build of all 9 packages; tests with `./test.sh --parallel-workers 2` (`--packages-select` for the targeted runs, all packages for the full set). Baseline: a throwaway worktree of `991cfe4` built and tested the same way (code at `be1d0cf` is identical to `991cfe4`).

- Warnings: 14 at the baseline, the same 14 at the head (line numbers shifted only); the new test files compile clean.
- Field state (after `a199395`, factor 0.5): `test_past_end` 18/18 passed, `test_wraps_crabbing_follower` 3/3 passed: the field's claims hold (closed loops at 10 m/s and 2 m/s converge, the orbit and the not-converging boat trip rule 1).
- Head (`f43c087`), each with its result line:
  - `test_past_end`: 18 tests, 0 failures
  - `test_crabbing_control`: 30 tests, 0 failures (baseline 28)
  - `test_wraps_crabbing_follower`: 3 tests, 0 failures
  - `test_stall_monitor`: 24, 0 failures
  - `test_end_gate`: 11, 0 failures
  - `test_cursor_scan`: 24, 0 failures
  - `test_path_geometry`: 23, 0 failures
  - `test_plan_cursor`: 10, 0 failures
  - `test_avoidance_control`: 8, 0 failures
  - navigator `test_run_tasks_goal_checker_ports` (pytest): 5, 0 failures; `test_task_navigator_params` (gtest): 3, 0 failures
  - also `test_gain_schedule` 17, `test_turn_speed_factor` 7, `test_curvature_speed_factor` 15, all 0 failures
- Whole project set: baseline "2218 tests, 1 error, 1651 failures, 124 skipped", head "2251 tests, 1 error, 1655 failures, 126 skipped". Every failure at both is a lint case. The 4 new ones are `copyright` and `cpplint legal/copyright` for the two new field test files (`test_past_end.cpp`, `test_wraps_crabbing_follower.cpp`); uncrustify passes on both.
- **Steering off and stall off equal `jazzy`, shown by running both.** A scratch driver (session scratchpad `equiv/driver.cpp`) configures the real follower on a bare lifecycle node with an injected ROS clock and prints every command in hex float, every exception and the cursor. Built against `991cfe4`'s follower and the head's (`ldd` confirmed each loaded its own library). Three runs (defaults; the demo profile; `stall.enabled` with short timeouts): single and three-pose lines, on the path with a cross-track, past the end, sitting far to the side, drifting back, past again, and a same-goal re-issue every cycle. 813 lines, 145 of them stall exceptions, byte-identical. WARN/ERROR logs identical apart from timestamps. INFO differs only as intended: the past-end line now carries the distance to the final pose, and "back alongside segment 0 of 1; following the path" appears where the boat came back.
- Defaults pinned: `StallIsOffByDefaultAndNeverThrows` now asserts the declared `past_end_speed_factor` is 0.0.

### README statements checked against the code (step 5)

Kept: the cos law with the floor `min(min_factor, factor)`, no crab angle, PID not run past the end; 2.5 / 0.52 = 4.8 m; floor above `stall.min_command_speed` for path speeds above 0.2 m/s; 15 controls (default_speed plus 14 kTunables); a startup double above 1 fails at declare (test `AnOutOfRangeStartupValueFailsLoudly`). Corrected, evidence in `f43c087`'s message:
- **The plan's "an integer above 1 is accepted, the same known gap" is false for these two parameters.** The tunables are declared without dynamic typing: integer `0`, `1` or `2` at startup fails configure with "has invalid type ... setting it to {integer} is not allowed" (checked with the driver against the head). The README says an integer fails configure.
- Rule 1 past the end and "rule 2 does not fire past the end" hold only with `stall.enabled` and steering on.
- Steering on with stall off: the progress checker never ends an orbit of radius above 0.25 m (`SimpleProgressChecker` restarts on 0.5 m of displacement; ben 0.5 m / 10 s). The echoboat's floor-speed circle is 0.3-0.45 m (1.0 and 1.5 rad/s yaw limits in echoboat_project11 `nav2_params.240.yaml` / `.160.yaml`), near that limit.
- The owner's two part 4 follow-ups: due north and due south lines also end early with an identity orientation; "longer" means a start more than `corridor_half_width` north or south of the end. Long lines re-wrapped (navigator README and the follower's matching line).

### Behaviour

- **No vessel changes its command.** At the default (`past_end_speed_factor` 0, `stall.enabled` false) the commands past the end and on the path are byte-identical to `jazzy` (above).
- What a vessel can see at the default: two more marine_control controls (13 to 15) and two more declared parameters; past the end, one INFO line per 10 s per instance (now with the distance to the final pose); "back alongside ..." when the boat comes back alongside the line (new).
- To turn steering on: `FollowPath: {past_end_speed_factor: 0.5}` under `controller_server.ros__parameters`, or `ros2 param set /controller_server FollowPath.past_end_speed_factor 0.5`; write it as a float. With steering on and stall off, a boat that keeps moving without closing on the final pose runs until the goal checker or a re-plan ends the goal (README says so).

### Left open

- Proposed (owner approves): comment on #122 listing past-end steering as an option, off unless `past_end_speed_factor` is set (plan's open question).
- Proposed addition to the pending parameter-callback issue draft: the crabbing tunables (all 14, not only the two new ones) are declared without dynamic typing, so an integer YAML value fails configure, while `read_validated` carries integer-to-double coercion that can then never run for them (`crabbing_path_follower.cpp` declare at `declareCrabbingControlParams`, coercion in `read_validated`). Existing behaviour, not changed here.
- The marine_control panel set grows from 13 to 15; a platform that lists controls explicitly is outside this repository (PR body).
- Pre-commit: no hook is installed in this clone, so the commits ran none. The untracked `log/` at the repo root was there before this pass and is not committed.
- Scratch kept in the session scratchpad: baseline and head build/test logs and the equivalence driver source; the baseline worktree and the driver builds were removed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 09:39 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-117 at `c1f6c1d`
**Base**: origin/jazzy
**Depth**: Deep (reason: ~1900 lines over 14 files, vessel-control code in the follower's command path; part 5 only, after the PR 125 checkpoint 5983472)
**Must-fix**: 3 | **Suggestions**: 6
**Round**: 1 | **Ship**: continue — round 1: 3 must-fix; first round always re-reviews after fixes

Checked and holding: the merge 0acfa33's three conflict resolutions (remerge-diff read; part 4 corrections kept, one past-end line on last_past_end_log_s_, back-alongside on its own 5 s member timer, no RCLCPP_*_THROTTLE left on any past-end line); the equivalence driver's base and head outputs are byte-identical (813 lines, 145 exceptions, `cmp` re-run in this review); the default path touches no PID, slew, cursor or visualization state; test_past_end's NaN guard makes "no verdict" cases non-vacuous; plan steps 1-5 followed, no drift.

### Findings
- [x] (must-fix) Default path reads the last two poses' stamps into rclcpp::Time before the factor check; rclcpp throws on a negative sec, so a boat past the end of such a plan now aborts FollowPath where jazzy returned zero (breaks the byte-identical claim in that case; mechanical: test the factor before the path_speed block) — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1569-1578`
- [x] (must-fix) A startup `past_end_speed_factor_range` with a floor above 0 (e.g. [0.1, 0.8]) is accepted and the 0.0 default is clamped up to it, so steering turns on without the factor being set and cannot be switched off live; README says the override "may narrow it". Fix direction is an owner call (reject a floor above 0 for this tunable, or keep it and document) — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:198-205,229`
- [x] (must-fix) README end-gate note: "up to corridor_half_width short of the end" holds only for due north/south lines; on a WNW/WSW line with a start more than corridor_half_width off the end's east-west line the boat is reached corridor_half_width/|sin(heading)| along the line short of the end, i.e. at least, not up to, corridor_half_width (evaluateEndGate: along >= 0 and |cross| <= hw) — `marine_nav_crabbing_path_follower/README.md` (identity-orientation bullet)
- [x] (suggestion) The parameter callback stores past_end_* into the atomics before ROS commits the set; an atomic set of factor 0.5 plus min 0.0 is rejected but leaves the factor live at 0.5. Same class as part 3's deferred Codex items: add the two new parameters to the parameter-callback issue draft — `crabbing_path_follower.cpp:560-582` (deferred: parked by the host for the owner: parameter-handling draft / #122 design input)
- [x] (suggestion) With steering on, a stamped last segment's speed overrides the speed limit and avoid_speed (same rule as on the path), and a zero-length stamped last segment gives 0 m/s (rule 2 then fires); worth stating before anyone turns it on — `crabbing_path_follower.cpp:1565-1576`
- [x] (suggestion) For #122, with steering on: under the avoidance decorator the return to the final pose is not covered by the decorator's corridor sampling (test_wraps_crabbing_follower scripts zero offsets), and the law ignores the final yaw, so with a yaw-checking goal checker a boat on the end point is driven past it at the floor speed — `crabbing_path_follower.cpp:1620-1630`, `path_geometry.hpp:646-656` (deferred: parked by the host for the owner: parameter-handling draft / #122 design input)
- [x] (suggestion) The field's new PastEndFactorRangeCeilingClampedToDefault keeps a pointer from findItem into the temporary returned by build_control_set() (dangling, UB); the pattern is already in jazzy 5 times, so fix all or note it — `marine_nav_crabbing_path_follower/test/test_crabbing_control.cpp:213`
- [x] (suggestion) The two DriftingBack re-engagement tests now run at factor 0.5, so no unit test covers drifting back alongside at the default zero command (only the scratch driver did); one case at the default would pin it — `test_crabbing_control.cpp` (DriftingBack* tests)
- [x] (suggestion) pastEndCommand returns without the isFiniteTwist last-line check the path branch has; no non-finite path found today, cheap insurance — `crabbing_path_follower.cpp:1650`

## Implementation
**Status**: complete
**When**: 2026-12-04 09:45 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-117 at `751a757`
**Addressed**: Local Review (Pre-Push) at `c1f6c1d` (2026-12-04 09:39 -05:00)
**Commits**: d340ec7, dcf02b6, 032f47d, 2f7667a, 6c66832, 38e460f, bf2a431, 751a757 (deferrals)

### Actions
- [x] (must-fix) Stamps read before the factor check: `pastEndCommand` now computes the path speed after the switched-off branch returns, so no `rclcpp::Time` conversion happens at the default; new test `PastEndFollowerTest.NegativeStampsAtTheDefaultFactorGiveTheZeroCommand` (plan stamps sec -20/-10, default factor: zero twist, no throw) — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp` (pastEndCommand), `test/test_past_end.cpp` (d340ec7)
- [x] (must-fix) Range floor above 0: a startup `past_end_speed_factor_range` with a floor above 0 now falls back to the default [0, 1] with an RCLCPP_ERROR naming the floor (host decision, owner may veto); the override may still narrow the ceiling. Test `CrabbingControlTest.PastEndFactorRangeMayNarrowTheCeilingButNotRaiseTheFloor` ([0.1, 0.8] gives [0, 1], factor 0, settable to 0; [0, 0.8] honoured). README parameters paragraph says the floor must stay 0 — `crabbing_path_follower.cpp` (declareCrabbingControlParams), `test/test_crabbing_control.cpp`, `README.md` (dcf02b6)
- [x] (must-fix) README end-gate identity-orientation bullet: "at least `corridor_half_width` short of the end: `corridor_half_width / |sin(heading)|` along the line in general, exactly `corridor_half_width` on a due north or due south line"; checked against `evaluateEndGate` (along >= 0, |cross| <= hw; a boat s short on a line heading h has |cross| = s|sin h|) — `marine_nav_crabbing_path_follower/README.md` (032f47d)
- [x] (suggestion) Parameter callback stores before ROS commits — `crabbing_path_follower.cpp:560-582` (deferred: parked by the host for the owner: parameter-handling draft / #122 design input)
- [x] (suggestion) README: with steering on, a stamped last segment's speed overrides the speed limit and `avoid_speed` by the path's rule, and a zero-length stamped last segment gives 0 m/s — `README.md` (Steering section) (2f7667a)
- [x] (suggestion) Decorator corridor sampling not covering the turn back; law ignores the final yaw — `crabbing_path_follower.cpp:1620-1630`, `path_geometry.hpp:646-656` (deferred: parked by the host for the owner: parameter-handling draft / #122 design input)
- [x] (suggestion) Dangling `findItem` pointer: fixed in the new `PastEndFactorRangeCeilingClampedToDefault` only (ControlSet kept as a local) — `test/test_crabbing_control.cpp` (6c66832); the five pre-existing tests with the same pattern (deferred: parked by the host for the owner: parameter-handling draft / #122 design input)
- [x] (suggestion) Drifting back alongside at the DEFAULT factor: new `FollowerDoneTest.DriftingBackAlongsideTheLineReEngagesAtTheDefaultFactor` (zero command past the end, full speed and cursor 0 back alongside) — `test/test_crabbing_control.cpp` (38e460f)
- [x] (suggestion) `isFiniteTwist` check on `pastEndCommand`'s steering return, as in the path branch (PID and slew reset, NoValidControl) — `crabbing_path_follower.cpp` (pastEndCommand) (bf2a431)

### Checks (deadpool, Jazzy with Nav2; tree tested = `bf2a431` code)

- Build: `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to marine_nav_crabbing_path_follower marine_nav_avoidance_controller marine_nav_bt_task_navigator`: "Summary: 7 packages finished"; warnings only the pre-existing sign-compare ones in `publish_visualization`.
- Tests: `./test.sh --parallel-workers 2 --packages-select marine_nav_crabbing_path_follower marine_nav_avoidance_controller marine_nav_bt_task_navigator`, each gtest binary with its result line:
  - `test_crabbing_control`: 32 tests, all passed (was 30; +2 new)
  - `test_past_end`: 19 tests, all passed (was 18; +1 new)
  - `test_wraps_crabbing_follower`: 3, all passed
  - `test_avoidance_control`: 8, all passed
  - `test_stall_monitor` 24, `test_end_gate` 11, `test_cursor_scan` 24, `test_path_geometry` 23, `test_plan_cursor` 10, `test_gain_schedule` 17, `test_turn_speed_factor` 7, `test_curvature_speed_factor` 15: all passed
  - navigator `test_run_tasks_goal_checker_ports` (pytest): "5 passed"; `test_task_navigator_params`: 3, all passed
  - Failing in each of the three packages: `copyright`, `cpplint`, `uncrustify` only, as on the baseline (lint is compared, not required clean).
- Lint on the three changed files against `1657ed2`: `ament_cpplint` the same 22 messages before and after (copyright plus pre-existing style); `ament_uncrustify` the two test files clean, `crabbing_path_follower.cpp` 181 divergent lines before and after, none in the new code.
- Equivalence driver (session scratchpad `equiv/driver.cpp`, rerun with `equiv/build_run.sh`): base = the main tree's build of `jazzy` `991cfe4` (`/home/roland/project11/core`, source clean at `991cfe4`), head = this worktree's build; `ldd` confirmed each loaded its own library. `out_base2.txt` vs `out_head2.txt`: 813 lines each, byte-identical (cmp). Both also byte-identical to the previous round's `out_base.txt`/`out_head.txt`. stderr WARN/ERROR lines identical apart from timestamps.
- No hooks installed in this repo (no `core.hooksPath`, no non-sample hook), so the commits ran none. The full pre-commit pass is left to the host.

### Next
`/review-code --branch` (pre-push re-review of the fixes).

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 09:51 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-117 at `5a469d2`
**Base**: origin/jazzy
**Depth**: Deep (reason: whole-diff classification at round 2, 2079+/134- over 14 files, vessel-control code; round scope per handoff = the fix commits d340ec7..bf2a431)
**Must-fix**: 0 | **Suggestions**: 2
**Round**: 2 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Round 1's M1-M3 are closed. M1 (d340ec7): `pastEndCommand` reads the last segment's stamps only after the switched-off return; the only other stamp reads are the path branch (after `scan.done` returns) and the vessel pose's own stamp, so nothing on the default past-end path converts a plan stamp. M2 (dcf02b6, host decision, owner may veto): a `past_end_speed_factor_range` floor above 0 (incl. +inf) logs an ERROR and uses [0, 1]; NaN/negative floors still take the WARN branch; a narrowed ceiling with floor 0 is honoured; README parameters paragraph matches the code. M3 (032f47d): checked against `evaluateEndGate` (gate_yaw 0: along = dx >= 0, |cross| = s|sin h|), so the gate fires at `corridor_half_width / |sin h|` >= `corridor_half_width` short; correct. Taken suggestions 2f7667a, 6c66832, 38e460f, bf2a431 are correct and introduce nothing new; the three deferrals are recorded in the Implementation entry (parked for the owner). Ran: `test_past_end` 19 passed and `test_crabbing_control` 32 passed (worktree build, binaries newer than the sources), incl. the three new tests; cppcheck on the three changed files (only pre-existing `passedByValue` on untouched lines); Claude adversarial (fresh subagent, fix diff only); Codex narrow on 1657ed2..HEAD (complete). Gemini skipped per handoff. Dismissed: Codex's README note that a stamped speed wins only with nonzero increasing stamps and that avoidance pauses rule 2 (the README already says "when its poses are stamped"; low value).

### Findings
- [ ] (suggestion) With steering on, a negative plan stamp still makes `rclcpp::Time` throw `std::runtime_error` (abort, not `NoValidControl`); same as the pre-existing path branch at :1465, so not a regression of this fix. Guard both sites or record with the parked parameter/#122 items (Claude adversarial, Codex) — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1626`
- [ ] (suggestion) End-gate bullet: "heading" is undefined and reads as compass heading (|sin| of 0 for north contradicts "exactly on due north"); say "direction of travel, angle from east", and note `xy_goal_tolerance` can end the goal sooner than the stated distance (Claude adversarial, Codex) — `marine_nav_crabbing_path_follower/README.md:345`

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (round 2 approved, 0 must-fix; branch up to date with origin/jazzy)
**After**: publish
**Decision**: publish

Round 2's S2 (README end-gate bullet never defines "heading") goes to triage as a docs fix. S1 (negative plan stamp with steering ON throws, as the path branch already does) is parked with the #122/parameter-handling items. The untracked log/ stays out.

## Integrated Review
**Status**: complete
**When**: 2026-12-04 09:54 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #126 at `8b851ef`
**Sources**: 2 (Local Review (Pre-Push) round 2 @ `5a469d2` (covers 8b851ef via bookkeeping), CI rollup)
**Cross-source confirmations**: 0
**CI**: pending

No GitHub reviews or conversation comments on the PR (no Copilot request; not a gap). CI: `build-and-test (jazzy)` in progress, `build-and-test (rolling)` skipped. PR body checked against the code at 8b851ef: `past_end_speed_factor` defaults to 0.0 (kTunables and the header atomic); a `past_end_speed_factor_range` floor above 0 (incl. +inf) logs an ERROR and declares [0, 1], NaN/negative floors take the WARN path; stamps are read only after the switched-off return; no `RCLCPP_INFO_THROTTLE` left on the past-end paths; the finiteness check is present; CMake change is test-only with one new `test_depend`; every listed test count matches the TEST/TEST_F count in its file (32, 19, 3, 8, 24, 11, 24, 23, 10, 17, 7, 15, 3; navigator pytest 5). The 813-cycle byte-identical comparison was a host scratch run and is not checkable from the tree. One body inaccuracy, below.

### Findings
- [ ] (suggestion, Local Review @ 5a469d2 S2) README end-gate bullet never defines "heading": read as a compass heading, |sin| is 0 for due north, contradicting "exactly `corridor_half_width` on a due north or due south line". Say direction of travel measured from east (or restate without an angle), and optionally note that `xy_goal_tolerance` can end the goal earlier than the stated distance — `marine_nav_crabbing_path_follower/README.md:345`
- [ ] (minor, triage PR-body check) The Decision summary says the panel goes from 13 to 15 controls "adding `past_end_speed_factor` and its range"; the two added controls are `past_end_speed_factor` and `past_end_min_speed_factor` (kTunables 12 -> 14 plus `default_speed`; the range is a declare-time override, not a control), and `past_end_min_speed_factor` is not named anywhere in the body. Correct the bullet in the PR body (no code change) — PR #126 body
- [x] (suggestion, Local Review @ 5a469d2 S1, deferred) With steering on, a negative plan stamp makes `rclcpp::Time` throw, as the pre-existing path branch already does — parked by the host for the owner with the #122/parameter-handling items (Checkpoint at 8b851ef); listed in the PR body's parked items — `marine_nav_crabbing_path_follower/src/crabbing_path_follower.cpp:1626`

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:55 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (one docs-only open item)
**After**: findings
**Decision**: address

S2: fix the README end-gate bullet's undefined "heading". The PR-body controls line was corrected by the host on GitHub (names past_end_speed_factor and past_end_min_speed_factor); no code change.

## Implementation
**Status**: complete
**When**: 2026-12-04 09:56 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Reviews-read**: Integrated Review 7e3b185

Addressed S2: the end-gate README bullet now defines the angle `a` as the angle between the line and the map's x axis (east), so `corridor_half_width / |sin(a)|` is exactly `corridor_half_width` on a line parallel to y. Added that `xy_goal_tolerance` above zero and larger than that distance ends the goal earlier (checked against `evaluateEndGate`: the radius test runs first). Docs only, no build. Commit `a520428`. The PR-body fix was done by the host.

## Local Review (PR)
**Status**: complete
**When**: 2026-12-04 09:58 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Verdict**: approved

**PR**: #126
**Branch**: feature/issue-117 at `a520428`
**Base**: jazzy
**Depth**: Narrow (reason: one docs-only commit since triage at 7e3b185, two sentences; no cross-model reviewers per host)
**Must-fix**: 0 | **Suggestions**: 0
**Round**: 1 (PR mode) | **Ship**: recommended

Checked a520428 (README end-gate bullet, `marine_nav_crabbing_path_follower/README.md:344-351`) against `evaluateEndGate` (`end_gate.hpp:33-60`) and `EndGateGoalChecker::isGoalReached` (`end_gate_goal_checker.cpp:158`). With an identity orientation, gate_yaw is 0, so along = dx and cross = dy. The gate fires when dx >= 0 and |dy| <= corridor_half_width. On a line at angle `a` from the x axis, |dy| reaches the half width at corridor_half_width / |sin(a)| from the end, so the new wording "angle between the line and the map's x axis" is correct and closes triage finding S2. On a line parallel to y, |sin a| = 1, so the distance is exactly corridor_half_width, and the "at or east of the line" qualifier follows from along >= 0. The new xy_goal_tolerance sentence is also correct: the radius test `hypot(dx, dy) <= xy_goal_tolerance` runs first, only when the tolerance is finite and above zero, and returns kWithinTolerance, which `isGoalReached` treats as reached. When the tolerance is larger than the gate distance, the goal ends as soon as the boat is within that radius. Docs only; nothing built or run.

Record note: the Implementation entry at e2b880b lacks a **PR**/**Branch** correlation line (records nit only, no action).

### Findings
None.

### False positives

## Integrated Review
**Status**: complete
**When**: 2026-12-04 10:03 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Reviews-read**: none

**PR**: #126 at `a3d0542`
**Sources**: 3 (Integrated Review 7e3b185, Local Review (PR) a3d0542, CI rollup)
**Cross-source confirmations**: 0
**CI**: pass

No GitHub reviews or conversation comments on the PR. CI: `build-and-test (jazzy)` passed (6m52s); `build-and-test (rolling)` skipped. The PR body Decision summary now reads "adding `past_end_speed_factor` and `past_end_min_speed_factor`" and notes the range override is a parameter, not a control, so the earlier body inaccuracy is closed. The README end-gate fix (a520428) was independently confirmed against `evaluateEndGate` by the PR-mode review (approved, 0 findings).

### Findings
- [x] (suggestion, S2, README end-gate "heading" undefined) fixed in a520428; confirmed by Local Review (PR) a3d0542.
- [x] (minor, PR-body controls line) corrected by the host on GitHub; confirmed here.
- [x] (suggestion, S1, negative plan stamp with steering on) parked for the owner with the #122/parameter-handling items; listed in the PR body's parked items.

No open must-fix or suggestion items. Ready for owner review/merge.

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:04 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Owner chose "Merge" for PR 126 (part 5 of 5). Jazzy CI passed at a3d0542; later heads are records only. Parked (steering-on only): decorator obstacle check on the turn back, final yaw ignored, negative stamp throws, parameter-callback ordering, five pre-existing dangling-pointer tests.
