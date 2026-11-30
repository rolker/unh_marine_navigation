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
