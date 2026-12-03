# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
PR #36 review follow-up (Stage D1): (1) build-commit attribution prefers readable Git metadata over `build_info.json`; (2) the validator checks the profiling `clock` and `resolution_us`; (3) `PHASE_PLAN.md` describes the current state and immediate plan instead of a milestone chronology, and stale M2.5.4.5 statements are corrected. No physics, solver, controller or schema-version change.

## 2. Git observation at delivery
- VERIFIED: the published PR #36 head `d0cb2b9f787e6c94c7693f0ff3f6c9dd02a8e06d` (remote branch `m2/d1-phase-profiling`, REPORTED by `git ls-remote`) has exactly the tree of the agent's earlier local commit `b0b3b89`; this follow-up is ONE new local commit on top of `d0cb2b9` (its hash is in the final report). Nothing pushed, no PR created, no review submitted, nothing merged.

## 3. What was done
- `build_info.gd`: Git HEAD (detached, loose or packed ref) first, valid stamp second, otherwise `null` with an explicit reason.
- `steering_jsonl_validator.gd`: `PROFILING_CLOCK_INVALID` and `PROFILING_RESOLUTION_INVALID`; malformed `schema` / `unit` / `clock` values now yield diagnostics instead of a type error (a defect the new tests exposed). `step_profiler.gd` exports the clock constants the validator uses.
- Tests: build-info precedence, fallback, failure and ref-format cases; clock and resolution valid / missing / malformed / non-finite cases; legacy and disabled recordings unaffected.
- Documentation: `PHASE_PLAN.md` restructured (current milestone, active D1 work, next action; history stays in the milestone table), `PROJECT_STATE.md` (M2.5.4.5 accepted and merged as PR #35; D1 evidence), `TESTING.md` (commit identification, validator codes), this file.

## 4. Verification
- VERIFIED (agent, Godot 4.7.2.stable.official.ed1daf0bf, Linux, headless): `godot --headless --path . --script res://Tests/run_tests.gd` -> exit 0, 843 passed, 0 failed, 0 skipped (22938 checks). Base before D1: 814 passed.
- REPORTED (project owner): M2.5.4.5 was accepted and merged as PR #35; PR #36 is under owner review. The owner's interactive validation was not performed by the agent, and no interactive recording of D1 exists yet.
- UNVERIFIED: owner-machine overhead and any real profiled recording.

## 5. Next action
Owner: review this follow-up on PR #36. After D1 is accepted, capture at least three comparable interactive recordings with the procedure in `TESTING.md` ("Phase profiling") and provide them. D2, D3 and Stage E need separate explicit assignments.
