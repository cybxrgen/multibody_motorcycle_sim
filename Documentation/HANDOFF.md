# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`; the candidate's measured outcome and the correction details → `PROFILE_ANALYSIS_D2.md` §13 and §13.1. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
Follow-up to PR #39 (M2.5.4 Stage D3-2, one-sided static-ground update of the tyre normal rows): close two review findings. Finding 1 (P2): the one-sided guard did not establish that the omitted body-A Jacobians are finite. Finding 2 (P2): `TESTING.md` D3 validation instructions carried D3-1 references. No new optimization candidate. D3-2 remains delivered for owner review and is **not accepted**; D3-3 to D3-5, Stage E and M2.5.4 are pending.

## 2. Git observation at delivery
Starting point: the actual PR #39 head `10c33585bb8953be9b5a976bce774d18b92ac924` (VERIFIED: tree identical to the previously delivered agent commit; parent `ff8fa8d`); local branch `m2/d3-2-one-sided-ground-row`; one new local commit on top of it (hash and parent in the delivery manifest). Nothing pushed, no PR, no review, nothing merged.

## 3. Finding 1: resolved (VERIFIED, agent-run)
- Reproduced before the fix: a finite state whose `r_a = sample position - ground position` overflows in float32 (wheel +2e38 m, ground -2e38 m) gives `angular_a = (0.04, NaN, -inf)`, `effective_mass = 0`; the frozen general implementation aborts the step ("non-finite or invalid linear velocity ... after the constraint solve") and the optimized support did not (warm starting on: one step late, off: silently).
- Fix: `TirePatchNormalSupport._ground_inert` is assigned at the end of `_update_rows()` (cleared at its start) as `_ground_is_inert() and _omitted_a_terms_finite()` (`linear_a`, `angular_a`, `velocity_angular_a` of every active row), once per `prepare()`, never per iteration. A non-finite omitted Jacobian runs the unchanged general update. General solver, `ConstraintRow`, split path, other constraints, frozen references: unchanged.
- Tests: six new tests (`g1`-`g6`) in `Tests/test_tire_one_sided_ground_row.gd` (now 26 tests, 467 checks). The fault-outcome test `g4` and the real-guard control of `g5` fail on the pre-correction simulator code and pass now.

## 4. Finding 2: resolved
`TESTING.md` D3 validation: per-candidate table (D3-1 base `e539099`, `Tests/test_hinge_active_rows.gd`, 843/22,938 → 858/24,010; D3-2 base `ff8fa8d`, `Tests/test_tire_one_sided_ground_row.gd`, 858/24,010 → 884/24,477), equivalence-suite bullet and coverage entry corrected. Note for the owner: `AGENTS.md` says test numbers belong only in `PROJECT_STATE.md` and `HANDOFF.md`; the numbers in the `TESTING.md` table were kept because the assignment requires the expected counts there.

## 5. Validation (agent-run; Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless, 1-vCPU sandbox)
- Full suite, PR head before the change: `godot --headless --path . --script res://Tests/run_tests.gd -- --report=<file>` → exit 0, 878 passed, 0 failed, 0 skipped, 24,371 checks.
- Full suite with the correction (same command): exit 0, 884 passed, 0 failed, 0 skipped, 24,477 checks.
- Focused D3-2 file (single-file helper runner, not committed): 26 passed, 0 failed, 467 checks (includes the numerical-fault and defect-injection tests).
- Whole-motorcycle digest, `ff8fa8d` versus the corrected tree, `Tools/d3_digest_harness.gd`: identical in 7 of 7 scenarios (ride, wheelie, idle, pid, hardsteer, random, fault; fault `aborted=2`); chains equal to the earlier D3-2 evidence.
- Fast-path regression measurement (`Tools/d3_ab_benchmark.gd`, profile 0, 6 runs per scenario, trajectories identical in all 24 runs): paired ratio medians before / after the correction 0.9173 / 0.9155, 0.9731 / 0.9743, 0.9247 / 0.9224, 0.9770 / 0.9762 (straight, steerwin, wheelie, bike down): within the run-to-run spread; no performance claim is made.
- Formatting/static checks: the project has no formatter or linter configuration; the scripts parse and run (import exit 0). `git diff --check` clean (see the delivery report).

## 6. Limitations
- The owner-machine benchmark and the ten interactive recordings (`PROFILE_ANALYSIS_D2.md` §13, REPORTED) were measured on the version before this correction and were not repeated; the agent's A/B shows no measurable change.
- The overflow scenario needs positions of about 1e38 m; it is a numerical-robustness case, not a physical operating regime.
- Frame time/FPS, a front-unloaded recording, the split path and box-contact rows remain unmeasured or unattempted. The helper `run_one.gd` is not committed.

## 7. Outstanding owner actions
Review the follow-up commit on PR #39, optionally repeat the digest harness and the A/B on the corrected code on the target machine (`TESTING.md`, Stage D3 validation), then merge or reject D3-2. The next candidate's session starts only after that.
