# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`; the candidate's measured outcome and the correction details → `PROFILE_ANALYSIS_D2.md` §13 to §15. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
Stage D3-4 of M2.5.4 (bundle prompt `D3-4_fuse-tire-aggregate.md`): sum the tyre aggregate in the normal-row loop instead of a second pass, with exact equivalence and a benchmark gate; revert and document the result if the stage improvement is not repeatable and above the spread. The owner reported D3-3 accepted and merged (PR #40) and authorised D3-4. D3-5 and Stage E are not started; M2.5.4 stays in progress.

## 2. Git observation at delivery
Observed with `git` in the agent's clone: `origin/main` = `2f021bb` (the PR #40 merge; D3-1, D3-2, D3-3 in), clean tree; branch `m2/d3-4-fuse-tire-aggregate` created from it. One local, documentation-only commit on that branch (hash, parent, patch, ZIP, manifest and checksum names are in the delivery report and manifest). The rejected candidate exists only as a separate patch (`d3-4_candidate_not_retained.patch`, from a local scratch branch, applies to `2f021bb`); it is NOT part of the commit. Nothing pushed, no PR, no review, nothing merged. VERIFIED.

## 3. Outcome: candidate not retained (VERIFIED, agent-run)
- Implemented and validated: fused aggregate in `_solve_normal_rows()` with a one-shot hand-off flag; bytewise equal to a frozen copy of the base support after every solver iteration (single wheel and whole motorcycle); digest identical in 8 of 8 scenarios; defect injection detected. One existing test (the D1 profiler clock-read contract) failed on the first candidate suite run and was fixed by keeping the profiled reads, not by editing the test.
- Measured (in-process interleaved A/B, 4 profiled runs for each of `straight`, `wheelie`, `box`, trajectories identical): whole-step paired ratio 1.0045 / 1.0052 / 1.0078 (the candidate is slower); the aggregate timer falls from about 100-125 us to 4 us per wheel and step but the normal rows grow by almost the same amount, rows plus aggregate 1.005-1.032 of the base; a second implementation (index loop) was slower still in one run. No improvement above the spread, so the retention rule requires reverting. Full tables: `PROFILE_ANALYSIS_D2.md` section 15.
- Reverted: no `Simulation/`, `Tests/` or `Tools/` file differs from `2f021bb` in the commit. Changed: `PROFILE_ANALYSIS_D2.md` (section 15), `PROJECT_STATE.md`, `PHASE_PLAN.md` (D3-3 shown accepted, D3-4 not retained), `TESTING.md` (a short note on the D3-4 procedure), this file.

## 4. Validation actually executed (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless; Intel Xeon 2.10 GHz, 1 vCPU)
- On pristine `main` `2f021bb`: full suite exit 0, 902 passed, 0 failed, 0 skipped, 25,729 checks (`godot --headless --path . --script res://Tests/run_tests.gd -- --report=<file>`).
- On the candidate (not in the commit): full suite exit 0, 908 passed, 0 failed, 0 skipped, 26,120 checks (after the profiler correction; the first candidate run had 1 failure); digest 8 of 8 scenarios identical to the base (`Tools/d3_digest_harness.gd`); A/B with a scratch tool (in the candidate patch).
- The committed tree is the base plus documentation: no simulator test or benchmark was run on it because it contains no code change (it is byte-identical in `Simulation/`, `Tests/`, `Tools/` to the tested base).
- Not executed: owner-machine benchmark, a whole-step series with profiling off, `hardsteer`/`steerwin` for this candidate, interactive riding, Windows.

## 5. Limitations
Sandbox timing on one virtual CPU; 4 repetitions per scenario (above the minimum of 3); the second implementation rests on a single run; the result concerns this rearrangement of the same per-row operations, not another algorithm for the aggregate.

## 6. Next action
Owner: review and merge or reject this documentation change; optionally inspect or re-run the candidate from the patch (`git am` on `2f021bb`, then `Tools/d3_aggregate_ab_benchmark.gd`). The D3-5 session (conditional evidence study) starts only after that.
