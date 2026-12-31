# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`; the candidate's measured outcome and the correction details → `PROFILE_ANALYSIS_D2.md` §13 to §16. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
Follow-up to PR #42 (Stage D3-5, evidence only): correct the invalid Candidate 6 micro-benchmark so that it measures the real hinge row, rerun it with at least seven repetitions per workload, correct the description of the whole-step comparison, and update the evidence documents. No implementation of Candidate 5 or 6, no production code change.

## 2. Git observation at delivery
Branch `m2/d3-5-conditional-evidence`; starting head (the actual PR #42 head, parent of this commit) `3cc06f2` (same tree as the previous delivery `0be284e`), clean tree, on `main` `f7d9a67`. One local commit (hash, artifacts in the delivery report and manifest). Nothing pushed, no PR, no review, nothing merged. VERIFIED.

## 3. Done (VERIFIED, agent-run)
- Finding confirmed: the old benchmark timed `VelocityJacobianRow` objects whose velocity-side angular Jacobians were left zero (the source `ConstraintRow` has no such fields); its figures and equality claim were invalid.
- `Tools/d3_5_evidence_benchmark.gd`: new `--mode=hinge` (production `ConstraintRow` baseline, benchmark-only angular-only subclass, rows captured from the live hinges, untimed setup and state restore, bytewise and defect self-checks); `--mode=hazard` now on `ConstraintRow`; the step-mode field is renamed to `final_chassis_state_equal`; the invalid Candidate 6 part of `--mode=micro` removed.
- `PROFILE_ANALYSIS_D2.md` section 16 (method, all runs, bound, limits), `PROJECT_STATE.md`, `TESTING.md` (procedure only), this file. `PHASE_PLAN.md` unchanged (status and next action unchanged).

## 4. Validation (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless; Intel Xeon 2.10 GHz, 1 vCPU, Ubuntu 24.04.5)
- `godot --headless --path . --script res://Tools/d3_5_evidence_benchmark.gd -- --mode=hinge --scenario=<straight|wheelie|box> --rep=<1..7>`: 21 runs, all exit 0.
- `-- --mode=hazard`; smoke runs of `--mode=step --scenario=straight --steps=400` and `--mode=micro` (not new evidence; the step evidence of section 16.1 was not rerun).
- Full suite `godot --headless --path . --script res://Tests/run_tests.gd -- --report=<file>`: exit 0, 902 passed, 0 failed, 0 skipped, 25,729 checks.
- Not executed: digest (no production code changed), owner-machine measurements, interactive riding, Windows.

## 5. Results and limits
Angular-only row solve about 37-39 % cheaper, faster in 42 of 42 runs (one `straight` split run is an outlier at 13 %, kept). Bound 3.7-6.7 % of a step depending on workload and method; not a speed-up. The isolated baseline (1.6-1.9 us) exceeds the in-situ estimate (about 1.1 us): unresolved. Profiler overhead unresolved. Non-finite and signed-zero behaviour differs from the general row. Equality is established only for the captured states.

## 6. Next action
Owner: review; decide whether to authorise a guarded implementation study of Candidate 6 (scope and equivalence plan: section 16.4). Candidate 5 stays deferred. Nothing is implemented without that authorisation.
