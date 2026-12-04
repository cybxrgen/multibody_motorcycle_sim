# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4 Stage D2 — interactive profile analysis; PR #37 review follow-up: (1) Spearman correlation with average ranks for tied values (NumPy only) plus focused tests, regenerated correlations in the report; (2) this handoff; (3) the box-contact step classification described as a timing proxy (high box-contact workload), not a measured ground-contact state. Analysis scripts and documentation only: no simulation, solver, tyre, contact, controller or physics code changed.

## 2. Git observation at delivery
- VERIFIED: branch `m2/d2-profile-analysis`; the follow-up is ONE new local commit on top of `6452e5c0895f8a35633abfab46677fe1c9241e8e` (the earlier D2 commit, PR #37 head as cloned by this agent). The full hash of the follow-up commit is in the final delivery report (a file cannot contain its own commit hash). Nothing pushed, no PR created, no review submitted, nothing merged.

## 3. Deliverables
- Report: `Documentation/PROFILE_ANALYSIS_D2.md` (§0 summary, §4 classification, §5.1–5.3, §10 limitations, §11 reproduction updated).
- Analysis scripts: `Tools/d2_profile_analysis.py` (average-tie ranks; body behind `main()` so the rank functions are importable; printed output otherwise unchanged), `Tools/d2_profile_strata.py` (terminology only: the primary classifier is a timing-based workload classification; output labels, headings and column names use `high-box-workload` / `below-threshold` (columns `high_box_workload_n`, `high_box_workload_%`, `first_high_box_workload_step`) instead of `fallen` / `riding`; threshold, computations and numbers unchanged).
- Tests: `Tools/test_d2_profile_analysis.py` (15 tests: no ties, repeated values, all-equal, binary, three-valued, ties on both sides, permutation invariance, hand-derived and brute-force reference values, regression guard against the old double-`argsort`).
- `PHASE_PLAN.md`: "No D4 or later sub-stage is currently defined; D3 is the next stage" and the classification wording (no other roadmap change).
- Inputs (owner-provided, NOT committed): `motorcycle_run_20261203T130957Z_b3f81541.jsonl`, `motorcycle_run_20261203T131045Z_14b87409.jsonl`, `motorcycle_run_20261203T131131Z_9301c159.jsonl`. VERIFIED: their SHA-256 match the values in report §1.

## 4. Verification (all run by this agent, Linux sandbox, Python 3 + NumPy)
- `python3 Tools/test_d2_profile_analysis.py` → exit 0, 15 passed, 0 failed.
- `python3 Tools/d2_profile_analysis.py <recordings_dir>` → exit 0.
- `python3 Tools/d2_profile_strata.py <recordings_dir>` → exit 0; output labels and headings deliberately changed (`fallen`/`riding` → `high-box-workload`/`below-threshold`), so the text is no longer byte-identical to the pre-correction version; every numeric value on all 87 output lines was compared against the pre-correction run and matches (1,774 high-box-workload steps of 9,629, 327 steps between 500 and 1,000 µs, threshold 1,000 µs), and the output contains no `fallen` or `riding`.
- `python3 -m py_compile Tools/d2_profile_analysis.py Tools/d2_profile_strata.py Tools/test_d2_profile_analysis.py` → exit 0.
- `git diff --check` → exit 0.
- Old versus new analysis output was diffed: only Spearman lines changed. Report figures checked against the new output: |roll| +0.322, sim_time +0.284, throttle −0.241 (was −0.252), brake −0.006 (was −0.138), steering −0.018 (was −0.115) vs step total.
- Not run: no Godot test suite (no simulation code changed); the JSONL validator was not re-run in this follow-up (REPORTED: PASS by the earlier D2 delivery and by the owner).
- REPORTED: the interactive recordings were captured by the owner; this agent did not perform any interactive session.

## 5. Key findings (details: `PROFILE_ANALYSIS_D2.md`)
- About 18.4 % of steps are high box-contact-workload steps (`box_contact.physical_us` > 1,000 µs, a timing proxy; inferred mostly motorcycle down) and account for about 80 % of over-budget steps. Riding-labelled steps: median 7,197 µs, P95 7,749 µs, 2.6 % over the 8,333 µs budget. 327 lower-contact-workload steps (500–1,000 µs) are labelled riding.
- With correct tie ranking, throttle keeps a weak negative association with step cost; brake and steering input show none.
- Proposed D3 hypotheses (not implemented, not authorized): skip inactive hinge rows; static-ground one-sided row update for tyre (then box) rows; reuse box-corner geometry in `prepare()`; fuse tyre aggregate accumulation into the normal-row loop.

## 6. Status and next action
- D2 is **delivered for owner review; not accepted.** D3 implementation is **not** authorized by this assignment.
- Owner: review PR #37 with this follow-up; decide on D2 acceptance and which D3 candidates, if any, to authorize.
