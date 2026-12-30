# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`; the candidate's measured outcome and the correction details → `PROFILE_ANALYSIS_D2.md` §13 to §16. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
Stage D3-5 of M2.5.4 (bundle prompt `D3-5_conditional-evidence-study.md`): evidence only for Candidate 5 (per-compressed-sample dictionaries) and Candidate 6 (zero linear-Jacobian terms of hinge rows), with an authorisation request or a recorded rejection. No implementation. The owner asked to check the repository state and start D3-5.

## 2. Git observation at delivery
`origin/main` = `f7d9a67` (PR #41 merged: the D3-4 result; D3-1 to D3-3 in), clean tree; branch `m2/d3-5-conditional-evidence` created from it. One local commit (hash, parent, artifacts in the delivery report and manifest). Nothing pushed, no PR, no review, nothing merged. VERIFIED.

## 3. What was done (VERIFIED, agent-run)
- Added `Tools/d3_5_evidence_benchmark.gd` (and `.uid`); updated `PROFILE_ANALYSIS_D2.md` (section 16), `PROJECT_STATE.md`, `PHASE_PLAN.md`, `TESTING.md`, this file. No `Simulation/` or `Tests/` change.
- Candidate 5: removable work at most about 2.1 % of a riding or wheelie step and 0.45 % with the bike down. Measurable, not requested now.
- Candidate 6: removable work at most about 3.7 % (riding), 3.8 % (wheelie), 4.6 % (bike down), before any guard. **Authorisation requested.** The measured variant hides or changes non-finite and signed-zero behaviour; an implementation needs a guard and the equivalence plan of section 16.4.

## 4. Validation executed (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless; Intel Xeon 2.10 GHz, 1 vCPU, Ubuntu 24.04.5)
- Full suite, `godot --headless --path . --script res://Tests/run_tests.gd -- --report=<file>`: pristine `f7d9a67` and the D3-5 tree, each exit 0, 902 passed, 0 failed, 0 skipped, 25,729 checks.
- Evidence tool: step mode 7 runs per scenario, micro mode 7 runs, hazard mode (commands in `TESTING.md`). One earlier smoke run overlapped the baseline suite and was discarded; a baseline run that died with a sandbox suspension was repeated.
- Profiler overhead benchmark (3 repetitions): not resolvable on this machine (spread up to 19 %).
- Not executed: owner-machine benchmark or recordings, interactive riding, frame time/FPS, Windows, digest (no production code changed).

## 5. Implemented / rejected / not attempted
Implemented candidates: D3-1, D3-2, D3-3 (accepted). Measured and rejected: D3-4. Studied, not implemented: 5, 6.

## 6. Limitations
Single virtual CPU; step times vary by about 20 % between processes; micro-benchmark bounds are isolated-operation costs called through a Callable and are not speed-ups; warm-start terms of Candidate 6 not measured; the wheelie high-box population is too small; whether a Candidate 6 numerical difference changes a step outcome was not established.

## 7. Next action
Owner: review; decide on Candidate 6 (and Candidate 5, if wanted). No implementation without authorisation. Stage E remains pending.
