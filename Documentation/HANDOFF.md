# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`; the candidate's measured outcome → `PROFILE_ANALYSIS_D2.md` §12. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4 Stage D3-1 — skip inactive hinge rows (`PROFILE_ANALYSIS_D2.md` §6.1, §7). Stage D3 is in progress; D3-1 is delivered for owner review and is **not accepted**. D3-2 to D3-5, Stage E and M2.5.4 as a whole are not done.

## 2. Git observation at delivery
Base `e539099cc59b099d09a14a15940907053131205f` (merge of PR #37 in `main`); branch `m2/d3-1-skip-inactive-hinge-rows`; one local commit (hash in the delivery manifest). Nothing pushed, no PR, no review, nothing merged.

## 3. Implemented (agent-run, VERIFIED)
- Hinge visits only active rows (`hinge_joint_constraint.gd`); everything else in `Simulation/` unchanged.
- Frozen reference hinge and `Tests/test_hinge_active_rows.gd` (15 tests, 1,072 checks), byte-exact, defect injection included.
- Tools: `Tools/d3_digest_harness.gd`, `Tools/d3_benchmark.gd`. Procedures in `TESTING.md` (Stage D3 validation).
- Docs updated: `PROFILE_ANALYSIS_D2.md` §12, `PHASE_PLAN.md`, `PROJECT_STATE.md`, `TESTING.md`, this file.

## 4. Agent-run automated tests (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless, 1 vCPU sandbox)
- Base `e539099`: 843 passed, 0 failed, 0 skipped, 22,938 checks (exit 0, ~240 s).
- With D3-1: 858 passed, 0 failed, 0 skipped, 24,010 checks (exit 0, ~200 s).
- Whole-trajectory digest, base vs candidate: identical in 7/7 scenarios (ride, wheelie, idle, pid, hardsteer, random, injected fault).
- Documented deviations (not observed in a finite step): sign of exact-zero velocity components (0/24 byte differences measured); NaN in skipped rows before an aborted step.

## 5. Benchmarks
Agent-run, headless, 1-vCPU sandbox (NOT owner-machine validation): 6 paired repetitions, interleaved, four synthetic scenarios: whole-step median ratio 0.935-0.960 (optimized faster in 5-6 of 6 pairs); hinge physical time about 30 % lower.

REPORTED by the owner (not run by the agent; raw output files supplied by the owner and analysed by the agent), AMD Ryzen 5 2600, Windows 10 Pro, Godot 4.7.2.stable.official.ed1daf0bf, headless, fixed-step time only: digest harness IDENTICAL, base versus candidate, in 7 of 7 scenarios; 6 paired repetitions: whole-step median ratio 0.946 (straight), 0.950 (steerwin), 0.953 (wheelie), 0.938 (box), optimized faster in 6 of 6 pairs in every scenario, identical trajectories (`final_z` equal in all 24 pairs); hinge physical time about 30 % lower. Tables: `PROFILE_ANALYSIS_D2.md` §12. Retained on that evidence.

## 6. Measured but rejected / not attempted
Rejected: none. Not attempted: D3-2, D3-3, D3-4, D3-5, Stage E.

## 7. Limitations of the evidence
- Scenarios are synthetic, not the D2 recording populations; the bike-down run did not reach the D2 proxy `box_contact.physical_us > 1000`; no real riding workload.
- The sandbox spread is large (single runs 0.81-1.21 of base); the owner-machine spread is small (about 1-3 %), so the owner-machine gain of about 5 % is the better estimate.
- Interactive (riding) validation and the D2 riding-population comparison have not been done; frame time and FPS were not measured.
- The helper `run_one.gd` (single-file test runner) is not committed.

## 8. Outstanding owner actions
Optionally record an interactive riding session with the candidate, then review and merge or reject D3-1. (The benchmark and digest runs on the target machine have been reported by the owner.) The next candidate's session starts only after that.
