# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`; the candidate's measured outcome → `PROFILE_ANALYSIS_D2.md` §13. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4 Stage D3-2 — one-sided static-ground update of the tyre normal rows (`PROFILE_ANALYSIS_D2.md` §6.2, §7 candidate 2). D3-1 is accepted and merged (PR #38, REPORTED by the owner). D3-2 is delivered for owner review and is **not accepted** (the owner's validation results below are REPORTED, not agent-run). D3-3 to D3-5, Stage E and M2.5.4 as a whole are not done.

## 2. Git observation at delivery
Base `ff8fa8d` (PR #38 merge in `main`); branch `m2/d3-2-one-sided-ground-row`; one local commit (hash in the delivery manifest). Nothing pushed, no PR, no review, nothing merged.

## 3. Implemented (agent-run, VERIFIED)
- `VelocityJacobianRow.solve_one_sided()`; `TirePatchNormalSupport._ground_is_inert()` evaluated in every `prepare()` (zero inverse mass, zero world inverse inertia, linear and angular velocity exactly +0.0) and a per-iteration dispatch; everything else in `Simulation/` unchanged.
- Frozen references `Tests/reference_velocity_jacobian_row_d3.gd`, `Tests/reference_tire_patch_normal_support_d3.gd`; `Tests/test_tire_one_sided_ground_row.gd` (20 tests, 361 checks), byte-exact, defect injection included.
- Tools: `Tools/d3_ab_benchmark.gd` (new, in-process interleaved A/B), `Tools/d3_benchmark.gd` (tyre metrics added), `Tools/d3_digest_harness.gd` (`_ground_inert` excluded). Procedures: `TESTING.md` (Stage D3 validation, Stage D3 owner interactive validation).

## 4. Agent-run automated tests (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless, 1-vCPU sandbox)
- Base `ff8fa8d`: 858 passed, 0 failed, 0 skipped, 24,010 checks (exit 0, ~219 s).
- With D3-2: 878 passed, 0 failed, 0 skipped, 24,371 checks (exit 0, ~212 s).
- Whole-motorcycle digest, base versus candidate: identical in 7/7 scenarios (ride, wheelie, idle, pid, hardsteer, random, fault with 2 aborts).
- Documented difference (fault path only): the general update writes NaN into the ground's velocity, the one-sided update does not; both abort and the world restores state (verified bytewise).

## 5. Benchmarks
Agent-run (headless, 1-vCPU sandbox): a first separate-process series was discarded as noise; in-process interleaved A/B, profiling off, 6 runs per scenario: paired ratio 0.917 (straight), 0.973 (steerwin), 0.925 (wheelie), 0.977 (bike down); normal-row cost per row-iteration 1,034-1,133 → 642-724 ns.

REPORTED by the owner (not run by the agent; raw files supplied by the owner and analysed by the agent), AMD Ryzen 5 2600, Windows 10 Pro, Godot 4.7.2-stable official debug build: digest harness base versus candidate IDENTICAL in 7/7 scenarios; A/B (6 runs per scenario, trajectories identical) paired ratio 0.922 / 0.974 / 0.928 / 0.979, one-sided faster in 89-99 % of pairs; per-row-iteration normal-row cost 2,100 → 1,380 ns in the A/B; interactive phase-profiled recordings (3 riding + 2 bike-down per tree, `git_commit` `ff8fa8d` versus the owner's `724eadc`): riding profiled step -7.4 % (p95 -8.1 %), normal rows -31 to -32 % per row-iteration, tyre physical -20 to -22 %; bike down (front tyre unloaded, box contacts about 1,620 us) -0.9 %; unchanged hinge and box-contact classes within 0.9 %. Tables: `PROFILE_ANALYSIS_D2.md` §13. Retained on that evidence.

## 6. Measured but rejected / not attempted
Rejected: none. Not attempted: the split path (2.2-5.0 % of the profiled step for both wheels), box-contact rows, D3-3, D3-4, D3-5, Stage E.

## 7. Limitations of the evidence
- Synthetic headless scenarios plus a small number of hand-ridden recordings (3 riding + 2 bike-down per tree, no front-unloaded recording); recordings are instrumented step times, not frame time or FPS (not measured).
- The owner's profiler overhead (+6.3 % to +7.3 %, separate runs) is informational; the agent's own overhead measurement was not possible (sandbox noise); `Tools/profile_overhead_benchmark.gd` was not run.
- The helper `run_one.gd` (single-file test runner) is not committed.

## 8. Outstanding owner actions
Review and merge or reject D3-2; the next candidate's session starts only after that. Optional: a front-unloaded interactive recording and frame-time/FPS measurements.
