# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4 Stage D1 — interactive phase profiling: instrumentation only (no physics or solver change) so interactive JSONL recordings show where simulation-step time goes; exact Git commit in the session metadata; overhead measured; tests and documentation. D2 (analysis) and D3 (optimization) were explicitly out of scope.

## 2. Git observation at delivery
- VERIFIED: branch `m2/d1-phase-profiling` created from `main` at `5b8d03133834c0aa383c13a9a88de41a23b0135f`; ONE local commit (its hash is in the final report). Nothing pushed, no PR, review or merge.

## 3. What was done
- New `Simulation/Debug/step_profiler.gd` (accumulators, one clock seam), `Simulation/Debug/build_info.gd` (commit identification), `Tools/write_build_info.sh`, `Tools/profile_overhead_benchmark.gd`.
- Instrumented `SimWorld._step_core`, `ConstraintSolver` (`_solve_profiled`, same calls and order), `TirePatchNormalSupport` (per-wheel sub-phases), the telemetry probe (`profile` per step, session `profiling` / `git_commit`), the validator (section 12, additive over schema version 2) and the scene (key F4 arms profiling for the next recording).
- Documentation: `TESTING.md` ("Phase profiling": phases, boundaries, inclusive/exclusive semantics, schema, validator, owner procedure, overhead), `ARCHITECTURE.md`, `PROJECT_STATE.md`, `PHASE_PLAN.md`, this file.

## 4. Verification
- VERIFIED (agent, Godot 4.7.2.stable.official.ed1daf0bf, Linux, headless): `godot --headless --path . --script res://Tests/run_tests.gd` -> 838 passed, 0 failed, 0 skipped (22900 checks). Base before the change: 814 passed.
- VERIFIED: profiled run bit-identical to unprofiled; same solver call order; validator accepts a real profiled recording and legacy v2 recordings and rejects 23 injected malformed profiles.
- VERIFIED (sandbox only): overhead about +4.6 % timers, +6.0 % recorded (`TESTING.md`).
- UNVERIFIED: the owner's interactive recordings and the owner-machine overhead. The agent did not perform interactive validation.

## 5. Next action
Owner: review D1, then capture at least three comparable interactive recordings with the procedure in `TESTING.md` ("Phase profiling", owner procedure) and provide them. D2 analysis starts only on an explicit assignment with those recordings; D3, D4 and Stage E are not started. M2.5.4 as a whole stays in progress.
