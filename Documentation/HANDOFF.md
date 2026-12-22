# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`; the candidate's measured outcome and the correction details → `PROFILE_ANALYSIS_D2.md` §13 to §14. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
Stage D3-3 of M2.5.4 (the bundle prompt `D3-3_box-corner-geometry-reuse.md`): reuse the corner geometry that `refresh()` already computes in `BoxGroundContact.prepare()` instead of evaluating it a second time for the activation test, with exact equivalence and a benchmark gate. One source file, one candidate. The owner reported D3-2 accepted and PR #39 merged; references to PR #37 in the bundle are obsolete (owner instruction). D3-4, D3-5 and Stage E are not started; M2.5.4 stays in progress.

## 2. Git observation at delivery
Observed with `git` in the agent's clone: `origin/main` = `e254796` (the PR #39 merge; it contains D3-1 and D3-2), clean tree; branch `m2/d3-3-box-corner-geometry-reuse` created from it. One local commit on that branch (hash, parent, patch, ZIP, manifest and checksum names are in the delivery report and manifest). Nothing pushed, no PR, no review, nothing merged. VERIFIED. (Earlier in this thread the local branch of PR #39 was moved to the remote head `4ea1650`; that work is merged and unrelated to this commit.)

## 3. What was implemented (VERIFIED by reading the diff)
- `Simulation/Motorcycle/box_ground_contact.gd`: `refresh()` is now a wrapper of `_refresh_geometry()` (same effects in the same order, returns the geometry); `prepare()` takes the activation geometry from that single evaluation. No state is cached between calls. No other `Simulation/` file changed.
- `Tests/test_box_corner_geometry_reuse.gd` with the frozen base contact `Tests/reference_box_ground_contact_d3.gd` (the base file plus a notice and its own `create()`); `Tools/d3_box_ab_benchmark.gd` (in-process A/B with the 32 slots replaced by the reference); `Tools/d3_digest_harness.gd` extended (scenario `topple`, box-activity counters; existing chains unchanged); `TESTING.md`, `PROJECT_STATE.md`, `PHASE_PLAN.md` (D3-2 accepted, D3-3 delivered), `PROFILE_ANALYSIS_D2.md` section 14, one sentence in `ARCHITECTURE.md`. Also corrected a stale heading in `PROJECT_STATE.md` (Stage D1 shown as under review although `PHASE_PLAN.md` records it accepted).
- Not changed: contact activation, geometry, anchors, friction, the generic contact and solver, tolerances, any parameter, the tyre code, D3-1, D3-2.

## 4. Validation (agent-run; Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless; Intel Xeon 2.10 GHz, 1 vCPU, Ubuntu 24.04.5)
- Full suite on pristine `main` `e254796` (separate worktree): `godot --headless --path . --script res://Tests/run_tests.gd -- --report=<file>` exit 0, 892 passed, 0 failed, 0 skipped, 25,054 checks.
- Full suite on the candidate (same command): exit 0, 902 passed, 0 failed, 0 skipped, 25,729 checks. The focused file also ran alone through a scratch single-file runner (not committed). "Pages in use at exit" lines at the end of the log are engine shutdown messages, not test results.
- Digest: the same harness script on `e254796` and on the candidate, `-- --scenario=<ride|wheelie|idle|pid|hardsteer|random|fault|topple>`: identical (all fields except `wall_ms`) in 8 of 8; box corners were active in 78 (`wheelie`) to 2,684 (`random`) steps per scenario. One background batch of the base run was interrupted by the sandbox; the base `topple` run and the whole candidate run were repeated in the foreground, so every compared chain comes from a complete run.
- Benchmarks (`godot --headless --path . --script res://Tools/d3_box_ab_benchmark.gd -- --scenario=<straight|steerwin|wheelie|box|hardsteer> --profile=<0|1>`, 1,400 pairs, 200 warm-up): `--profile=0` 6 runs and `--profile=1` 4 runs per scenario (wheelie, straight, box, hardsteer profiled); trajectories identical in every run. Results and spread: `PROFILE_ANALYSIS_D2.md` section 14.
- Not executed: owner-machine benchmark and recordings, interactive riding, frame time/FPS, Windows, a 7-repetition series (6 and 4 were run; the minimum is 3).

## 5. Result (VERIFIED agent-run, sandbox)
`box_contact` prepare about -7 to -11 % (30 to 40 us per step; riding 346 to 313 us; repeatable in 16 of 16 profiled runs, above their spread); whole step about -1 % (paired ratios 0.988-0.990, run medians 0.985-0.998, never above 1); unchanged stages 0.99-1.01. The candidate meets the assignment's retention rule; it is a small gain, not a significant frame-time improvement by itself.

## 6. Limitations and owner actions
- Sandbox timing on one virtual CPU; no owner-machine or interactive evidence for D3-3.
- The wheelie high-box timing-proxy population is too small per run for a conclusion.
- The saving is bounded by the share of box prepare in the step (about 7-9 % in the measured scenarios).
- Owner: review the commit (apply with `git am` on `e254796`), optionally repeat the suite, the digest (8 scenarios) and the A/B on the target machine (`TESTING.md`, Stage D3 validation), then accept or reject D3-3. D3-4 starts only after that.
