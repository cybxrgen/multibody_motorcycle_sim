# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4 Stage C — Solver iteration optimization: reduce simulation-step CPU cost of the existing constraint-row solving path without changing physical behaviour (no change of 120 Hz, 20 + 20 iterations, constraint ordering, equations, bounds, bias, warm start, safeguards; no substeps). Optimizations one at a time with an A/B benchmark and an equivalence test each. Later instructions in the same assignment: C3 (split-path inlining) authorized as an isolated experiment, then retained provisionally by the user pending the integrated benchmark; S1 stays rejected; the float32-sensitive precomputation stays unimplemented. Local implementation and commit only: no push, PR, review, merge, acceptance of Stage C, or Stage D.

## 2. Git observation at delivery
- VERIFIED: Stage C base = `main` `1b54cd77e8a05228ed03da63324784d38a08e4b4` (merge of PR #28). The Stage C implementation is the PR #29 head `c9e9d7ac1b46007f2ddb30edadfb7eb5ad6a8d9f` (same tree `537dc48e…` as the originally delivered local commit `b5fdbc3`). A documentation/evidence-only follow-up (PHASE_PLAN reconciliation, digest coverage, subclass and workload wording) is one local commit on top of that head; its hash is given in the delivery report (a commit cannot record its own hash). The agent did not push, update PR #29, review or merge.

## 3. What was done
- VERIFIED: C2 — `ConstraintRow.solve()` and `VelocityJacobianRow.solve()` contain the bodies of `compute_velocity()` and `apply_impulse()` (same operand order). C3 — `ConstraintRow.solve_split()` and `VelocityJacobianRow.solve_split()` contain `compute_split_velocity()` and `apply_split_impulse()`; the `VelocityJacobianRow` versions use the velocity-side angular Jacobian for measuring and applying the split correction, and the wrench-side one for the physical apply.
- VERIFIED subclass audit: `VelocityJacobianRow` is the only production subclass of `ConstraintRow` in the repository; `_ProbeRow` (in `Tests/test_constraint_row_equivalence.gd`) is a test-only subclass used to pin the extension contract. Extension contract documented in `ARCHITECTURE.md`: a subclass overriding a compute/apply hook must also override `solve()` / `solve_split()`, otherwise the solver loops bypass its override. The contract is pinned by `test_d_*`.
- VERIFIED rejected: S1 (skip rows without split channel inside `SimConstraint.solve_split_iteration`) — bit-identical but within noise in three interleaved rounds. NOT implemented: precomputing `M^-1 J` per row (changes float32 rounding order, not bit-identical; needs separate authorization). Constraint preparation, iteration-loop dispatch and contact constraints were profiled, not changed.
- Files: `Simulation/Solver/constraint_row.gd`, `Simulation/Solver/velocity_jacobian_row.gd`; tests `Tests/test_constraint_row_equivalence.gd`, frozen oracles `Tests/reference_constraint_row.gd`, `Tests/reference_velocity_jacobian_row.gd` (plus `.uid` files); docs `ARCHITECTURE.md`, `PHASE_PLAN.md`, `PROJECT_STATE.md`, `TESTING.md`, this file.

## 4. Verification (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless; 1-vCPU KVM guest)
- VERIFIED: `godot --headless --path . --import` exit 0 (fresh `.godot/`, 0 error/warning lines).
- VERIFIED: `godot --headless --path . --script res://Tests/run_tests.gd -- --report=<file>` -> **679 passed, 0 failed, 0 skipped (20300 checks)**, exit 0 (base 675; +4 tests of `test_constraint_row_equivalence.gd`).
- VERIFIED: scene smoke runs `res://Scenes/{simulation_test,main,motorcycle_test}.tscn --quit-after 240`: exit 0, 0 error/warning lines. `git diff --check` clean.
- VERIFIED: equivalence — in-suite bit-exact comparison with the frozen reference for both row classes (details in `TESTING.md`); injected defects detected (wrong bias field: 52 failures; wrong Jacobian in the `VelocityJacobianRow` split apply: `test_b_*`; float32 rounding order in the apply: `test_a_*`); swapping the float64 addition order of `cdot` is not detectable (equivalent mutant). Whole-trajectory digest (external, uncommitted harness; `digest_v2.gd`): base, C2-only and C2+C3 trees all give `6d11dd8c4a85caf3e8ed2eb0b4662148` over 2400 steps of the default motorcycle prototype simulation, constructed directly by the benchmark harness with `MotorcyclePrototype.config_with_patches()` and `MotorcycleBuilder.build()` (no scene is loaded); it serializes body states and the row fields listed in `PROJECT_STATE.md` (including `velocity_angular_a/b`, which the first digest version `digest.gd` omitted; that version also matched, `fa52f04a…`) and does NOT serialize `softness`, constraint-level fields or force accumulators; no control inputs or other scenarios.
- VERIFIED: HEADLESS performance (not interactive FPS), integrated C2+C3 against the base tree, eight interleaved rounds: W1 median step 4213 -> 3833 us (-9.0 %), W2 3917 -> 3682 us (-6.0 %), faster in 8/8 rounds for each workload. Isolated: C2 W1 -7.1 %, W2 -7.6 % (6 rounds); C3 over C2 W1 -2.6 % (11/12, marginal), W2 -3.7 % (12/12). Per-phase and per-class numbers, baseline runs and raw files: `PROJECT_STATE.md` and the delivery `evidence/` folder.
- NOT performed: interactive frame rate (no GPU or display), visual inspection, profiling with control inputs or other scenarios, allocation counting, runs on other hardware.

## 5. Documentation changes
`ARCHITECTURE.md` (inlined row kernels and subclass extension contract), `TESTING.md` (coverage-map entry), `PROJECT_STATE.md` (capability row, verification entries, limitations), `PHASE_PLAN.md` (Stage B merged as stated by the user; Stage C delivered for review, not accepted), this file.

## 6. Known limitations and deferred work
See `PROJECT_STATE.md` ("Runtime performance (M2.5.4)"). The physical and split iterations remain the dominant cost; the C3 gain on W1 is marginal; constraint preparation was not optimized; absolute timings are specific to the measuring VM and drift between sessions. The inlined kernels duplicate row arithmetic (maintenance cost, mitigated by the equivalence test and the documented contract).

## 7. Next action
Await the user's review of Stage C. The agent does not push, merge or mark Stage C accepted, and starts no Stage D or further optimization without a new explicit assignment.
