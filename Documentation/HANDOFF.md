# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is not a live status page: current branch, commit and publication facts come from Git (`AGENTS.md`).
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4 Stage B: make the tyre contact-patch sampling faster without changing physical behaviour, restricted to `TirePatchSampler.sample()` and `TirePatchNormalSupport._update_rows()`. Each optimization was an independent experiment with its own benchmark and equivalence gate; Stage A (profiling only) had been accepted. Stage C (solver) and any further optimization were not authorized.

## 2. Git observation at delivery
- VERIFIED: base = `main` `68e30fc32df6105270f57e6fbe0a6666db2a3ce6` (merge of PR #27, M2.5.3 Stage E); working tree clean at the start. The work is ONE local commit on the local branch `m2/runtime-performance-stage-b`; its SHA, the patch, ZIP, manifest and SHA-256 names are in the delivery report. Not pushed, not merged, no PR opened by the agent.

## 3. What was done
- VERIFIED: E1 — in `TirePatchSampler`, the radial direction is evaluated once per angular index and the per-meridian terms once per lateral index, with the original expressions. E2 — `TirePatchSampler.sample_compressed()` (shared `_sample_grid` loop; the flag gates only the creation of the per-sample record, every sample is still computed and finite-checked) is called by `TirePatchNormalSupport._update_rows()`; `sample()` is unchanged in contract. Files changed: `Simulation/Motorcycle/tire_patch_sampler.gd`, `tire_patch_normal_support.gd` (one call). New tests: `Tests/test_tire_patch_sampler_equivalence.gd` and the frozen oracle `Tests/reference_tire_patch_sampler.gd` (with their `.uid` files).
- VERIFIED: E3 (invariants and coefficient reuse in the `_update_rows` row loop) was investigated read-only and closed without implementation: the loop is about 3 % of a step and the expected gain (0.6–1.3 %) is inside benchmark variability. E4 (sampler traversal) was only proposed in the delivery report; not authorized, not implemented.

## 4. Verification (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless; 1-vCPU KVM guest)
- VERIFIED: `godot --headless --path . --import` exit 0.
- VERIFIED: `godot --headless --path . --script res://Tests/run_tests.gd` on the final working tree: **675 passed, 0 failed, 0 skipped (19576 checks)**, exit 0 (base: 671 / 18900; the difference is the four new equivalence tests, 676 checks).
- VERIFIED: scene smoke runs `res://Scenes/{simulation_test,main,motorcycle_test}.tscn --quit-after 240`: exit 0, no error line.
- VERIFIED: sampler equivalence: bit-identical to the frozen M2.5.3 reference; injected defects fail it. Whole-trajectory equivalence: per-step digests of 6200 steps over ten scenarios identical to the M2.5.3 tree (external harness, not committed; scenarios and coverage in `PROJECT_STATE.md`).
- VERIFIED: performance, same-session interleaved A/B of the pristine and the changed tree, three rounds: median step W1 (upright) 7608 -> 5496 us (-27.8 %), W2 (toppled) 7274 -> 5210 us (-28.4 %); tyre preparation -74.8 % and -82.0 %; per-experiment figures and caveats in `PROJECT_STATE.md`.
- NOT performed: interactive frame rate (no GPU or display), visual inspection, profiling with control inputs, allocation counting, any run on other hardware.

## 5. Documentation changes
`PHASE_PLAN.md` (M2.5.3 complete and accepted; M2.5.4 current milestone and stage list), `PROJECT_STATE.md` (sampler row, new performance row, repository-state entry, three verification entries, performance limitations), `TESTING.md` (equivalence-test methodology and the new test entry), `ARCHITECTURE.md` (`sample_compressed()`, shared loop, the considered-and-not-implemented note). `PHYSICS_CONVENTIONS.md` unchanged: no equation or convention changed.

## 6. Known limitations and deferred work
See `PROJECT_STATE.md` ("Runtime performance (M2.5.4)"). The largest remaining cost is the tyre physical iterations (`ConstraintRow`, Stage C, not authorized). Absolute timings are specific to the measuring VM and drift between sessions.

## 7. Next action
Await the user's review of Stage B. The agent does not push or merge and starts no further optimization (E4, Stage C or other) without a new explicit assignment.
