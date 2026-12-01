# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).

## Current phase: M2 — Motorcycle (in progress)
**Objective:** build the motorcycle as independent rigid bodies coupled only through M1 joints and contacts: chassis, steering/fork, swingarm, wheels,
suspension, tire model and drivetrain. M1 (generic joints, contacts, split-impulse stabilization) is complete and accepted; its history is in Git.

**Current milestone: M2.5.4 — Runtime performance optimization (physics-preserving). Stage A (profiling-only baseline) is accepted; Stage B (tire contact-patch performance, E1 and E2) is accepted and merged as PR #28; Stage C (solver iteration optimization) is implemented and delivered for review in PR #29 and is not accepted; Stage D is not authorized.**
- **Completed:** M2.5.3 (distributed finite-width tire contact patch) is complete and accepted by the user (stated in the M2.5.4 assignments); its Stages A–D and Stage E are merged (Stage E as PR #27). M2.5.4 Stage A produced a profiling baseline and no code change.
- **Stage B (accepted, merged as PR #28):** two independent optimizations of the tyre sampling path, each retained only after its own benchmark gate — E1, loop invariants hoisted out of `TirePatchSampler.sample()`; E2, `TirePatchSampler.sample_compressed()` used by `TirePatchNormalSupport._update_rows()` so that no per-sample record is built for samples that cannot become rows. Both are bit-identical to the M2.5.3 implementation; results and method: `PROJECT_STATE.md` and `TESTING.md`. E3 (row-building loop) was investigated and closed without implementation; E4 (sampler traversal) is only proposed.
- **Stage C (delivered for review in PR #29, not accepted):** solver iteration optimization of the existing `ConstraintRow` processing (retained C2 and C3, rejected S1; no physics substeps, fixed timestep unchanged); results: `PROJECT_STATE.md`, `HANDOFF.md`.
- **Remaining:** the user's review of Stage C. Stage D, E4 and any other stage need a separate explicit assignment; none is authorized.
- **Next authorized work boundary:** none. Nothing further starts without an explicit user assignment.

What exists and how it was verified: `PROJECT_STATE.md`.

### Milestones
| Milestone | Status |
|---|---|
| M2.1 Rigid motorcycle assembly (bodies, free hinges, builder, illustrative prototype parameters, demonstration scene) | Complete and accepted |
| M2.2 Front suspension (6 bodies, 5 joints; telescopic fork: prismatic joint with travel limits, spring-damper, generic force-provider hook) | Merged (PR #11) |
| M2.3 Rear suspension (direct spring-damper between chassis and swingarm, 6 bodies, 5 joints unchanged) | Merged (PR #12) |
| M2.4 Tire–ground contact foundation — M2.4.1 wheel–ground contact (flat static ground, one point contact per wheel, per-step geometry refresh, generic contact solving) | M2.4.1 merged (PR #13) |
| M2.4.2 Tire behavior (slip, longitudinal/lateral force, combined-slip friction ellipse, rolling resistance on the wheel contacts; simple prototype model) | Implemented, reviewed, accepted and merged (PR #15) |
| M2.4.2.1 Tire speculative-contact correction (no tyre action across the air gap of a speculative contact) | Implemented, reviewed, accepted and merged (PR #15) |
| M2.5.1 Finite-width tire geometry (motorcycle-specific tyre cross-section, lowest point against a plane with camber, per-wheel configuration; geometry only), with M2.5.1.1 validation hardening | Implemented, accepted and merged (PR #17) |
| M2.5.1.2 Toggleable geometry wireframe (presentation only: oriented body boxes and finite-width tyre surfaces, key G), with M2.5.1.2.1 runtime box-dimension refresh | Implemented, accepted and merged (PR #18); explicitly authorized increment, not a physics milestone; its tyre-surface and visual-size box views were replaced in M2.5.2 |
| M2.5.2 Motorcycle collision geometry and basic controls (oriented-box ground contacts for chassis, steering assembly, fork slider and swingarm through the generic contact; wheels keep tyre contact only; estimated per-part masses; direct throttle / brake / steering inputs replacing the test torque toggles; wireframe of the physical boxes) | Implemented, accepted and merged (PR #19) |
| M2.5.3 Distributed finite-width tire contact patch (per-wheel patch constraint with compliant sample normal support, aggregate contact state for the existing tyre model, front/rear independence, builder integration, debug view, scene diagnostics) | Complete and accepted by the user. Stages A–D merged (PR #20, #21, #25, #26); Stage E merged (PR #27) |
| M2.5.4 Runtime performance optimization (profiling baseline, then physics-preserving optimization with a benchmark and equivalence gate per change) | In progress. Stage A (profiling only) accepted. Stage B (tire contact-patch sampling, E1 and E2) accepted, PR #28 merged. Stage C (solver iteration optimization) implemented and delivered for review in PR #29, not accepted. Stage D: not authorized |
| Further tire/rolling interaction (listed earlier as M2.5.4; scope to be defined by the user) | Not started — not authorized |
| M2.6 Powertrain interaction (engine, clutch, gearbox, final drive) | Not started — not authorized |
| Integrated M2 validation | Not started — not authorized |

M2.5.4 stages, in the order the user assigned them:
- Stage A — profiling-only baseline: accepted (no code change).
- Stage B — tire contact-patch performance: E1 and E2 retained; merged as PR #28 (acceptance as stated by the user in the Stage C assignment); E3 closed without implementation (expected gain within benchmark noise); E4 proposed, not authorized.
- Stage C — Solver iteration optimization (existing `ConstraintRow` processing, solver iteration loops and dispatch; it adds no physics substeps and does not change the fixed simulation timestep): implemented locally and delivered for user review on branch `m2/solver-iteration-optimization` (retained: C2 inlined `solve()`, C3 inlined `solve_split()`; rejected: S1); **not accepted** — acceptance is the user's decision. Stage D and further stages: not authorized, scope defined by the user.

After M2.5.4 the remaining M2 work is the rows after it in the table; their scope is the user's decision. A milestone or stage listed here is **not** authorization to start it:
work begins only on an explicit user assignment (`AGENTS.md`). M2 stays in progress and is complete only when the user accepts it against the objective above.

## Later phases (outline only; not planned in detail)
- M3 — Rider: articulated rider bodies, joint limits, muscle actuators, grips/seat/pegs. Needs M1 and M2 interfaces.
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
