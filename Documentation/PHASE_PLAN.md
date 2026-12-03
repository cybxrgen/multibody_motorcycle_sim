# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).

## Current phase: M2 — Motorcycle (in progress)
**Objective:** build the motorcycle as independent rigid bodies coupled only through M1 joints and contacts: chassis, steering/fork, swingarm, wheels,
suspension, tire model and drivetrain. M1 (generic joints, contacts, split-impulse stabilization) is complete and accepted; its history is in Git.

**Current milestone: M2.5.4 — Runtime performance optimization (physics-preserving), in progress.**
- **Active work: Stage D1 — Interactive phase profiling** (instrumentation only: phase, constraint-class and per-wheel step timers in the interactive JSONL recording, validator support, exact commit in the session metadata; no physics or solver change). Status: implemented; PR #36 is under owner review, and the review corrections for build-commit attribution (Git metadata before the build stamp) and profiling clock / resolution validation are being addressed. D1 is **not accepted** until the owner accepts it. Details: `PROJECT_STATE.md`, `TESTING.md` ("Phase profiling").
- **Immediate next action after D1 acceptance:** the owner captures at least three comparable interactive profiling recordings (procedure in `TESTING.md`) and provides them. Nothing else starts before that.
- **Remaining Stage D work (pending, not started, not authorized):** D2 bottleneck analysis of the owner's recordings and D3 optimization of what D2 identifies (each change benchmark- and equivalence-gated). No further D sub-stages are defined in the project documentation yet.
- **Stage E — regression and acceptance:** pending. M2.5.4 as a whole stays in progress until the user accepts it.
- Completed M2.5.4 stages (A, B, C) and sub-increments (M2.5.4.1 to M2.5.4.5) are recorded in the milestone table below and in Git, not repeated here.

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
| M2.5.4 Runtime performance optimization (profiling baseline, then physics-preserving optimization with a benchmark and equivalence gate per change) | In progress. Stage A (baseline profiling) accepted. Stage B (tire contact-patch optimization, E1 and E2) accepted, PR #28 merged. Stage C (solver iteration optimization) accepted, PR #29 merged. Stage D (integrated optimization): D1 (interactive phase profiling) implemented, PR #36 under owner review, not accepted; D2 and D3 pending. Stage E (regression and acceptance) pending |
| M2.5.4.1 Steering motor release and free-response correction (neutral steering input releases the hinge motor; focused correction within M2.5.4, not a stage) | Accepted and merged (PR #30) |
| M2.5.4.2 Interactive runtime performance recorder and JSONL logging (observability increment within M2.5.4, not a stage; no physics change) | Accepted and merged (PR #31, REPORTED by the M2.5.4.3 assignment) |
| M2.5.4.3 Real-time debug HUD (rendered FPS / frame time), orbit-follow camera and large grid floor (presentation increment within M2.5.4, not a stage; no physics change) | Merged (PR #33; acceptance not recorded here) |
| M2.5.4.4 Steering test facility: Disabled / Manual / Steering angle modes with a generic PID (temporary experimentation facility within M2.5.4, not a stage; every mode acts only through the existing hinge motor; no physics change) | Accepted and merged (PR #34; merge VERIFIED in Git, acceptance REPORTED by the project owner) |
| M2.5.4.5 Interactive validation of the diagnostics and control tools (within M2.5.4, not a stage; steering-mode recording and JSONL validator, no physics change) | Accepted and merged (PR #35; merge VERIFIED in Git, acceptance REPORTED by the project owner; the owner's interactive checks are REPORTED, not performed by the agent) |
| Further tire/rolling interaction (listed earlier as M2.5.4; scope to be defined by the user) | Not started — not authorized |
| M2.6 Powertrain interaction (engine, clutch, gearbox, final drive) | Not started — not authorized |
| Integrated M2 validation | Not started — not authorized |

M2.5.4 stages, in the order the user assigned them:
- Stage A — baseline profiling: accepted (profiling only, no code change).
- Stage B — tire contact-patch optimization: accepted, PR #28 merged; E1 and E2 retained; E3 closed without implementation (expected gain within benchmark noise); E4 proposed, not authorized.
- Stage C — solver iteration optimization (existing `ConstraintRow` processing, solver iteration loops and dispatch; no physics substeps, fixed timestep unchanged): accepted, PR #29 merged (retained: C2 inlined `solve()`, C3 inlined `solve_split()`; rejected: S1).
- Stage D — integrated optimization: in progress, not accepted. D1 interactive phase profiling: PR #36 under owner review. D2 bottleneck analysis and D3 optimization: pending, not authorized.
- Stage E — regression and acceptance: pending.

After M2.5.4 the remaining M2 work is the rows after it in the table; their scope is the user's decision. A milestone or stage listed here is **not** authorization to start it:
work begins only on an explicit user assignment (`AGENTS.md`). M2 stays in progress and is complete only when the user accepts it against the objective above.

## Later phases (outline only; not planned in detail)
- M3 — Rider: articulated rider bodies, joint limits, muscle actuators, grips/seat/pegs. Needs M1 and M2 interfaces.
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
