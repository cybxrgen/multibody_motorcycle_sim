# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).

## Current phase: M2 — Motorcycle (in progress)
**Objective:** build the motorcycle as independent rigid bodies coupled only through M1 joints and contacts: chassis, steering/fork, swingarm, wheels,
suspension, tire model and drivetrain. M1 (generic joints, contacts, split-impulse stabilization) is complete and accepted; its history is in Git.

**Current milestone: M2.5.4 — Runtime performance optimization (physics-preserving), in progress. Stage A (baseline profiling) is accepted; Stage B (tire contact-patch optimization, E1 and E2) is accepted and merged as PR #28; Stage C (solver iteration optimization) is accepted and merged as PR #29; Stage D (integrated optimization) and Stage E (regression and acceptance) are pending. M2.5.4.1 (steering motor release) is accepted and merged (PR #30); M2.5.4.2 (interactive runtime performance recorder and JSONL logging) is accepted and merged (PR #31, as stated in the M2.5.4.3 assignment; REPORTED); M2.5.4.3 (real-time debug HUD, orbit-follow camera, large grid floor) was a focused presentation increment merged as PR #33; M2.5.4.4 (generic PID test controller with selectable modes) is the current focused experimentation increment within the M2.5.4 work.**
- **Completed:** M2.5.3 (distributed finite-width tire contact patch) is complete and accepted by the user (stated in the M2.5.4 assignments); its Stages A–D and Stage E are merged (Stage E as PR #27). M2.5.4 Stage A produced a profiling baseline and no code change.
- **Stage B (accepted, merged as PR #28):** two independent optimizations of the tyre sampling path, each retained only after its own benchmark gate — E1, loop invariants hoisted out of `TirePatchSampler.sample()`; E2, `TirePatchSampler.sample_compressed()` used by `TirePatchNormalSupport._update_rows()` so that no per-sample record is built for samples that cannot become rows. Both are bit-identical to the M2.5.3 implementation; results and method: `PROJECT_STATE.md` and `TESTING.md`. E3 (row-building loop) was investigated and closed without implementation; E4 (sampler traversal) is only proposed.
- **Stage C (accepted, merged as PR #29):** solver iteration optimization of the existing `ConstraintRow` processing (retained C2 and C3, rejected S1; no physics substeps, fixed timestep unchanged); results: `PROJECT_STATE.md`.
- **M2.5.4.1 (focused correction, accepted, merged as PR #30):** neutral steering input releases the steering hinge motor (free hinge) instead of leaving a target-rate-0 velocity servo active; active steering is unchanged. It is not a PID controller, not a steering-return model and not a performance stage; it does not change the scope of Stages A–E.
- **M2.5.4.2 (focused observability increment, accepted and merged as PR #31 per the M2.5.4.3 assignment; REPORTED, the local clone is shallow):** an interactive runtime performance recorder (F9 start / F10 stop in `motorcycle_test`) writing a versioned JSON Lines file under `user://logs/` with session metadata, per-frame records and per-fixed-step records (consumed inputs, timing, motorcycle state). It is measurement only: no physics optimization, no debug overlay (M2.5.4.3), no PID, no input redesign; it does not change the scope of Stages A–E. Details: `PROJECT_STATE.md`, `TESTING.md`.
- **M2.5.4.3 (focused presentation increment, merged into `main` as PR #33, VERIFIED in the Git history; acceptance by the user is not recorded here):** a hidden-by-default debug HUD with rendered FPS and frame time (F1 show/hide, F2 compact/expanded), an orbit-follow camera (mouse drag orbit, wheel zoom, Home reset) and a large shader grid floor replacing the ground slab visual. Presentation and diagnostics only: no physics, solver, timestep, tyre, input-semantics or recorder change, no performance optimization; it does not change the scope of Stages A–E. (The PR #32 resolution change is already in the base.) Details: `PROJECT_STATE.md`, `TESTING.md`, `ARCHITECTURE.md`.
- **M2.5.4.4 (focused experimentation increment, current assignment, delivered for user review; not accepted):** a reusable generic PID controller and a TEMPORARY steering test facility with three explicit operating modes on the existing steering hinge motor: Disabled (no steering command), Manual (the unchanged manual steering, default) and Steering angle (the PID), with the F3 test panel. The PR #34 review follow-up restored Manual as a distinct mode, removed the Target Lean mode with all chassis-lean measurement and feedback, and removed every direct chassis / steering-body torque path. No rider control, countersteering behaviour or automatic balancing, no speed or yaw mode (no drivetrain), no physics, tyre, solver or timestep change, no performance optimization; it does not change the scope or status of Stages A–E. Details: `PROJECT_STATE.md`, `TESTING.md`, `ARCHITECTURE.md`.
- **M2.5.4.5 (Interactive validation of the diagnostics and control tools; in progress, not accepted):** its first focused sub-increment, steering-mode state in the runtime recording (schema version 2) with a JSONL validator and synthetic fixtures, is delivered for user review. Observability only (no controller, PID, physics, solver or timing change). Not done: the interactive validation itself, which needs a real recording captured by the owner and the owner's own interactive checks. Details: `PROJECT_STATE.md`, `TESTING.md`, `ARCHITECTURE.md`.
- **Remaining:** Stage D (integrated optimization) and Stage E (regression and acceptance) are pending; neither has been completed or accepted. E4 and any other stage need a separate explicit assignment; none is authorized.
- **Next authorized work boundary:** M2.5.4.4 and the M2.5.4.5 sub-increment described above only. Nothing further starts without an explicit user assignment.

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
| M2.5.4 Runtime performance optimization (profiling baseline, then physics-preserving optimization with a benchmark and equivalence gate per change) | In progress. Stage A (baseline profiling) accepted. Stage B (tire contact-patch optimization, E1 and E2) accepted, PR #28 merged. Stage C (solver iteration optimization) accepted, PR #29 merged. Stage D (integrated optimization) pending. Stage E (regression and acceptance) pending |
| M2.5.4.1 Steering motor release and free-response correction (neutral steering input releases the hinge motor; focused correction within M2.5.4, not a stage) | Accepted and merged (PR #30) |
| M2.5.4.2 Interactive runtime performance recorder and JSONL logging (observability increment within M2.5.4, not a stage; no physics change) | Accepted and merged (PR #31, REPORTED by the M2.5.4.3 assignment) |
| M2.5.4.3 Real-time debug HUD (rendered FPS / frame time), orbit-follow camera and large grid floor (presentation increment within M2.5.4, not a stage; no physics change) | Merged (PR #33) |
| M2.5.4.4 Steering test facility: Disabled / Manual / Steering angle modes with a generic PID (temporary experimentation facility within M2.5.4, not a stage; every mode acts only through the existing hinge motor; no physics change) | Current focused assignment; delivered for user review, not accepted |
| M2.5.4.5 Interactive validation of the diagnostics and control tools (within M2.5.4, not a stage; first sub-increment: steering-mode recording and JSONL validator, no physics change) | In progress; the sub-increment is delivered for user review, the interactive validation (real recording, owner's checks) is pending; not accepted |
| Further tire/rolling interaction (listed earlier as M2.5.4; scope to be defined by the user) | Not started — not authorized |
| M2.6 Powertrain interaction (engine, clutch, gearbox, final drive) | Not started — not authorized |
| Integrated M2 validation | Not started — not authorized |

M2.5.4 stages, in the order the user assigned them:
- Stage A — baseline profiling: accepted (profiling only, no code change).
- Stage B — tire contact-patch optimization: accepted, PR #28 merged; E1 and E2 retained; E3 closed without implementation (expected gain within benchmark noise); E4 proposed, not authorized.
- Stage C — solver iteration optimization (existing `ConstraintRow` processing, solver iteration loops and dispatch; it adds no physics substeps and does not change the fixed simulation timestep): accepted, PR #29 merged (retained: C2 inlined `solve()`, C3 inlined `solve_split()`; rejected: S1).
- Stage D — integrated optimization: pending, not completed and not accepted.
- Stage E — regression and acceptance: pending, not completed and not accepted. M2.5.4 as a whole stays in progress until the user accepts it.

After M2.5.4 the remaining M2 work is the rows after it in the table; their scope is the user's decision. A milestone or stage listed here is **not** authorization to start it:
work begins only on an explicit user assignment (`AGENTS.md`). M2 stays in progress and is complete only when the user accepts it against the objective above.

## Later phases (outline only; not planned in detail)
- M3 — Rider: articulated rider bodies, joint limits, muscle actuators, grips/seat/pegs. Needs M1 and M2 interfaces.
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
