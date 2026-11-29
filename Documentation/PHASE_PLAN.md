# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).

## Current phase: M2 — Motorcycle (in progress)
**Objective:** build the motorcycle as independent rigid bodies coupled only through M1 joints and contacts: chassis, steering/fork, swingarm, wheels,
suspension, tire model and drivetrain. M1 (generic joints, contacts, split-impulse stabilization) is complete and accepted; its history is in Git.

**Current milestone: M2.5.3 — Distributed finite-width tire contact patch. Implementation delivered through Stages A–E; formal milestone acceptance is pending (user decision).**
- **Completed:** M2.5.2 (merged, PR #19). M2.5.3 Stages A–D are merged and accepted: Stage A, deterministic finite-width tyre surface sampling (PR #20); Stage B, area-weighted compliant normal support (PR #21); Stage C, tyre-force integration on the patch (PR #25; PR #23 and PR #24 were closed without merging); Stage D, motorcycle builder integration with transactional registration, the patch debug view and the scene diagnostics correction (PR #26). Stage E, regression, documentation and final reconciliation, is delivered in PR #27 and awaits review and merge; it adds no physics.
- **Result:** every wheel with a `MotorcycleTirePatchSpec` carries its own distributed finite-width contact patch (`TirePatchNormalSupport`) instead of the one-point contact; a wheel without a specification keeps the legacy one-point contact. Not part of M2.5.3 and not started: relaxation length, empirical tyre models, drivetrain, rider, controllers, any roll-stability model.
- **Remaining in M2.5.3:** the review and merge of PR #27 (Stage E), then the user's formal acceptance of the milestone. Implementation delivery, PR merge and acceptance are separate facts.
- **Next authorized work boundary:** none until the user decides on M2.5.3 acceptance and assigns further work (the rows after M2.5.3 below). Nothing further starts without an explicit user assignment.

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
| M2.5.3 Distributed finite-width tire contact patch (per-wheel patch constraint with compliant sample normal support, aggregate contact state for the existing tyre model, front/rear independence, builder integration, debug view, scene diagnostics) | Implementation delivered (Stages A–E); formal acceptance pending. Stages A–D merged and accepted (PR #20, #21, #25, #26); Stage E delivered in PR #27, awaiting review and merge |
| Further tire/rolling interaction (listed earlier as M2.5.4; scope to be defined by the user) | Not started — not authorized |
| M2.6 Powertrain interaction (engine, clutch, gearbox, final drive) | Not started — not authorized |
| Integrated M2 validation | Not started — not authorized |

Remaining work in M2.5.3, in the established order:
- Stage A — deterministic finite-width tyre surface sampling: merged and accepted (PR #20).
- Stage B — area-weighted compliant normal support: merged and accepted (PR #21).
- Stage C — tyre-force integration: merged and accepted (PR #25; PR #23 and PR #24 were closed without merging).
- Stage D — motorcycle builder integration and transactional registration: merged and accepted (PR #26).
- Stage E — regression, documentation and final reconciliation: delivered in PR #27 (documentation and scene-header reconciliation, no physics change); awaiting review and merge.

After M2.5.3 the remaining M2 work is the rows after it in the table; their scope is the user's decision. A milestone or stage listed here is **not** authorization to start it:
work begins only on an explicit user assignment (`AGENTS.md`). M2 stays in progress and is complete only when the user accepts it against the objective above.

## Later phases (outline only; not planned in detail)
- M3 — Rider: articulated rider bodies, joint limits, muscle actuators, grips/seat/pegs. Needs M1 and M2 interfaces.
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
