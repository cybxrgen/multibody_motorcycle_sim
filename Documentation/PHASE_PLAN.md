# Phase Plan

**Authoritative for:** the one current development phase, the one current milestone, the remaining work in this phase, and the next-phase objective.
**Belongs elsewhere:** what exists today and verified results → `PROJECT_STATE.md`; the last assignment's report → `HANDOFF.md`;
design → `ARCHITECTURE.md`. Completed phases and past milestones live only in Git history; do not archive them here.
**Update when:** a milestone's status changes. When a phase completes, **replace** this document's content with the next phase's plan.
A milestone being listed here is **not** authorization to start it: work begins only on an explicit user assignment (`AGENTS.md`).
Completed milestones, stages and sub-increments are recorded in Git, not in this document.

## Current phase: M2 — Motorcycle (in progress)
**Objective:** build the motorcycle as independent rigid bodies coupled only through M1 joints and contacts: chassis, steering/fork, swingarm, wheels,
suspension, tire model and drivetrain. M1 (generic joints, contacts, split-impulse stabilization) is complete and accepted; its history is in Git.

**Current milestone: M2.5.4 — Runtime performance optimization (physics-preserving), in progress.**
- **Active work: Stage D2 — Interactive profile analysis (analysis and planning only), delivered for owner review.** Stage D1 (interactive phase profiling) is accepted. The three owner recordings were analysed: riding steps run at about 86 % of the 120 Hz step budget (profiled), while high box-contact-workload steps (timing proxy; inferred mostly motorcycle down) cause most over-budget steps. Findings, source trace, ranked D3 candidates and validation requirements: `PROFILE_ANALYSIS_D2.md`. D2 is not complete until the owner has reviewed that report; no simulation code was changed.
- **Immediate next action:** owner review of `PROFILE_ANALYSIS_D2.md`. Nothing else starts before that.
- **Remaining Stage D work (pending, not started, not authorized):** D3 optimization of the candidates the owner accepts from the D2 report (each change benchmark- and equivalence-gated, one isolated change at a time). No D4 or later sub-stage is currently defined; D3 is the next stage.
- **Stage E — regression and acceptance:** pending. M2.5.4 as a whole stays in progress until the user accepts it.

What exists and how it was verified: `PROJECT_STATE.md`.

## Later phases (outline only; not planned in detail)
- M3 — Rider: articulated rider bodies, joint limits, muscle actuators, grips/seat/pegs. Needs M1 and M2 interfaces.
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
