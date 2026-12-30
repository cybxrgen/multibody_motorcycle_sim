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
- **Active work: Stage D3 (measured optimization), in progress.** Stage D1 is accepted; Stage D2 (`PROFILE_ANALYSIS_D2.md`) is accepted and merged (PR #37). **D3-1 (skip inactive hinge rows) is accepted and merged (PR #38). D3-2 (one-sided static-ground update of the tyre normal rows) is accepted and merged (PR #39). D3-3 (reuse of the corner geometry in `BoxGroundContact.prepare()`) is accepted and merged (PR #40).** **D3-4 (fusing the tyre aggregate into the normal-row loop) was not faster, was not retained; its documentation is merged (PR #41).** **D3-5 (evidence study for conditional Candidates 5 and 6, no implementation) is delivered for owner review; not accepted** (`PROFILE_ANALYSIS_D2.md` section 16: Candidate 6 proposed for authorisation, Candidate 5 not requested now). Each D3 candidate is a separate, benchmark- and equivalence-gated change.
- **Immediate next action:** owner review of D3-5 and decision on Candidate 6; no implementation starts without that authorisation.
- **Stage E — regression and acceptance:** pending. M2.5.4 as a whole stays in progress until the user accepts it.

What exists and how it was verified: `PROJECT_STATE.md`.

## Later phases (outline only; not planned in detail)
- M3 — Rider: articulated rider bodies, joint limits, muscle actuators, grips/seat/pegs. Needs M1 and M2 interfaces.
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
