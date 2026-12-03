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
- **Active work: Stage D1 — Interactive phase profiling** (instrumentation only: phase, constraint-class and per-wheel step timers in the interactive JSONL recording, validator support, exact commit in the session metadata; no physics or solver change). Status: implemented, including the review corrections for build-commit attribution (Git metadata before the build stamp) and profiling clock / resolution validation (commit `04c2524738150e7326b01fe0c9e261ea9e6e4965`); PR #36 is awaiting owner review and acceptance. D1 is **not accepted** until the owner accepts it. Details: `PROJECT_STATE.md`, `TESTING.md` ("Phase profiling").
- **Immediate next action after D1 acceptance:** the owner captures at least three comparable interactive profiling recordings (procedure in `TESTING.md`) and provides them for D2 analysis. Nothing else starts before that.
- **Remaining Stage D work (pending, not started, not authorized):** D2 bottleneck analysis of the owner's recordings and D3 optimization of what D2 identifies (each change benchmark- and equivalence-gated). No further D sub-stages are defined in the project documentation yet.
- **Stage E — regression and acceptance:** pending. M2.5.4 as a whole stays in progress until the user accepts it.

What exists and how it was verified: `PROJECT_STATE.md`.

## Later phases (outline only; not planned in detail)
- M3 — Rider: articulated rider bodies, joint limits, muscle actuators, grips/seat/pegs. Needs M1 and M2 interfaces.
- M4 — Control: controller layers (intent → rider controller → PD/PID joints), procedural animation, IK. Needs M3.
