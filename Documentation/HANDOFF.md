# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4.4 follow-up (same PR #34 branch): a TARGET_LEAN PID mode (A/D select a target lean angle; countersteering by PID torque on the existing hinge only, no external balancing), the Manual mode removed (it equalled Disabled) and the F3 panel converted to sliders. M2.5.4.4: a generic PID test controller with selectable modes, as a temporary interactive experiment on the existing physical actuators. No rider model, balancing, chassis force/torque, speed mode or physics change.

## 2. Git observation at delivery
- VERIFIED: local branch `m2/pid-test-controller`, one local commit on `main` `a2ba5b7` (merge of PR #33). Nothing pushed, no PR, nothing merged. The commit hash is in the final report (a commit cannot contain its own hash).

## 3. What was done
- Generic `Simulation/Control/pid_controller.gd` (documented conventions: error sign, derivative on the measurement, conditional-integration plus clamp anti-windup, invalid input handling, checkpoint/rollback).
- `MotorcycleControls.Mode` DISABLED / STEERING_ANGLE / TARGET_LEAN (TARGET_LEAN: `lean_pid`, torque pair on the hinge, see ARCHITECTURE.md); the closed loop commands only the steering hinge motor (setpoint and measurement: hinge angle in rad, output: motor rate in rad/s within the spec rate limit, unchanged torque cap and hinge limits), once per fixed step. Manual steering is ignored while the PID owns the hinge; neutral/leaving releases the motor.
- `SimForceProvider.step_aborted()` hook called by `SimWorld._abort_step`, so an aborted step rolls the PID back (the only generic lifecycle change).
- Scene: F3 opens a window-like PID panel (`Simulation/Debug/pid_panel.gd`; mode, sliders for setpoint / max lean / lean rate / gains / torque limit, reset, readouts); the keyboard tuning keys and PID HUD text were removed in the follow-up. Recorder schema unchanged (does not record PID state). Stale "no PID" comments corrected.
- Documentation: `ARCHITECTURE.md`, `PROJECT_STATE.md`, `PHASE_PLAN.md`, `TESTING.md`, this file. `PHASE_PLAN.md` also now records M2.5.4.3 as merged (PR #33).

## 4. Verification
- VERIFIED: baseline 737 passed on `main`; with the change (PID panel included) 776 passed, 0 failed, 0 skipped (21589 checks); fresh import and three scene smoke runs clean; seven mutation checks each fail a new test (details `PROJECT_STATE.md`, `TESTING.md`).
- VERIFIED (software rendering, xvfb Vulkan llvmpipe, one screenshot): the panel layout at 1280x720 after fixing its default position. UNVERIFIED: a real display, a real mouse, performance overhead.

## 5. Next action
Await the owner's review. M2.5.4 Stages D and E remain pending and unauthorized. Recorder support for PID state and any further mode need a separate assignment.
