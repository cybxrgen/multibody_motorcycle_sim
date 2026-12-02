# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
Follow-up to PR #34 (M2.5.4.4, generic PID test controller), on the existing PR branch: (1) restore an explicit Manual operating mode distinct from Disabled; (2) remove Target Lean completely, with all chassis-lean measurement, target generation, feedback control and state; (3) remove every direct torque or force path on the chassis or the steering body; (4) keep the F3 panel and the Steering Angle PID mode on the existing steering hinge motor, updated to the three modes. Out of scope and not done: rider control, automatic balancing, tyre / solver / timestep / hinge / suspension changes, controller refactoring.

## 2. Git observation at delivery
- VERIFIED: local branch `m2/pid-test-controller`, checked out from the cloned remote branch `origin/m2/pid-test-controller` (PR #34 head `6bd543a`); PR base `main` `a2ba5b7` (merge of PR #33). The follow-up is ONE new local commit on top of `6bd543a` (the hash is in the final report; a commit cannot contain its own hash). Nothing pushed, no PR created, nothing merged, no review submitted. The five earlier branch commits (`9fd4019`, `5a0a74d`, `a168b6c`, `9b841e6`, `6bd543a`) were not rewritten.

## 3. What was done
- `MotorcycleControls.Mode` is `DISABLED` / `MANUAL` / `STEERING_ANGLE`, default `MANUAL` (the M2.5.2 / M2.5.4.1 steering behaviour unchanged). `DISABLED`: nobody commands the steering hinge motor (released every fixed step; the steering input is not used). `MANUAL`: A/D drive the hinge motor as before. `STEERING_ANGLE`: the generic PID commands the existing hinge motor (rate output within `max_steering_rate`, unchanged torque cap and hinge limits).
- Removed: `TARGET_LEAN`, `lean_pid`, `lean_angle_of()`, target slew and lean state, `_apply_target_lean()`, the equal-and-opposite chassis / steering-body `apply_torque()` pair, `last_steering_torque`, the `set_lean_*` API, `active_pid()`, the lean sliders / torque slider / lean readouts and the lean parts of the scene reset persistence and comments; the seven target-lean tests.
- Every mode change releases the motor and clears the PID; `reset_pid()` in `STEERING_ANGLE` now also releases the motor (the next step commands from a clean state). The generic `PidController` is unchanged.
- F3 panel kept: mode selector (Disabled / Manual / Steering angle (PID)), PID sliders (setpoint, Kp, Ki, Kd) shown only in Steering angle, reset, an authority line, and a hinge-motor state readout in every mode.
- Tests (`Tests/test_pid_modes.gd`, 34 tests): mode distinction, transitions and reset, no direct body actuation (behavioural and a source scan), no chassis-lean feedback (rigid-roll invariance, fall without a controller), panel / mode wiring and absence of lean controls and wording. Existing physical assertions were not weakened.
- Documentation: `ARCHITECTURE.md` (modes, actuator boundary, rejected Target Lean), `PROJECT_STATE.md`, `PHASE_PLAN.md`, `TESTING.md`, this file.

## 4. Verification
- VERIFIED (Godot 4.7.stable.official.5b4e0cb0f, headless, no GPU): suite on the unchanged PR head 783 passed, 0 failed, 0 skipped; after the follow-up 784 passed, 0 failed, 0 skipped (21921 checks), exit 0; fresh import exit 0; the three scene smoke runs exit 0 with no error or warning lines; a live-tree scripted run reached the controller through the real panel signals. Exact commands: `TESTING.md` (Commands) and the final report.
- VERIFIED (mutation check, reverted): a lean-dependent chassis torque in the Disabled branch fails two of the new tests.
- UNVERIFIED: a real display, keyboard or mouse; the visual layout of the changed panel (no screenshot); performance overhead.

## 5. Next action
Await the owner's review of PR #34. M2.5.4 Stages D and E remain pending and unauthorized. Recorder support for steering-mode state, rider control, countersteering and any balancing need separate assignments.
