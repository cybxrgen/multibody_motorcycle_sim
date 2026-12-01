# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4.1 — Steering motor release and free-response correction: neutral steering input must release the steering hinge motor instead of leaving a target-rate-0 velocity servo active; active steering unchanged; physical free-response tests; reconcile `PHASE_PLAN.md` (M2.5.4 Stages A–C accepted, PR #28 and #29 merged, D and E pending, M2.5.4 in progress). No solver, geometry, PID, return-spring or rider work.

## 2. Git observation at delivery
- VERIFIED: base = `main` `dedbcb89782088935ad65ad8a39c8c46f803fc75` (merge of PR #29), clean working tree at start. Work on local branch `m2/steering-motor-release`; one local commit (hash in the delivery report, not in this file). Nothing pushed, no PR, no merge.

## 3. What was done
- VERIFIED root cause: `MotorcycleControls.apply_forces()` set `motor_enabled = true`, `motor_target_speed = steering * max_rate`, `motor_max_torque = cap` at every step, also for `steering == 0`; the hinge solver treats that as an active velocity row (bounded by the cap), i.e. a rate lock. `release_motor()` existed but was only used at teardown. No other code re-enables the motor.
- VERIFIED fix: `steering != 0.0` keeps the previous command; `steering == 0.0` calls `release_motor()` (disabled, target 0, cap 0). The input path has no dead zone or filter (validated values; keyboard mapping yields exactly 0.0), so exact zero is the existing neutral and no hysteresis was added. Hinge solver, geometry, limits and parameters untouched.
- VERIFIED tests (`Tests/test_motorcycle_controls.gd`): active command mapping (both signs, fractions, cap kept); neutral releases, repeated neutral never re-enables, active→neutral releases at the next update; physical free response in zero gravity without ground: same steering-axis torque (2 N m) on a released hinge, a never-enabled twin and a motor-on-target-0 negative control — released equals never-enabled, the servo holds the control; coasting after release and zero motor impulse under a disturbance; the angular limit holds a released hinge pushed with 30 N m. The 4 tests that target the change fail against the old `apply_forces()`.
- VERIFIED fixture change: `test_motorcycle_tire_patch_integration.gd::test_d11` upright check moved from 240 to 60 steps, tolerance unchanged (reason in `TESTING.md` and inline): freed steering lets the riderless machine steer into its own fall by step 240.
- Docs: `PHASE_PLAN.md` (reconciled), `PROJECT_STATE.md`, `PHYSICS_CONVENTIONS.md`, `TESTING.md`, scene header comment in `Scenes/motorcycle_test.gd`, this file.

## 4. Verification (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless)
- VERIFIED: fresh `godot --headless --path . --import` exit 0, 0 error/warning lines.
- VERIFIED: `godot --headless --path . --script res://Tests/run_tests.gd -- --report=<file>` -> 683 passed, 0 failed, 0 skipped (20360 checks), exit 0. (First full run before the d11 fixture change: 682 passed, 1 failed — d11, which passes on the base commit.)
- VERIFIED: scene smoke runs `res://Scenes/{simulation_test,main,motorcycle_test}.tscn --quit-after 240`: exit 0, 0 error/warning lines. `git diff --check` clean.
- NOT performed: interactive validation (no display); headless tests do not show interactive feel.

## 5. Known limitations
The released steering lets the riderless machine steer into its own fall (expected; not a stability feature). No self-centering is added or claimed. Only exact-zero input counts as neutral.

## 6. Next action
Await the user's review. The agent does not push, merge or mark M2.5.4.1 accepted; Stages D and E need separate explicit assignments.
