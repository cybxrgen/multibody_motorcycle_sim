# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4.5 sub-increment: steering-mode state recording and JSONL validation. Make the runtime recorder identify which steering mode (Disabled / Manual / Steering angle) produced each sample, the hinge motor state and the PID state, record mode transitions, and deliver a validator, a synthetic fixture and documentation. Out of scope and not done: any controller, PID, physics, tyre, solver or timestep change, new modes, HUD or camera work, and the interactive validation itself (it needs the owner's real recording).

## 2. Git observation at delivery
- VERIFIED: local branch `m2/steering-mode-recording`, created from local `main` at `7113c43` (merge of PR #34), clean tree at the start. The work is ONE new local commit on that base (its hash is in the final report; a commit cannot contain its own hash). Nothing pushed, no PR created, nothing merged, no review submitted.

## 3. What was done
- `MotorcycleControls`: a `mode_changed` signal (emitted only for an actual change) and write-only `last_applied_*` snapshots of the consumed mode, the hinge motor command and the PID update, written at the end of `apply_forces()`. No control calculation changed.
- `MotorcycleTelemetryProbe`: per-step `steering` {mode, motor, pid} from those snapshots (`null` when the controls were not evaluated), `steering_mode_change` and `steering_pid_config` events through the recorder buffer, a `controller.steering` block in the session record. `RuntimeRecorder`: `SCHEMA_VERSION` 1 -> 2 (additive); buffering, retry and failure accounting untouched.
- `Simulation/Debug/steering_jsonl_validator.gd` and the CLI `Tools/validate_steering_jsonl.gd` (exit 0 valid / 1 invalid / 2 usage or unreadable); synthetic fixtures `Tests/fixtures/steering_modes_synthetic*.jsonl` (valid, malformed, invalid).
- Tests: `test_steering_state_recording.gd` (15), `test_steering_jsonl_validator.gd` (11). Documentation: `TESTING.md` (schema, units, validator procedure, limits), `ARCHITECTURE.md`, `PROJECT_STATE.md`, `PHASE_PLAN.md` (M2.5.4.5 row, in progress).

## 4. Verification
- VERIFIED (Godot 4.7.stable.official.5b4e0cb0f, headless, no GPU, not CI): baseline on the unchanged base 784 passed (21921 checks); final suite **810 passed, 0 failed, 0 skipped (22640 checks)**, exit 0, 0 script/parse error lines; fresh import exit 0; the three scene smoke runs exit 0 with no error or warning lines; the validator CLI exit statuses 0 / 1 / 1 / 2 / 2 on the valid, malformed, invalid, unreadable and no-argument cases (also asserted by a test through a second Godot process). Exact commands: `TESTING.md` (Commands) and the final report.
- VERIFIED (mutation check, each reverted): four deliberate source defects each failed 3-8 of the new tests.
- UNVERIFIED: any real interactive recording (none exists yet; the fixtures are synthetic), F9 / F10 with a display, and the recorder's size and overhead with the added data.

## 5. Next action
The owner records a real session (F9 / F10, switching through the three modes) and runs the validator on it (`TESTING.md`, "Validating the steering state of a recording"); only then can M2.5.4.5 interactive validation be judged. M2.5.4.5 is NOT complete or accepted. Stages D and E of M2.5.4, rider control, countersteering and balancing remain unauthorized.
