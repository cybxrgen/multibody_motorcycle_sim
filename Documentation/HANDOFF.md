# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
PR #33 review corrections (M2.5.4.3 follow-up), four findings: (1) F1 must hide all diagnostic overlays, F2 must not act while they are hidden; (2) replace the vacuous F9 assertion with a real, isolated F9/F10 recording test; (3) make the camera-follow assertion meaningful; (4) include manual N steps in the HUD steps/frame metric. No new milestone, no physics, recorder-format, grid or camera-behaviour change.

## 2. Git observation at delivery
- VERIFIED: local branch `m2/runtime-debug-interface`; the review corrections are `a7e7400` and a small F2 correction is one further local commit on top of it, both on top of the first M2.5.4.3 commit `fb77182e60a6d7514f1c76534af2e5bfa6c7fe12` (base of that one: `main` `e7baa07196f5e59808540764e053af42cf12a23b`); the latest commit hash is in the final report (a commit cannot contain its own hash). Nothing pushed, no PR touched, nothing merged. Whether PR #33 carries `fb77182` or a differently-hashed application of its patch is not known to the agent (REPORTED by the assignment only); the follow-up patch is relative to `fb77182`.

## 3. What was done
- Finding 1 (VERIFIED by tests, mutation checks and a scripted run): `Scenes/motorcycle_test.gd` splits the former single label into `_label` (compact help/status, 4 lines: controls, overlay keys, recorder status, F1/F2/Home hint; always visible) and `_diag_label` (all former telemetry: overlay report, joints, fork, tyre contacts, box contacts, controls values, model note, marker legend, plus the P-sample legend moved from the help line; visible and built only while the HUD is visible). F1 controls the HUD panel and `_diag_label` together. `DebugHud.toggle_expanded()` returns at once while hidden; the expanded preference is kept and re-applied on show. No telemetry value was removed. Corrected afterwards on the owner's instruction: F1 shows/hides both, and F2 expands/collapses BOTH (compact telemetry = the simulation summary lines from the debug overlay; expanded = all former telemetry).
- Finding 2: the vacuous assertion is replaced by `test_scene_f9_and_f10_start_and_finalize_a_real_recording_in_an_isolated_directory` (private `user://` directory via `recorder.log_dir`, strict state checks, file content, directory removed). The former assertion made the old test write into the real `user://logs`: two such files from this agent's earlier runs were found in the sandbox's user data and deleted; the suite now leaves none.
- Finding 3: the follow assertion is replaced by a deterministic paused-scene displacement (25 m) compared with the analytic exponential follow (one frame exactly, 60 frames within 0.02 m).
- Finding 4: `_manual_steps` accumulator, incremented only when `world.step()` returns true, added to the `advance()` count in `_process`, cleared there and in `_build_scenario()` (reset). Covered: running, paused with 0 / 1 / 3 N presses in one frame, N while running, a refused step (numerical-fault state), reset, resume.
- Tests: 21 in `Tests/test_runtime_debug_interface.gd` (was 18). Documentation updated only where behaviour or test procedure changed: `PROJECT_STATE.md`, `TESTING.md`, `ARCHITECTURE.md`, this file.

## 4. Verification
- VERIFIED: fresh `--import` exit 0 (0 error/warning lines); full suite 737 passed, 0 failed, 0 skipped (20992 checks), exit 0, run twice, leaving no recording or temp directory; headless 240-frame smoke runs of `simulation_test`, `main`, `motorcycle_test` exit 0 with 0 error/warning lines.
- VERIFIED, mutation checks (each break makes exactly the intended test fail, scene restored byte for byte): camera follow disabled, camera not following only while paused, F9 no-op, F10 no-op, manual steps not counted, telemetry label always visible, reset not clearing the manual count.
- VERIFIED (scripted, real input path `Input.parse_input_event`, xvfb + llvmpipe software Vulkan, 1920x1080; 21 of 21 checks): startup without diagnostics; F2 ignored while hidden; F1 shows panel and telemetry; F2 expands; F1 hides all; Space, N (1 and 3 presses in one frame reported as steps/frame 1 / 3), resume; F9/F10 into a private directory with an end record; W/A and S/D reach the controls; mouse drag orbit, wheel zoom, Home reset; the camera follows a chassis displaced by 25 m and converges; R resets the world and snaps the camera. Screenshots looked at: compact startup, F1 on, F2 expanded.
- UNVERIFIED: a physical keyboard and mouse, a real GPU and display, a human interactive session, driving behaviour beyond the input values reaching the controls, the grid and physical ground (not touched by this change; the existing ground/grid tests pass).

## 5. Next action
Await the owner's review of the follow-up. A short human check on a real display is still the most valuable remaining step. M2.5.4 Stages D and E remain pending and unauthorized (`PROJECT_STATE.md`, `PHASE_PLAN.md`).
