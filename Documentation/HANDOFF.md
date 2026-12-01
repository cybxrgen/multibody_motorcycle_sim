# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
M2.5.4.3: a real-time debug HUD (rendered FPS and frame time, hidden by default), an orbit-follow camera and a large grid floor for `Scenes/motorcycle_test.tscn`. Presentation and diagnostics only: no physics, solver, timestep, tyre, input-semantics or recorder change, no optimization.

## 2. Git observation at delivery
- VERIFIED: branch `m2/runtime-debug-interface`, base = `main` `e7baa07196f5e59808540764e053af42cf12a23b` (merge of PR #32). The branch held uncommitted work from an earlier session of this assignment (a modified `Scenes/motorcycle_test.gd` and new HUD, camera, grid and test files); it was reviewed, completed and committed as one local commit. The agent commit hash is in the final report (a commit cannot contain its own hash). Nothing pushed, no PR, nothing merged.
- REPORTED: PR #31 (recorder) and PR #32 (resolution) are merged, as stated in the assignment; the local clone is shallow (one commit), so this was not re-confirmed from history. The recorder sources are present in the base tree.

## 3. What was done
- VERIFIED (code and tests): `Simulation/Debug/debug_hud.gd` (F1 show/hide, F2 compact/expanded, own wall-clock frame measurement, 120-sample ring buffer, configured physics dt and steps/frame labelled separately, mouse-transparent), `Simulation/Presentation/orbit_follow_camera.gd` (follows the interpolated published chassis position, left-drag orbit, wheel zoom, Home reset, clamped pitch and distance, render-delta smoothing), `Simulation/Presentation/grid_floor.gd` (one 400 m quad with a procedural shader; visual only), wiring in `Scenes/motorcycle_test.gd`, and `Tests/test_runtime_debug_interface.gd` (18 tests). The old ground slab visual proxy was removed; the physical ground, bodies, joints, tyre and contact parameters are untouched (`git diff` shows no change under `Simulation/Core`, `Simulation/Solver` or `Simulation/Motorcycle`).
- Correction made in this session: one test expected 8 simulated bodies (a guess); the assembly has 7 (ground, chassis, steering, fork slider, swingarm, two wheels), unchanged from the base. A vacuous `or true` check was replaced by a real step-count check.
- Documentation: `PROJECT_STATE.md`, `PHASE_PLAN.md`, `TESTING.md` (new "Key bindings" and M2.5.4.3 sections), `ARCHITECTURE.md`, this file. M2.5.4.2 is now recorded as merged (REPORTED from the assignment). No other milestone or M2.5.4 stage status was changed.

## 4. Verification
- VERIFIED: fresh `--import` exit 0; full suite 734 passed, 0 failed, 0 skipped (20920 checks), exit 0, 0 `SCRIPT ERROR`/`WARNING` lines (baseline on unchanged `main`: 716 passed). Headless 240-frame smoke runs of `simulation_test`, `main` and `motorcycle_test` exit 0 with 0 error/warning lines. Main scene in `project.godot` is still `res://Scenes/motorcycle_test.tscn`.
- VERIFIED (level 3, software rendering only, `xvfb-run` + llvmpipe Vulkan, 1920x1080, scripted key delivery): default view without a HUD panel; F1/F2 panel states; grid with minor/major/axis lines; orbit, zoom and Home reset; focus equal to the chassis position after the fall. Frame time about 88 ms/frame on this branch vs about 97 on `main` (same renderer, 2 alternating pairs); HUD state differences within noise. Not GPU numbers.
- UNVERIFIED: a real GPU and display, real keyboard and mouse input (mouse drag only via synthesized events in tests), an actual interactive F9/F10 recording in this increment, throttle/brake/steer behaviour by hand (covered by existing tests that still pass), the camera while driving at speed.

## 5. Next action
Await the owner's review of M2.5.4.3. A short look on a real display (F1/F2, mouse orbit, Home, driving with W/A/D) is the most valuable remaining check. M2.5.4 Stages D and E remain pending and unauthorized (`PROJECT_STATE.md`, `PHASE_PLAN.md`).
