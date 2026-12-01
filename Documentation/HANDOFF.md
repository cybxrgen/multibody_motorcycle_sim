# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
PR #31 follow-up (M2.5.4.2 recorder review findings): (A) rate-limit write retries after a failed write, (B) count every record attempted after the recorder entered FAILED, (C) make the consumed-input integration test distinguish consumed values from later-changed live controls. Narrow corrective work: no schema, simulation, input or scope change; no interactive validation.

## 2. Git observation at delivery
- VERIFIED: base = local branch `m2/runtime-performance-recorder` head `917f40f` (the M2.5.4.2 commit, on `main` `29f8db0`), clean working tree at start. Work on local branch `m2/runtime-recorder-review-fixes`; one local commit (hash in the delivery report, not in this file). Nothing pushed, no PR, no merge.

## 3. What was done
- VERIFIED A: `RuntimeRecorder` keeps a retry-pending state after a failed write; while pending, `_add()` makes no write attempt until `retry_interval_s` (new property, 1 s) has passed since the failure, even when the buffer is above `flush_record_threshold`; a successful flush clears it. While pending, reaching `max_buffer_records` enters FAILED without another write. The buffer bound is also enforced when no write has failed yet (a flush is attempted when the bound is reached). A `_now_usec()` clock seam serves the tests.
- VERIFIED B: in FAILED, `record_frame` / `record_step` / `record_event` add one to `records_dropped` and return (no serialization, buffering or I/O); the records buffered at the moment of failure are counted once by `_enter_failed()`.
- VERIFIED C: the consumed-input test overwrites the live controls after `apply_forces()` and before the record is written, in all 6 steps of one frame, and asserts the frame record reports the 6 steps; a negative-control probe that reads the live fields is shown to record the wrong values.
- Docs: `TESTING.md`, `PROJECT_STATE.md` (failure semantics, results), this file.

## 4. Verification (Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless, 1 vCPU)
- VERIFIED: fresh `--import` exit 0, 0 error/warning lines; full suite 714 passed, 0 failed, 0 skipped (20812 checks), exit 0 (709 before the follow-up); smoke runs of `simulation_test`, `main`, `motorcycle_test` (`--quit-after 240`) exit 0, 0 error/warning lines; `git diff --check` clean.
- VERIFIED mutation checks: probe reading live controls fails the consumed-input test; no retry suppression fails 2 tests; no post-failure drop count fails 3 tests.
- NOT performed: interactive or visual validation. It remains with the project owner.

## 5. Known limitations
See `PROJECT_STATE.md`. A FAILED recording is not resumed; a new start() is required.

## 6. Next action
Await the owner's review and graphical run. The agent does not push, merge or mark M2.5.4.2 accepted; Stages D and E remain pending.
