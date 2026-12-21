# Handoff

**Authoritative for:** the last assignment's delivery-time snapshot — what the last agent was assigned, did, verified, left open, and what the next agent should do, **as observed at delivery**. It is replaced, not appended, by the next assignment.
**Belongs elsewhere:** full project state and limitations → `PROJECT_STATE.md`; roadmap and milestone status → `PHASE_PLAN.md`; the candidate's measured outcome and the correction details → `PROFILE_ANALYSIS_D2.md` §13, §13.1 and §13.2. Do not duplicate them; reference them.
**Update when:** a new assignment is completed or interrupted. Replace this file; never append history (Git is the history).
Labels: **VERIFIED** (confirmed by inspection/execution), **REPORTED** (stated by an earlier agent or the user, not re-confirmed), **UNVERIFIED** (not checked).

## 1. Assignment
Second follow-up to PR #39 (M2.5.4 Stage D3-2, one-sided static-ground update of the tyre normal rows): (A) preserve the general solver's numerical-fault behaviour when a finite ground-side Jacobian multiplied by a finite solver impulse overflows; (B) remove the duplicated test totals from `TESTING.md`. The owner chose to keep the overflow-safe fallback and its performance cost (no finite `max_impulse`, no weakening of equivalence, no revert) and asked for verification of the angular and linear omitted products, of the warm-start route, and for an accurate record of the cost. No new optimisation candidate. D3-2 remains delivered for owner review and is **not accepted**; D3-3 to D3-5, Stage E and M2.5.4 are pending.

## 2. Git observation at delivery
Observed with `git branch --show-current`, `git log` and `git status` in the agent's clone: branch `m2/d3-2-one-sided-ground-row`; starting head (the actual PR #39 head, parent of this assignment's commit) `a89e90780c4afb4d6ab8e8bb04ee1ac8c9b0f4e2`, working tree clean before the work. One local commit was created on top of it (hash, parent, patch, ZIP, manifest and checksum names are in the delivery report and manifest). Nothing pushed, no PR, no review, nothing merged. VERIFIED. The previous session's uncommitted changes were not available (a different sandbox); the work was redone from the PR head.

## 3. Finding A: resolved (VERIFIED, agent-run)
- Reproduced on the PR head (warm starting off; ground at x = -1.5e38 m, wheel at +1.5e38 m, finite `angular_a` up to 3.0e38; wheel falling at 0.798, 5 and 20 m/s): the frozen general implementation aborts the step with a numerical fault, the PR head completes it.
- Cause: `ground.inverse_inertia_world * (angular_a * delta)`; the float32 product overflows with finite operands and the zero matrix makes NaN of it. `max_impulse` is `INF`, so only the per-row `delta` can be bounded.
- Fix (`velocity_jacobian_row.gd`, `tire_patch_normal_support.gd`): `solve_one_sided()` returns `false` without changing anything unless `delta^2 < (FLT_MAX (1 - 2^-20) / max(1, max|angular_a|))^2` (per row, set once per `prepare()`); the refused row and the rest of the step run the general `solve()`. The omitted LINEAR product `linear_a * (0 * delta)` cannot overflow for finite operands, so it needs no bound; the A-side `cdot` terms are exact zeros while the ground is at rest. Derivation and margins: `PROFILE_ANALYSIS_D2.md` section 13.2.
- Additional mechanism found in this round (not in the owner's description): the ground is shared (both patches, box contacts), so the warm start or another constraint can poison it after `prepare()`. `_ground_at_rest()` therefore re-verifies exact-zero ground velocities at the start of every one-sided iteration; it also covers the warm-start route (no separate post-warm-start check exists in the code). Its cost is part of the figures below.
- Tests `h1`-`h8` in `Tests/test_tire_one_sided_ground_row.gd` (details: section 13.2); earlier row and mutant tests were adapted (rows receive a bound, refusals fall back to `solve()`, guard mutants also disable the new defences). The regression was run against the unmodified PR head in a pristine worktree: the frozen implementation faults, the PR head does not.

## 4. Finding B: resolved
`TESTING.md`: recorded suite totals removed from the D3 validation table and text (reader is referred to `PROJECT_STATE.md`); D3-1 (`e539099`, `Tests/test_hinge_active_rows.gd`) and D3-2 (`ff8fa8d`, `Tests/test_tire_one_sided_ground_row.gd`) references unchanged and kept apart; the D3-2 coverage entry describes the new tests without counts. Per-file test counts of unrelated older entries remain (out of scope).

## 5. Validation (agent-run; Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless, 1 vCPU)
- Full suite, PR head `a89e907` (pristine worktree): `godot --headless --path . --script res://Tests/run_tests.gd -- --report=<file>` exit 0, 884 passed, 0 failed, 0 skipped, 24,477 checks.
- Full suite, corrected tree (same command): exit 0, 892 passed, 0 failed, 0 skipped, 25,054 checks. The focused file ran through a scratch single-file runner (not committed). The engine prints "Pages in use at exit" lines at shutdown; they are not test results.
- Digest: `godot --headless --path <tree> --script <harness> -- --scenario=<ride|wheelie|idle|pid|hardsteer|random|fault>` with the same harness on `ff8fa8d` and the corrected tree: identical chains in 7 of 7 scenarios (fault `aborted=2` in both).
- A/B (`Tools/d3_ab_benchmark.gd`, 6 runs per scenario and tree, interleaved in one session, profiling off; 4 profiled runs per tree on `straight`): section 6.
- Not executed: owner-machine benchmark and recordings, interactive riding, frame time/FPS, any run on Windows. The earlier agent's reported 889/24,647 and its measurements are not reused.

## 6. Performance trade-off (accurate statement, VERIFIED agent-run, sandbox)
The correction costs part of the D3-2 gain: whole-step gain PR head to corrected straight 8.5 % to 7.1 %, wheelie 7.3 % to 6.2 %, steerwin 2.9 % to 2.4 %, bike down 2.5 % to 1.7 %; the one-sided update costs about +65 ns per row-iteration (about 703 / 708 ns to 767 / 769 ns, front / rear; the earlier agent reported about +90 ns), the general path is unchanged. About 15-20 % of the gain is lost; a gain remains in every scenario. For straight and steerwin the run ranges of the two trees overlap slightly. This is not negligible and the full original gain does not remain.

## 7. Limitations and remaining uncertainty
- The overflow scenarios need positions of about 1e38 m (robustness case, not an operating regime); the warm-start test builds its state analytically from valid values (documented in the test).
- The bound is sufficient, not necessary: a refused row may be one whose product would not overflow (selects the general update, which is identical in result).
- The ground test compares with zero (a hypothetical write of `-0.0` mid-step would not be seen; none exists in the code base).
- Box-contact rows and any other constraint on the ground keep the general update; their overflow behaviour is untouched.
- The cost of the per-row bound and of the per-iteration ground test were not measured separately.
- `PHASE_PLAN.md` was not changed (status unchanged: D3-2 delivered for owner review, not accepted; Stage E pending). Its wording "a follow-up commit" predates this second correction.
- Owner-machine benchmark and recordings predate both corrections.

## 8. Next action
Owner: review this commit on PR #39 (apply with `git am` on `a89e907`), optionally repeat the digest, the A/B and the recordings on the corrected code on the target machine (`TESTING.md`, Stage D3 validation), then accept or reject D3-2. The next candidate starts only after that.
