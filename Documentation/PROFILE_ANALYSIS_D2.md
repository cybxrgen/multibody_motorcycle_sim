# M2.5.4 Stage D2 — Interactive Profile Analysis and Stage D3 Optimization Plan

**Authoritative for:** the Stage D2 analysis of the owner's three interactive profiling recordings (distributions, riding / high-box-contact-workload stratification, source-code trace of the dominant costs), the ranked Stage D3 candidates with their validation requirements, and how to reproduce the analysis.
**Belongs elsewhere:** current roadmap and next action → `PHASE_PLAN.md`; the recording procedure, test methodology and the D1 instrumentation-overhead measurement → `TESTING.md`; verified project state → `PROJECT_STATE.md`; solver and tyre design → `ARCHITECTURE.md`, `PHYSICS_CONVENTIONS.md`.
**Update when:** new recordings are analysed, or a D3 candidate is implemented, rejected or measured (record the outcome here; rejected approaches with reasons stay here so they are not retried blindly).
**Status:** Stage D2 is accepted and merged (PR #37). Section 12 records Stage D3 candidate 1 (skip inactive hinge rows), the only D3 candidate implemented so far. Sections 0-11 are the unchanged D2 analysis; nothing there is an implemented optimization. Documented as a justified exception to the seven-file documentation rule in `AGENTS.md` (owner-approved): it holds measured analysis, not milestone status or test instructions.

## 0. Summary (read this first)

1. **The recordings mix two populations.** About 18 % of steps (1,774 of 9,629) are **high box-contact-workload steps**: their measured box-contact physical time exceeds 1,000 µs (`profile.classes.box_contact.physical_us`), i.e. unusually high box-contact processing cost. This is a timing proxy, not a measured count of active collision-box corners; the physical state behind it is inferred — most of these steps coincide with the motorcycle being down (independent attitude/height cross-check, §4). Those steps account for **about 80 % of all over-budget steps** (781 of 983). The riding-only distribution is median **7,197 µs**, P95 **7,749 µs**, P99 **8,936 µs**, and only **2.6 %** of riding steps exceed the 8,333 µs budget. The combined P95/P99 (8,941 / 9,908 µs) are therefore dominated by the high-box-workload steps (inferred to be mostly crash segments), not normal operation. Use the riding-only figures for normal operating performance.
2. **Box-contact physical timing is bimodal, not a tail** (§5): a timing of about 120 µs is characteristic of low box-contact workload and 2.1–5.3 ms is characteristic of high box-contact workload. That these correspond to few or many active corners is an inference consistent with the source trace (§5.1); the recordings carry no per-step count of active corners. It is workload, not a defect and not an ordinary performance tail.
3. **Even riding-only, the median step uses 86 % of the 120 Hz budget** (profiled). At a 60 Hz display, two steps per frame cost about 14.4 ms of a 16.7 ms frame, which is why interactive FPS (median 48) is below 60 while the simulation median is under budget.
4. **Where the riding step goes** (median µs, profiled): solver physical 3,853, solver prepare 1,748, solver split 1,344; everything else about 250. Per-row-visit cost is about 1.2–1.7 µs for hinge/prismatic rows and about 1.6 µs per tyre normal row — interpreted GDScript row updates dominate, with no single anomalous class.
5. **Four source-supported, bit-preserving candidates** are ranked in §7 (inactive hinge rows, static-ground side of tyre/box rows, duplicated box-corner geometry, fused tyre aggregate). All are **hypotheses**; the magnitudes below come from a throwaway sandbox micro-benchmark and are not savings claims.

## 1. Recording identity and validation

| Run | File | Session | Duration | Steps | Frames | SHA-256 |
|---|---|---|---:|---:|---:|---|
| 1 | `motorcycle_run_20261203T130957Z_b3f81541.jsonl` | `b3f81541` | 22.1 s | 2,630 | 1,105 | `46e86b2bdbf595212906a09180b2f3ce956067efbbae60b208b250f4388df637` |
| 2 | `motorcycle_run_20261203T131045Z_14b87409.jsonl` | `14b87409` | 26.7 s | 3,193 | 1,117 | `ccd2634ed6b536923b012720f8a56b6a423ea2dceda07113cd4050d8249bf223` |
| 3 | `motorcycle_run_20261203T131131Z_9301c159.jsonl` | `9301c159` | 32.2 s | 3,806 | 1,117 | `29fd84b2b8e26e08db0abf409f4c04e93410a0d1fda1af3a5a9e66b02acb7a99` |

(The column is the SHA-256 of the file; the recordings themselves are owner-provided inputs and are not in the repository.)

Independently verified from the raw records (`Tools/d2_profile_analysis.py`):
- All three: JSONL schema 2, profiling schema 1, clock `Time.get_ticks_usec`, 1 µs resolution; build commit `f176d4b726fdf192b698434909b5d44dd4370b69` from `build_info.json`; release export (`debug_build: false`).
- 9,629 step records = 9,629 profiled steps; step indices contiguous; every step `completed`, no fault, `in_frame`; recorder drops 0, write failures 0; `steps` in the `end` record equals the step count; manual steering mode on every step (no mode transitions, no PID events).
- Workload constants: 39 constraints, 20 physical and 20 split iterations on every step; per-class constraints are constant (hinge 4/32 rows, prismatic 1/7, tyre patches 1 each, box contact 32/96). Variable: tyre active rows (front 0–42, rear 8–28), total rows 143–203.
- `core_us` equals the sum of the nine phases exactly (max difference 0 µs); for each stage the class times sum exactly to the solver phase time.
- The project validator (`Tools/validate_steering_jsonl.gd`, Godot 4.7.2 stable official, headless) was re-run by the D2 agent on each file and printed `RESULT: PASS`, errors 0, warnings 0 for all three (the validator's own exit status was not captured by the wrapper used; the owner's earlier PASS is consistent).
- Percentiles use linear interpolation (`numpy.percentile`); nearest-rank differs by ≤ 2 µs on the combined total, so the assignment's figures are reproduced.

## 2. Hardware, build and simulation configuration

Windows 10 (10.0.19045) x86_64; AMD Ryzen 5 2600 (12 threads); NVIDIA GeForce RTX 2060 SUPER; OpenGL 3 compatibility; 1920 × 1080; VSync enabled; Godot 4.7.2 stable official, release export; `MotorcyclePrototype.config_with_patches()`; 120 Hz fixed step (0.0083333 s), 20 + 20 solver iterations, Baumgarte 0.2, ≤ 10 steps per frame; tyre patch grid 9 lateral × 48 circumferential = 432 samples per wheel per step (`motorcycle_tire_patch_spec.gd`).
These are **profiled, interactive** timings (timers and JSONL recorder active). They are not uninstrumented performance. The three interactive workloads are not identical.

## 3. Timing distributions

### 3.1 Simulation step, µs (`profile.total_us`; equals `duration_ms` × 1000)

| Population | n | Median | P95 | P99 | Max | Over 8,333 µs |
|---|---:|---:|---:|---:|---:|---:|
| Run 1 all | 2,630 | 7,134 | 8,448 | 8,996 | 12,757 | — |
| Run 2 all | 3,193 | 7,210 | 8,796 | 9,327 | 11,844 | — |
| Run 3 all | 3,806 | 7,326 | 9,252 | 10,544 | 12,087 | — |
| **Combined all** | 9,629 | 7,241 | 8,941 | 9,908 | 12,757 | 983 (10.2 %) |
| **Combined riding** | 7,855 | **7,197** | **7,749** | **8,936** | — | 202 (2.6 %) |
| Combined high-box-workload | 1,774 | 8,206 | 9,885 | 10,803 | — | 781 (44.0 %) |

Per run (primary classifier, §4):

| Run | Riding n | Riding median / P95 / P99 | Riding over budget | High-box-workload n (share) | High-box-workload median / P95 / P99 | Share of run's over-budget steps that are high-box-workload |
|---|---:|---|---:|---:|---|---:|
| 1 | 2,275 | 7,105 / 7,556 / 7,942 | 0.5 % (11) | 355 (13.5 %) | 8,318 / 9,056 / 10,181 | 93.7 % |
| 2 | 2,764 | 7,172 / 8,113 / 9,131 | 4.7 % (129) | 429 (13.4 %) | 8,059 / 9,151 / 10,389 | 53.6 % |
| 3 | 2,816 | 7,290 / 7,766 / 8,892 | 2.2 % (62) | 990 (26.0 %) | 8,166 / 10,443 / 10,934 | 88.3 % |

Run 3 has the largest high-box-workload share and the largest combined tail; run 2 has the largest *riding* tail (see §5.3).

### 3.2 Phases, µs per step, median / P95

| Phase | Riding | High-box-workload | Combined all |
|---|---:|---:|---:|
| Solver prepare | 1,748 / 1,945 | 1,564 / 1,775 | 1,734 / 1,916 |
| Solver physical | 3,853 / 4,214 | 5,102 / 6,425 | 3,879 / 5,590 |
| Solver split | 1,344 / 1,421 | 1,330 / 1,426 | 1,343 / 1,423 |
| Integrate velocities | 88 / 98 | 87 / 95 | 87 / 98 |
| Post-solve | 64 / 73 | 62 / 71 | 63 / 72 |
| Forces | 33 / 44 | 27 / 40 | 31 / 44 |

Per-run phase medians are within about 3 % of each other (solver physical 3,813 / 3,866 / 3,930 µs; prepare 1,726 / 1,723 / 1,747; split 1,328 / 1,330 / 1,364). Phase medians must not be summed to an exact median total: medians of parts do not add to the median of the sum. Combined phase medians match the assignment table.

### 3.3 Constraint classes, µs per step, median (combined all; riding in brackets where it differs by > 3 %)

| Class | Prepare | Physical | Split |
|---|---:|---:|---:|
| Hinge (4 constraints, 32 rows) | 153 | 1,070 | 771 |
| Prismatic (1, 7 rows) | 35 | 241 | 195 |
| Front tyre patch | 544 (riding 553) | 1,319 (riding 1,343) | 148 (riding 151) |
| Rear tyre patch | 448 (riding 452) | 1,076 | 115 |
| Box contact (32, 96 rows) | 552 (riding 548) | 121 (riding 120) | 114 |

Hinge, prismatic and rear-tyre medians agree between runs within about 3 % (hinge physical 1,056 / 1,064 / 1,084 µs): stable costs. High-box-workload steps differ only in box contact (physical 2,155, prepare 640, split 182 µs median) and in the front tyre (§3.4). Class times add up exactly to the solver phase times; there is no hidden remainder.

### 3.4 Tyre sub-phases, µs per step, median (combined all; riding in brackets)

| Sub-phase | Front | Rear |
|---|---:|---:|
| Sampling | 245 (247) | 230 |
| Row building | 192 (199) | 137 (141) |
| Row preparation | 76 (78) | 58 |
| Tyre preparation | 19 | 16 |
| Normal rows | 898 (918) | 687 (689) |
| Aggregate | 150 (152) | 119 |
| Tangential | 225 | 221 |
| Active rows (median) | 28 | 21 |

**Nesting (verified from `step_profiler.gd` and `tire_patch_normal_support.gd`).** These are nested breakdowns of the class stages, never extra costs:
- *Prepare stage* of a tyre class = tyre frame capture and tyre warm start (`tire_prepare`) + sampling + row building + row preparation. Their medians sum to 98.3 % (front) / 98.4 % (rear) of the class prepare median; the remainder is class-run bookkeeping.
- *Physical stage* of a tyre class = `normal_rows` (`super.solve_iteration()`, the `VelocityJacobianRow` loop) + `aggregate` (`_update_aggregate()` inside `_solve_tire_iteration()`, subtracted out of the tangential timer) + `tangential` (the rest of `_solve_tire_iteration()`: both `_apply_tangential_wrench` calls and rolling resistance). Their medians sum to 96.6 % (front) / 95.7 % (rear) of the class physical median.
- *Split stage* has no sub-timers; it is `super.solve_split_iteration()` over rows whose split channel is enabled (bottomed samples only).
Do not add any tyre sub-phase to class or phase totals.

Front active rows are 0 on 2.8 % of riding steps (front wheel unloaded) and on 43.5 % of high-box-workload steps; this is why front tyre costs drop in the high-box-workload population.

### 3.5 Simulation step versus frame and FPS (all runs, 3,339 frames)

Frame time median 20.8 ms, P95 48.1 ms, P99 91.9 ms, max 122 ms; FPS median 48 (51.6 % of frames below 50 FPS, 6.3 % below 30 FPS). Steps per frame: 2 in 1,673 frames, 3 in 1,295, 4–9 in 266, **10 (the cap) in 105 frames (3.1 %)**. Simulation time dropped by the cap: 0.108 s, 0.092 s, 0.442 s per run. `script_ms` median 19.4 ms. With VSync at 60 Hz a frame needs two 120 Hz steps; at 7.2 ms each that is about 14.4 ms of the 16.7 ms frame, leaving little for script, rendering and the recorder. Frame time is **not** the step time and no FPS conclusion is drawn from step timing alone.

## 4. Riding versus high box-contact-workload populations (prominent finding)

**Classification (primary, unchanged).** A step is *high-box-workload* (high box-contact workload) when `profile.classes.box_contact.physical_us` > 1,000 µs; otherwise it is labelled *riding*. **What is measured** is only the box-contact physical-stage time. The threshold identifies steps with unusually high box-contact processing cost; it does **not** directly establish how many of the 32 box-ground corners are active, and it does not prove that the motorcycle is fallen in every classified step. **What is inferred:** from the source trace (§5.1) high physical time requires active corners (inactive corners cost ≈ 0.19 µs each), and the independent cross-check below shows these steps have a large roll angle or low chassis height, i.e. most are steps with the motorcycle down. The labels *riding* (the below-threshold group) and *high-box-workload* are therefore timing-based classification labels, not proof of a particular physical posture; "riding" and "motorcycle down" are interpretations of them. Conversely, the *riding* label does not guarantee zero box contact: the **327 steps between 500 and 1,000 µs** represent lower-contact-workload states (consistent with few corners active) but are classified as riding under the primary threshold.

**Independent cross-check, non-timing** (`|roll_angle|` > 0.8 rad or chassis y < 0.40 m): the primary class is a strict subset (no high-box-workload step has roll ≤ 0.8 and y ≥ 0.40); 94.9–96.2 % overall agreement. The disagreeing 368–490 steps have a large attitude or low height without high box-contact workload, which suggests falling or leaning without much corner contact (an inference; contact is not recorded directly). High-box-workload steps have |roll| median 1.19 rad (min 1.06); riding steps |roll| median 0.12 rad. Riding-population chassis height is about 0.52 m versus about 0.26 m high-box-workload.

**Threshold sensitivity** (`Tools/d2_profile_strata.py`, section 2):

| Threshold µs | High-box-workload steps (share) | Riding median / P95 / P99 | Riding over budget | High-box-workload over budget | Over-budget steps that are high-box-workload |
|---:|---:|---|---:|---:|---:|
| 200 | 2,134 (22.2 %) | 7,201 / 7,704 / 8,932 | 2.5 % | 37.2 % | 80.8 % |
| 300 | 2,113 (21.9 %) | 7,201 / 7,711 / 8,946 | 2.5 % | 37.5 % | 80.6 % |
| 500 | 2,102 (21.8 %) | 7,202 / 7,714 / 8,946 | 2.5 % | 37.7 % | 80.6 % |
| **1,000** | **1,774 (18.4 %)** | **7,197 / 7,749 / 8,936** | **2.6 %** | **44.0 %** | **79.5 %** |
| 1,500 | 1,519 (15.8 %) | 7,191 / 7,753 / 8,929 | 2.5 % | 51.2 % | 79.1 % |
| 2,000 | 1,378 (14.3 %) | 7,195 / 7,846 / 8,929 | 2.5 % | 56.2 % | 78.7 % |
| 3,000 | 208 (2.2 %) | 7,233 / 8,785 / 9,282 | 8.2 % | 100 % | 21.2 % |

The conclusion is **insensitive to the threshold from 200 to 2,000 µs** (riding median varies by ≤ 11 µs, riding P95 by ≤ 142 µs, high-box-workload share of over-budget steps 78.7–80.8 %). At 3,000 µs the split no longer separates the populations (it only isolates the most-contact steps), so values ≥ 3,000 µs are not a valid classifier. The 327 steps between 500 and 1,000 µs are lower-contact-workload states (box-contact processing well above the all-inactive ≈ 120 µs level, consistent with few corners active) that sit in the valley between the two modes and are classified as *riding* under the primary threshold; moving them (the 500 µs row) changes the riding median by 5 µs and the riding P95 by 35 µs. Only 11 steps lie between 300 and 500 µs. No secondary classification replaces the primary one; the table above is the sensitivity analysis.

**Interpretation.** Normal operating performance should be judged on the riding-only distribution (the steps below the box-contact workload threshold); the combined distribution is kept for completeness. The high-box-workload population is real simulation workload (inferred to be mostly a crashed motorcycle sliding on its boxes, which is still simulated and which a user can cause), so it must not be discarded — but it is a different workload from riding, mostly caused by one class (§5.1), and should be benchmarked separately in D3.

## 5. Outliers, tail and workload variation

### 5.1 Why box-contact physical timing is bimodal
Source trace (`Simulation/Motorcycle/box_ground_contact.gd`): `prepare()` calls `refresh()`; the corner is *active* iff `gap <= activation_distance (0.05 m) + approach * dt`. An inactive corner sets `contact_active = false`, zeroes its rows' effective mass and returns; its `solve_iteration()` / `solve_split_iteration()` / `finish()` then return immediately (a function call and a flag test). An active corner runs `ContactConstraint.prepare()` and, in every one of the 20 physical iterations, the normal row plus the coupled friction block. The constraint set is fixed (32 constraints, 96 rows every step), so *which corners are active* is the only workload variable.
Measured: physical median 120 µs ≈ 0.19 µs per corner-visit (all inactive); high-workload mode median 2,155 µs (P99 about 3.7 ms, max 5.3 ms). The distribution has a 20× gap (steps below 300 µs: 7,516; between 300 and 1,000 µs: 338; above: 1,775), the high mode occurs only late in each run (first high-box-workload step at about 18.9 s, 22.0 s and 23.2 s of simulated time; step indices 2,252 / 2,541 / 2,767), while high-box-workload steps have `box_contact.prepare` 640 vs 548 µs and `split` 182 vs 113 µs. In the high mode other fixed-workload classes (hinge, prismatic) are unchanged (hinge physical 1,074 vs 1,069 µs), which excludes a global slowdown, and the instrumentation chain is the same on both modes. **Conclusion: a workload state change (inferred from the source trace: corners becoming active), not a code-path defect and not instrumentation behavior.** The recordings do not carry a per-step count of active corners, so this mapping is inferred, not measured. No defect is inferred from the distribution. It is a mode switch, so P95/P99 of the combined data are not a meaningful "tail" for this class.

### 5.2 High-box-workload workload changes more than box contact
Front tyre active rows fall from median 28 to 8 and front tyre physical from 1,343 to 622 µs; in the high-box-workload population solver physical median rises to 5,102 µs only because box contact (+2.0 ms) outweighs the front tyre saving (−0.7 ms). Throttle is 0 and speed lower in high-box-workload steps. These are correlations (hypotheses about state), not causes.

### 5.3 Riding-only tail
Riding-only over-budget steps are 11 / 129 / 62 (runs 1 / 2 / 3). In runs 2 and 3 the over-budget riding steps show an elevation in **every** class (+10 % to +28 %), about +27 % in the fixed-workload ones (hinge physical 1,359 vs 1,062 µs and prismatic 307 vs 240 µs in run 2; row counts are constant), and +22–24 % in the step total. Uniform inflation of constant-workload classes is the signature of system-wide timing disturbance (scheduler, frequency, background load) rather than a workload change; this is an observation, not proof, and the recordings cannot separate OS jitter from, e.g., GC or driver stalls. Run 1's riding tail is nearly absent (0.5 %). Step cost correlates weakly with state over all 9,629 steps (Spearman with average ranks for ties, `Tools/d2_profile_analysis.py`; table below). These correlations partly reflect high-box-workload steps being late in each run, and no correlation is treated as causal.

| Signal (distinct values) | vs `total_us` | vs box-contact physical | vs solver physical |
|---|---:|---:|---:|
| \|roll\| (continuous) | +0.322 | +0.486 | +0.357 |
| sim_time (continuous) | +0.284 | +0.503 | +0.303 |
| throttle (2: 0 / 1) | −0.241 | −0.467 | −0.282 |
| brake (2: 0 / 1) | −0.006 | −0.056 | −0.028 |
| steering input (3: −1 / 0 / +1) | −0.018 | +0.028 | −0.016 |

Throttle, brake and steering input are recorded inputs with only two or three distinct values (throttle 0 / 1: 3,614 / 6,015 steps; brake 801 steps at 1; steering −1 / 0 / +1: 1,052 / 7,377 / 1,200). The earlier D2 delivery ranked them with arbitrary unique ranks, which is not valid Spearman for tied data and gave throttle −0.252, brake −0.138 and steering −0.115 against step total. With correct tie handling, throttle remains a weak negative association (−0.24; throttle is 0 in most high-box-workload steps, §5.2), while brake and steering show **no** association with step cost (|ρ| ≤ 0.06). For a binary input, the Spearman coefficient is only a monotone ordering of two groups; read it as "throttle-off steps are on average costlier", not as a dose-response relation. Continuous signals (|roll|, sim_time) changed by ≤ 0.002 because they have almost no ties.

### 5.4 Other workload notes
Steering motor enabled on 23.4 % of steps; hinge physical median is 1,075 µs motor-on versus 1,068 µs motor-off, consistent with inactive motor rows costing the same as active ones (§6.1). Hinge, prismatic and rear tyre costs have narrow distributions (P95/median 1.06–1.13); the front tyre and its aggregate vary with active rows (28 median, up to 42).

## 6. Source-code trace of the dominant costs

The solver (`Simulation/Solver/constraint_solver.gd`) prepares each enabled constraint once per step in registration order, runs 20 physical iterations over the active list, clears split velocities, runs 20 split iterations, then calls `finish()`. When a profiler step is open it runs `_solve_profiled()`, which makes the same calls in the same order and reads the clock once per same-class group per iteration; a profiled step is bit-identical to an unprofiled one (D1).

Frequency of work (per step unless stated): **per step** = prepare, `finish`; **per row** = Jacobian setup, effective mass, warm start; **per iteration** (×20 physical, ×20 split) = every row visit.

### 6.1 B. Hinge physical and split (median 1,070 / 771 µs; 1.67 / 1.20 µs per row-visit)
- `SimConstraint.solve_iteration()` loops `row.solve()` over all 8 rows of each hinge (3 anchor, 2 axis alignment, motor, lower limit, upper limit), 32 rows × 20 iterations. Every row visit executes the full `ConstraintRow.solve()` update (the row update is already written out inline in `solve()`).
- `HingeJointConstraint._update_rows()` marks the motor row (when `motor_enabled and motor_max_torque > 0` is false) and both limit rows (when `limit_enabled` is false) inactive through `_deactivate()`, which only sets bounds `[0,0]` and `split_enabled = false`. The rows keep a non-zero effective mass and stay in `rows`, so **each inactive row still performs the full physical row update 20 times per step**. The update is arithmetically a no-op: `delta = -em·(cdot + 0 + 0)`, `new_total = clampf(0 + delta, 0, 0) = 0`, `delta = 0 − 0 = 0`, `accumulated_impulse = 0`, and the velocity updates add zero vectors.
- In the production configuration only the steering hinge enables limits; swingarm and both wheel hinges have no motor and no limits, and the steering motor is off 76.6 % of steps. In the sandbox state (§6.6) 9 of the 32 hinge rows had bounds `[0,0]`.
- Split rows of inactive hinge rows return at `if not split_enabled` (a call, no arithmetic).
- Fact vs hypothesis: *Observed:* inactive rows are visited every iteration; the arithmetic they perform is zero. *Hypothesis:* skipping them saves a measurable fraction of the hinge physical stage (sandbox indicator §6.6: ≈ 29 % of one hinge physical iteration). The remaining cost (≈ 1.67 µs per active row visit) looks intrinsic to the current scalar row update; it is not reducible by removing split solving or iterations (excluded by the assignment).
- Row-lifecycle facts for a safe skip: `prepare()` zeroes the split impulse and `warm_start()` clamps the carried impulse to `[0,0]` (so nothing is warm started or applied); an inactive row's accumulated impulse is therefore exactly 0 at every iteration and re-enabling a feature starts from 0 whether or not the row was visited. One non-bit-identical case exists: if a velocity were non-finite, `clampf(NaN,0,0)` returns NaN and writes NaN into the inactive row's accumulated impulse, which a skip would leave at 0; this only differs on a numerical-fault path, in which the step is aborted and all warm-start state is reset (`reset_warm_start()`), but it must be tested explicitly. Signed zeros: a skipped row would not add `±0` to velocities, which can differ from the original only in the sign of an exactly-zero component (equal under `==`; unequal under `var_to_bytes`) — the equivalence oracle must state which comparison it uses.

### 6.2 A. Tyre-patch normal rows (front 898, rear 687 µs median; ≈ 1.6 µs per row per iteration; tyre physical stage 1,319 / 1,076 µs)
- Call chain: `TirePatchNormalSupport.solve_iteration()` → `SimConstraint.solve_iteration()` → `VelocityJacobianRow.solve()` for each active row (`rows` is rebuilt by `_update_rows()` each step), then `_solve_tire_iteration()`.
- `normal_rows_us ≈ 32.6·rows + 2 µs` (front) / `32.0·rows + 20 µs` (rear) over riding steps, i.e. cost is proportional to active rows (28 front, 21 rear) × 20 iterations; the fixed part is small.
- Each `VelocityJacobianRow.solve()` uses both bodies. Body A is the **ground body**, built in `motorcycle_builder.gd` as `SimRigidBody.new(SimMassProperties.new(0.0), …)`: `inverse_mass == 0.0` (`is_static()`), inverse local inertia a zero `Basis`, so `inverse_inertia_world` is exactly the zero basis. Verified at runtime: ground inverse mass 0.0, zero world inverse inertia, linear and angular velocity exactly (0,0,0), unchanged because `SimWorld` does not integrate static bodies and every update adds exactly zero.
- Therefore on the A side, per row visit and iteration, these calculations are redundant: two dot products in `cdot` (`linear_a·ground.v`, `velocity_angular_a·ground.ω`, both exactly 0), and two velocity updates (`ba.linear_velocity += linear_a·(0·delta)`, `ba.angular_velocity += zero_basis·(angular_a·delta)`), including one `Basis × Vector3` product. Adding exact zeros to a float32 `Vector3` or to the running `cdot` sum leaves every value unchanged in value (the sum order `((A1+A2)+B1)+B2` with `A1=A2=0` reproduces `B1+B2`), differing at most in the sign of zero.
- Not redundant: the B-side terms, the clamp/bound logic, `velocity_angular_b` vs wrench `angular_b` separation, the aggregate and tangential response.
- The same structure exists for box-contact rows (ground is body A of each `BoxGroundContact`), but only for active corners (`ContactConstraint` rows are plain `ConstraintRow`).
- Validity of the assumption must be guarded at run time, not assumed: a row may only use the one-sided path if its body A has `inverse_mass == 0`, a zero `inverse_inertia_world`, and exactly-zero velocities when prepared.
- Fact vs hypothesis: *Observed:* the A-side terms are provably zero for the production ground. *Hypothesis:* removing them reduces normal-row time. Sandbox indicator (§6.6): an inline typed approximation of the row update runs about 35 % faster without the A-side terms; the real method-call form is cheaper than that inline copy, so the real saving is uncertain (plausibly a smaller fraction).

### 6.3 A (cont.). Aggregate and tangential response (aggregate 150 / 119 µs; tangential 225 / 221 µs)
- `_solve_tire_iteration()` runs **once per physical iteration per wheel** after the normal rows: `_update_aggregate()` re-sums `Σλ_i` and `Σλ_i·p_i` over **all** rows from `rows[k].accumulated_impulse` and the untyped `Array` `_active_position[k]`, then the tangential response (two `_apply_tangential_wrench` calls with their finiteness checks, a 2×2 response, `TireModel.implicit_tangential_impulse`, rolling resistance).
- Aggregate cost: 150 µs front / 119 µs rear per step = 11.3 % / 11.0 % of the tyre physical stage and 3.7 % of the median step combined (these include one profiler clock read per call; the clock read is about 0.06 µs in the sandbox, so < 1.5 µs per step per wheel). Row-count scaling: 20 iterations × 28 (front) / 21 (rear) rows.
- Each row's `accumulated_impulse` is final for that iteration immediately after its own `solve()` because every row is visited once per iteration in index order; so the aggregate could be accumulated during the normal-row loop **in the same order and with the same operands** (a bit-identical fusion), rather than as a second pass. An *incrementally maintained* aggregate (adding deltas) would change the floating-point summation order and is not equivalent; it is rejected for D3 unless the owner accepts a tolerance-based equivalence.
- The tangential response contains the physical safeguards (finite checks before touching the wheel, validate-then-apply). These must not be weakened. Removing the re-seat (`_apply_tangential_wrench(_tire_lx, _tire_ly, _agg_point)`) or merging the two wrench applications changes the numerics and is **not** a D3 candidate here.

### 6.4 C. Solver preparation (1,734 µs median; riding 1,748)
Tyre preparation is the largest block: front 544 µs, rear 448 µs, box contact 552 µs, hinge 153 µs, prismatic 35 µs.
- Tyre: `sampling` (front 245 / rear 230 µs) evaluates all 432 samples per wheel (about 0.55 µs per sample); `TirePatchSampler.sample_compressed()` (the Stage B optimisation) already avoids a `Dictionary` for uncompressed samples, but still builds one 9-key `Dictionary` per **compressed** sample per step (front about 28, rear about 21) and `soft_coefficients()` builds another `Dictionary` per compressed sample inside `_update_rows()`. These allocations are inside the sampling and row-building timers; their share is **not** separable from the recordings (row building 192 / 137 µs; 49 samples per step in total). Row building also allocates `kept`, `new_rows` and five `_active_*` arrays each step and performs `Dictionary` lookups of `s["gap"]` etc. The tyre sample resolution must not change (432 per wheel).
- No duplicated tyre preparation was found: `prepare()` calls `_capture_tire_frame()`, `_update_rows()`, one row-prepare loop and `_prepare_tire()` once each.
- Box contact: `BoxGroundContact.prepare()` computes the corner geometry **twice per corner per step**: `refresh()` calls `current_geometry()` (a `Dictionary` with eight finiteness checks), and `prepare()` then calls `current_geometry()` again with the same pose for the activation test. `box.is_valid()` is also evaluated per corner. Inactive corners also run `reset_warm_start()` and a row loop. Measured in the recordings: 552 µs per step ≈ 17 µs per corner. Sandbox indicator (§6.6, inactive corners only): the second `current_geometry()` is ≈ 22–23 % of a corner's `prepare()`, which if it carried over would be ≈ 120 µs of 552 µs — a hypothesis for the owner's hardware.
- Overlap with earlier stages: tyre sampling/row building is the Stage B/C territory (`sample_compressed`, tangential Stage C); Stage D2 found residual allocation cost there, not a re-do of that work.
- Hinge `_update_rows()` allocates a three-element `Array` (`axes`) per hinge per step; the hinge prepare total is 153 µs, so this is not a priority.

### 6.5 E. Integrated tyre–solver boundary
- Row construction: tyre rows are created/updated every step (`VelocityJacobianRow` objects reused through `_rows_by_index`, no per-step row allocation observed) and are traversed by three loops per step: `_update_rows`, the row-prepare/warm-start loop and, per iteration, the normal-row loop plus the aggregate loop. The aggregate is the only traversal that is purely repeated reading (§6.3).
- Dispatch: the solver dispatches `solve_iteration()` per constraint; the tyre constraint wraps `super.solve_iteration()`; box contacts add a `contact_active` check per visit. No repeated lookup across constraint classes beyond that was found; `classify()` runs only in the profiled path.
- Data conversion: no tyre-to-solver conversion layer was found; samples are converted once into rows (and `Dictionary` samples are consumed immediately). The conversion allocations of §6.4 are the only boundary cost supported by source inspection.

### 6.6 Micro-benchmark indicators (throwaway, not committed)
A throwaway Godot 4.7.2 headless script (editor binary, shared Linux sandbox VM, not the owner's machine, 7 repetitions each; relative shares only) timed the exact code paths above on the production prototype after 400 steps at throttle 0.4. It is not part of the repository and its absolute numbers are not comparable with the recordings. Observations: clock read 0.063 µs per call; 4 hinges, 32 rows, 9 rows with bounds `[0,0]` — inactive-row solves cost 8.4 µs of 29.3 µs per hinge physical iteration (29 %); rear patch 25 rows — normal rows 21.5 µs, `_update_aggregate` 3.3 µs per iteration (15 % of the normal-row loop); inline typed row update 30.9 µs with and 20.1 µs without the A-side terms; 24 inactive box corners — `prepare` 154 µs, one `current_geometry` 34–35 µs, `refresh` 47–56 µs. In that state the front wheel was unloaded and 8 box corners were active, so these indicators are for a state that may differ from the recorded riding state. They justify *looking*, not any claimed saving; D3 must re-measure with committed benchmarks.

## 7. Ranked Stage D3 candidates

Ranked by expected whole-step benefit, diagnosis confidence, implementation risk and validation cost. No percentage target is set: the figures below are the share of the measured stage each hypothesis touches, not predicted savings. Estimated upper bounds use the riding medians (profiled).

| Rank | Candidate | Measured stage it touches (riding median µs) | Diagnosis confidence | Risk | Validation cost | Isolate? |
|---:|---|---|---|---|---|---|
| 1 | Skip inactive hinge rows in physical iterations | Hinge physical 1,069 | High (arithmetic proven zero; cost visible in source) | Low–medium | Medium | Yes |
| 2 | One-sided (static-ground) row update for tyre normal rows, then box-contact rows | Tyre normal rows 918 + 689; box active rows only | High that terms are zero; low on size | Medium | Medium–high | Yes; tyre first |
| 3 | Reuse the corner geometry in `BoxGroundContact.prepare()` | Box prepare 548 | High (duplicate call visible) | Low | Low | Yes |
| 4 | Fuse the aggregate accumulation into the normal-row loop (same order, same operands) | Aggregate 152 + 119 | Medium–high | Medium | Medium | After 2 (both edit the same loop) |
| 5 | Replace per-sample `Dictionary`s in the tyre sampler/row builder with packed or typed data | Tyre sampling + row build ≈ 800 (allocation share unmeasured) | Low–medium | Medium (sampler API used by reference tests) | High | Only after an allocation micro-benchmark |
| 6 | Skip zero-linear-Jacobian terms for hinge axis/motor/limit rows | Active hinge rows | Low–medium | Medium–high | High | Only after 1 |

### Candidate 1 — Inactive hinge rows
- **Source:** `Simulation/Solver/hinge_joint_constraint.gd` (`_update_rows()`, `_deactivate()`), `Simulation/Solver/sim_constraint.gd` (`solve_iteration()`, `solve_split_iteration()`), `Simulation/Solver/constraint_row.gd` (`solve()`).
- **Now:** 8 rows per hinge × 4 hinges × 20 iterations, all full-cost; up to 9–10 rows are exact no-ops (steering motor 76.6 % of steps off; swingarm and both wheel hinges: motor and both limit rows).
- **Suspected avoidable cost:** the no-op rows' share of the 1,070 µs hinge physical stage (sandbox indicator 29 % of the iteration cost, upper bound before the cost of a skip list).
- **Concept:** let a hinge iterate only over rows that can change state in this step (a list rebuilt in `_update_rows()` from the same conditions that now call `_deactivate()`), keeping `rows`, row indices, prepare, warm start, `finish` and every public accessor unchanged. Split rows with `split_enabled == false` may be skipped by the same list. Do not change iteration counts, order of active rows, or constraint registration order.
- **Why it reduces cost:** removes the full row update (two dots, four `Vector3` updates, two `Basis×Vector3`) for rows that provably add zero.
- **Effects:** warm start and `accumulated_impulse` of inactive rows stay exactly 0; row order among active rows unchanged; results equal except sign of zero and the NaN fault path (§6.1).
- **Tests:** frozen reference copy of the accepted hinge in `Tests/reference_*.gd` per `TESTING.md`; whole-trajectory comparison over fixed-seed scenarios for every combination of motor on/off and limit on/off, motor toggling mid-run (re-enable from zero), limit violation entering/leaving (split rows), and a non-finite-input fault case; compare all body poses and velocities, every row's `accumulated_impulse` and `split_accumulated_impulse`, constraint state and per-step digests; a defect-injection check showing the test fails when a row that should be active is skipped.
- **Benchmark / criterion:** ≥ 3 (preferably 7) repetitions before and after on the same machine, hinge physical and split class timings plus whole step; success = hinge physical median decreases by more than the repetition spread with every equivalence test exact.
- **Risks:** a stale skip list when `motor_enabled`/`limit_enabled`/`motor_max_torque` change between prepare and iteration (they are only read in `_update_rows()` today, which bounds this); interaction with the controller changing the motor between steps (covered by the toggling test).

### Candidate 2 — Static-ground side of tyre normal rows (then box-contact rows)
- **Source:** `Simulation/Solver/velocity_jacobian_row.gd` (`solve()`), `Simulation/Motorcycle/tire_patch_normal_support.gd` (`_update_rows()`, `solve_iteration()`), later `Simulation/Solver/contact_constraint.gd` / `constraint_row.gd`.
- **Now:** per row visit the A-side dots and updates run although exactly zero (§6.2); 28 + 21 rows × 20 iterations per step.
- **Concept:** a row records at prepare time that its body A is a verified static body (zero inverse mass, zero world inverse inertia, zero velocities) and then uses an update that omits A; otherwise the current update runs. The B-side expressions keep the same operand order. Split path: only bottomed samples; evaluate separately and only if measured to matter (split per-row cost is 0.27 µs, small).
- **Effects:** values equal except sign of zero; no change to warm start, row order, tolerances or the `velocity_angular`/wrench separation.
- **Tests:** frozen `reference_velocity_jacobian_row.gd`/`reference_constraint_row.gd` compared by `var_to_bytes` over fixed-seed rows including static, non-static and non-zero-velocity ground (the guard must send the last two to the general path), bottomed and unbottomed samples, overflow inputs; whole-trajectory equivalence of the patch tests (`test_tire_patch_normal_support`, `test_tire_patch_force_integration`, `test_tire_regression`); a defect injection that applies the one-sided path to a moving body A must fail.
- **Benchmark / criterion:** tyre `normal_rows_us` (front and rear) and tyre physical stage, ≥ 3 repetitions, same row counts (compare per row-iteration cost since active rows vary); success = decrease beyond spread with exact equivalence.
- **Risks:** the guard must be re-evaluated whenever body A could change (it is built once, but tests construct other bodies); the real saving may be well below the inline indicator.

### Candidate 3 — Corner geometry reuse in box contacts
- **Source:** `Simulation/Motorcycle/box_ground_contact.gd` (`refresh()`, `prepare()`, `current_geometry()`).
- **Now:** two `current_geometry()` calls per corner per step with identical inputs; 32 corners.
- **Concept:** `prepare()` uses the geometry already computed during `refresh()` (same values, same order of operations); keep `refresh()`'s public behavior, `refresh_count`, `geometry_valid` and anchor re-seating unchanged. Culling `refresh()` for far corners is **rejected** here: it changes anchor/normal state visible to queries, tests and the debug view.
- **Tests:** `test_box_ground_contact` plus a trajectory comparison of anchors, normals, `contact_active`, rows and warm-start state against a frozen copy for corners crossing the activation boundary, invalid geometry (non-finite pose), approach-velocity activation, and a defect injection that reuses stale geometry.
- **Benchmark / criterion:** `box_contact.prepare_us` (riding, all-inactive corners) before/after; success = decrease beyond spread (an indicator of ≈ 20 % of the stage, to be confirmed on the owner's hardware).
- **Risks:** low; no solver-order effect.

### Candidate 4 — Fused aggregate accumulation
- **Source:** `Simulation/Motorcycle/tire_patch_normal_support.gd` (`_update_aggregate()`, `solve_iteration()`, `_solve_tire_iteration()`).
- **Now:** a second pass over all rows per iteration reading `rows[k].accumulated_impulse` and an untyped `_active_position[k]`.
- **Concept:** accumulate `total`, `sx`, `sy`, `sz` in the normal-row loop immediately after each row's solve, in index order, so that the result is bit-identical to the re-sum; `_agg_valid`/`_agg_point`/failure handling unchanged; no state is carried across iterations or steps, so contact transitions (`_clear_state()`, row dropping) cannot leave a stale aggregate. Incrementally maintained aggregates are rejected (§6.3). Typed position storage is a possible smaller variant.
- **Tests:** aggregate and every tangential/rolling output bit-compared against the frozen implementation per iteration over fixed-seed patches (0, 1, many rows, bottomed rows, zero aggregate, non-finite aggregate, tyre disabled, axes invalid).
- **Benchmark / criterion:** `aggregate_us` and the tyre physical stage; success = the aggregate stage falls by more than spread. Depends on rank 2 (same loop) — implement after it, validate separately.

### Candidates 5 and 6 (conditional)
5: replace the per-compressed-sample `Dictionary`s (sampler and `soft_coefficients`) with packed/typed storage while keeping the 432-sample grid and arithmetic; requires first an allocation micro-benchmark because the share is unmeasured, and a coordinated change of `TirePatchSampler` consumers and the reference sampler tests. 6: skip zero linear-Jacobian terms for hinge rows whose linear parts are `Vector3.ZERO`; evaluate only after candidate 1 shows how the hinge loop changes.

### Explicitly not recommended for D3 (with reasons)
- Reducing solver iterations or removing split solving (excluded by the assignment).
- Incremental aggregate (changes summation order and numerics).
- Merging or removing the tangential re-seat/apply calls or the finiteness checks (changes numerics or physical safeguards).
- Culling box-corner `refresh()` for distant corners (changes observable state).
- Any broad solver rewrite or language port.
- Treating the combined P95/P99 as a target: it is dominated by the high-box-workload workload (§4).

## 8. Risks and required physical-equivalence tests (all candidates)
- Keep arithmetic and its order, so equivalence is **exact**, following `TESTING.md` (frozen `reference_*.gd` copies in `Tests/`, `var_to_bytes` comparison, fixed seeds, defect injection). State per test whether signed zero is compared (`==` versus bytes).
- Compare relevant body poses and velocities, constraint accumulated and split impulses, warm-start data (including the tyre's carried tangential impulse and the box contacts' friction impulse), row counts and order, and per-step digests over whole trajectories for riding, wheelie/unloaded-front, and high-box-workload scenarios, not just chassis position.
- Cover fault and abort paths (non-finite input, `reset_warm_start()` after an aborted step) for every candidate that changes which rows are visited.
- Preserve: 432 tyre samples per wheel, 20 + 20 iterations, constraint registration order, 120 Hz, tolerances and safeguards.
- Keep each candidate in its own change so a regression is attributable; ranks 2 and 4 touch the same loop and must be sequenced.

## 9. Reproducible benchmark plan for D3
1. **Headless simulation benchmark** (separate from interactive FPS): `Tools/profile_overhead_benchmark.gd` pattern (`godot --headless --path . --script res://Tools/profile_overhead_benchmark.gd -- --steps=2000 --warmup=300 --reps=7`), extended in D3 with per-phase and per-constraint-class timings and with three scenarios — riding, front-unloaded, high-box-workload — because the populations differ (§4). Record the build (debug versus release template), machine and Godot version.
2. **Repetitions:** ≥ 3 (use 7) before and after each candidate, rotated order, same machine; report median, min, max and spread of each stage, not a single best.
3. **Per-phase and per-class timing** for every run, compared per row-iteration where active rows vary.
4. **Interactive confirmation:** repeat the owner's interactive recording procedure (`TESTING.md`) after each accepted batch; riding-only and high-box-workload results reported separately; frame time and FPS reported separately from step time.
5. **Profiler overhead:** the supplied recordings were captured with profiling on and do not establish uninstrumented cost. The D1 overhead figures (`TESTING.md`) came from a different machine and are **not** applied to the owner's machine here. Measure the overhead on the owner's hardware (the existing overhead benchmark, configurations off / timers / recorded / recnoprof) before quoting uninstrumented gains.
6. Acceptance remains the M2.5.4 criterion: lower simulation-step cost with the accepted M2.5.3 behavior preserved; no arbitrary percentage target is set before the first candidate is measured.

## 10. Limitations and unresolved questions
- Timings are profiled interactive release-build measurements on one machine; workloads differ between runs; no uninstrumented step cost or profiler overhead on the owner's hardware is known.
- Attribution inside the tyre sampling and row-building timers (allocation versus arithmetic) and inside the hinge and tyre iteration loops (per-statement cost) is not available from the recordings; §6.6 micro-benchmark numbers are sandbox indicators from a throwaway script, not reproducible from the repository, and not savings estimates.
- The riding-only tail in runs 2 and 3 looks like system-wide jitter (§5.3) but this cannot be proven from the data; whether the roughly 27 % inflation of fixed-workload classes has an OS or GC cause is unresolved.
- The primary classification is a timing proxy (high box-contact processing cost), not a measured count of active corners or a measured physical state; the interpretation that these steps are mostly the motorcycle down rests on the source trace and the non-timing attitude/height cross-check. The 327 steps between 500 and 1,000 µs are lower-contact-workload states labelled *riding* at the primary threshold.
- Why one run (run 3) spent 26 % of its steps in the high-box-workload state (inferred: motorcycle down), and whether D3 should treat the crashed state as a first-class benchmark scenario, is an owner decision.
- Only manual steering was recorded: the PID/steering-angle mode (motor on, an extra motor row active) is not represented, although §6.1's skip list would change its row set.
- No Godot test suite was run for D2 (nothing in `Simulation/` or `Tests/` changed). Godot was used only to run the project's JSONL validator and the throwaway micro-benchmark.

## 11. Reproducing the analysis

Dependencies: Python 3 and `numpy`. Inputs: a directory containing the three recording `*.jsonl` files (e.g. the owner's ZIP extracted); the scripts open them read-only and write nothing; output goes to stdout.

```
python3 Tools/d2_profile_analysis.py <recordings_dir>   # metadata checks, per-run and combined distributions, workload fields, spike attribution, nesting checks, frame/FPS
python3 Tools/d2_profile_strata.py   <recordings_dir>   # bimodality, threshold sensitivity, independent classifier, per-run strata, phase/class/tyre medians by population, per-row-visit costs
```
Both exit 0. Rank/Spearman unit tests (no recordings needed): `python3 Tools/test_d2_profile_analysis.py`. To re-run the project validator on a recording: `godot --headless --path . --script res://Tools/validate_steering_jsonl.gd -- <recording.jsonl>`. Do not commit the recordings or raw outputs.

## 12. Stage D3-1 outcome: skip inactive hinge rows (§6.1, candidate 1)

**Status:** accepted by the owner and merged (PR #38) after the owner-machine results below. Commit and delivery identity of the original delivery are in git history.

**Implementation.** `HingeJointConstraint` keeps its 8 rows (`rows`, identities, prepare, warm start, finish and accessors unchanged) and visits only rows that can change state. `_update_rows()` rebuilds a physical list (rows 0-4; the motor row only if `motor_enabled and motor_max_torque > 0`; both limit rows only if `limit_enabled`) and a split list (rows with `split_enabled`), in registration order, every `prepare()`. `solve_iteration()` / `solve_split_iteration()` are overridden in the hinge; `SimConstraint`, `ConstraintRow` and the solver are untouched. Before the first `prepare()` every row is visited, as before.

**Equivalence evidence (exact, no tolerance).**
- Frozen reference `Tests/reference_hinge_joint_constraint.gd` (copy of the hinge at `e539099`) and `Tests/test_hinge_active_rows.gd` (15 tests, 1,072 checks): byte equality (`var_to_bytes`; +0.0 and -0.0 differ) of all bodies, all 8 rows of every hinge and the hinge state on every step, for every motor x limit combination with static and dynamic parents, toggling (including a zero torque cap and re-enabling the motor from exactly zero), limits entering and leaving violation (split impulses), the 4-hinge motorcycle with live versus reference hinges over 420 steps (manual then PID steering), selection structure, order and row identity. Defect injection: nine dropped-row defects (physical and split) and a stale selection are detected; the unmutated control passes.
- Documented deviations (both confined to cases that do not occur in a finite step, and tested): (a) the sign of an exactly-zero velocity component can differ, because a skipped row no longer adds +-0.0. Measured: numeric equality in 24 of 24 cases, byte-level differences in 0 of 24 (the active rows normally normalise the sign in both worlds), so this is possible but not observed. (b) With a non-finite velocity inside the solve, the reference writes NaN into its inactive rows' impulses before the step aborts; the optimized hinge leaves them at 0. Both abort with the same fault; state is byte-identical after the abort and over 120 recovery steps.
- Whole-trajectory digest (`Tools/d3_digest_harness.gd`, per-step MD5 chain of all bodies and all constraint state): base `e539099` versus the candidate gave identical chains in 7 of 7 scenarios: ride (2400 steps), wheelie (2400), idle/fall (2400), PID steering with mode switches (1800), hard steering (1800), seeded random inputs and mode switches (3000), and an injected solver fault (1500 steps, 2 aborted steps). In these runs 22-30 % of all hinge row slots were inactive (motor off, limits off).
- Full suite with the change: 858 passed, 0 failed, 0 skipped (24,010 checks); base 843 / 22,938.

**Measured outcome (agent-run headless benchmark; NOT owner-machine validation).** Environment: Godot 4.7.stable.official.5b4e0cb0f (official Linux editor binary run `--headless`, not an export template), Linux x86_64, 1 vCPU Intel Xeon 2.1 GHz sandbox, `Tools/d3_benchmark.gd`, 1,400 steps per run of which 200 are warm-up. Fixed-step time only (no frame time or FPS was measured). Six paired repetitions, base and optimized interleaved with the order alternated per repetition. The scenarios are synthetic and are NOT the D2 recording populations: `straight` (throttle 1, no steering, motor never active), `steerwin` (throttle 1 with small steering windows; the bike topples after about 13 m), `wheelie` (throttle 1 plus 3000 N*m pitch pulses; front tyre unloaded for roughly 100 steps per pulse) and `box` (no input; the bike tips over and lies on its box contacts). The `box` run did NOT reach the D2 proxy of `box_contact.physical_us > 1000` (about 650-1100 us on this machine during the lie-down), so it is labelled "bike down", not "high box workload". A real riding workload needs the owner's interactive recording.

Per-run step time, profiling OFF (microseconds per fixed step, mean of 1,200 steps after 200 warm-up steps; ratio = optimized / base for the same repetition, order alternated per repetition):

| Scenario | Rep | Base mean | Optimized mean | Ratio (mean) | Base median | Optimized median | Ratio (median) |
|---|---|---|---|---|---|---|---|
| straight | 1 | 4225 | 4179 | 0.989 | 4072 | 3908 | 0.960 |
| straight | 2 | 4253 | 4144 | 0.974 | 4027 | 3869 | 0.961 |
| straight | 3 | 4423 | 4018 | 0.908 | 4092 | 3845 | 0.940 |
| straight | 4 | 4170 | 4073 | 0.977 | 3996 | 3883 | 0.972 |
| straight | 5 | 4209 | 5097 | 1.211 | 4070 | 4747 | 1.166 |
| straight | 6 | 4327 | 3909 | 0.904 | 3987 | 3809 | 0.955 |
| steerwin | 1 | 3966 | 3937 | 0.993 | 3872 | 3848 | 0.994 |
| steerwin | 2 | 4148 | 3746 | 0.903 | 4063 | 3697 | 0.910 |
| steerwin | 3 | 4446 | 3649 | 0.821 | 4457 | 3616 | 0.811 |
| steerwin | 4 | 4052 | 3957 | 0.976 | 3930 | 3798 | 0.966 |
| steerwin | 5 | 4497 | 4012 | 0.892 | 4198 | 3772 | 0.899 |
| steerwin | 6 | 3835 | 3609 | 0.941 | 3772 | 3619 | 0.959 |
| wheelie | 1 | 4014 | 3549 | 0.884 | 3993 | 3750 | 0.939 |
| wheelie | 2 | 4010 | 3571 | 0.891 | 4011 | 3751 | 0.935 |
| wheelie | 3 | 4106 | 3813 | 0.929 | 4042 | 3802 | 0.941 |
| wheelie | 4 | 3930 | 3598 | 0.915 | 3957 | 3711 | 0.938 |
| wheelie | 5 | 3818 | 3696 | 0.968 | 3947 | 3766 | 0.954 |
| wheelie | 6 | 3964 | 3752 | 0.946 | 3967 | 3809 | 0.960 |
| box | 1 | 3397 | 3504 | 1.032 | 3230 | 3020 | 0.935 |
| box | 2 | 3364 | 3238 | 0.963 | 3232 | 3036 | 0.939 |
| box | 3 | 4084 | 3273 | 0.802 | 3378 | 3017 | 0.893 |
| box | 4 | 3512 | 3303 | 0.941 | 3280 | 3071 | 0.936 |
| box | 5 | 4172 | 3200 | 0.767 | 3329 | 3029 | 0.910 |
| box | 6 | 3483 | 3398 | 0.975 | 3250 | 3151 | 0.970 |

Summary over the 6 paired repetitions (per-run step medians; spread = max/min of the per-run medians):

| Scenario | Base median of medians (min-max) | Optimized median of medians (min-max) | Paired ratio median (min-max) | Optimized faster in |
|---|---|---|---|---|
| straight | 4048 (3987-4092) | 3876 (3809-4747) | 0.960 (0.940-1.166) | 5/6 |
| steerwin | 3996 (3772-4457) | 3734 (3616-3848) | 0.935 (0.811-0.994) | 6/6 |
| wheelie | 3980 (3947-4042) | 3758 (3711-3809) | 0.940 (0.935-0.960) | 6/6 |
| box | 3265 (3230-3378) | 3032 (3017-3151) | 0.936 (0.893-0.970) | 6/6 |

Profiler overhead on this sandbox (timers only vs profiling off, same tree, median of per-run means; informational):

| Scenario | Tree | Off mean | Timers mean | Overhead |
|---|---|---|---|---|
| straight | base | 4239 | 4503 | +6.2 % |
| straight | optimized | 4109 | 4264 | +3.8 % |
| steerwin | base | 4100 | 4344 | +5.9 % |
| steerwin | optimized | 3841 | 4153 | +8.1 % |
| wheelie | base | 3987 | 4122 | +3.4 % |
| wheelie | optimized | 3647 | 3754 | +2.9 % |
| box | base | 3498 | 3801 | +8.7 % |
| box | optimized | 3288 | 3553 | +8.1 % |

Per-class attribution (timers on, 3 repetitions, median of runs, microseconds per step): hinge physical 611 -> 431 (straight), 621 -> 454 (steerwin), 606 -> 411 (wheelie), 611 -> 417 (box); hinge split 437 -> 392, 442 -> 411, 421 -> 383, 442 -> 395; hinge prepare 96 -> 105, 97 -> 105, 92 -> 96, 93 -> 102 (the cost of rebuilding the lists). The profiled core step fell by 240, 185, 358 and 241 us. The saving follows the share of skipped rows (about 30 % of hinge row slots) and amounts to roughly 4-8 % of the whole step in these runs.

**Owner-machine results (REPORTED by the owner; the agent did not run them; the raw output files `bench_off.txt` and `bench_timers.txt` were supplied by the owner and analysed by the agent).** Machine: AMD Ryzen 5 2600, Windows 10 Pro, Godot 4.7.2.stable.official.ed1daf0bf, `--headless`, the same `Tools/d3_digest_harness.gd` and `Tools/d3_benchmark.gd` on a base tree (`e539099`) and a candidate tree (`e539099` plus the D3-1 patch applied with `git am`), same scenarios and procedure as above (`TESTING.md`, Stage D3 validation).
- Digest harness: base versus candidate IDENTICAL in 7 of 7 scenarios (ride, wheelie, idle, pid, hardsteer, random, fault), on the owner's Godot build and CPU. (Chain values are build-specific and are not recorded here; only base-versus-candidate equality is meaningful.)
- Benchmark, profiling off, 6 paired repetitions, order alternated, fixed-step time only (frame time and FPS not measured). `final_z` was identical for base and candidate in all 24 pairs, i.e. both trees ran the same trajectory.

| Scenario | Base median of per-run medians (min-max), us | Optimized (min-max), us | Paired median ratio (min-max) | Gain | Optimized faster in |
|---|---|---|---|---|---|
| straight | 9,407 (9,380-9,583) | 8,916 (8,864-9,036) | 0.946 (0.942-0.955) | 5.4 % (492 us) | 6/6 |
| steerwin | 9,202 (9,187-9,250) | 8,742 (8,713-8,806) | 0.950 (0.942-0.957) | 5.0 % (460 us) | 6/6 |
| wheelie | 9,256 (9,218-9,283) | 8,822 (8,743-8,877) | 0.953 (0.942-0.959) | 4.7 % (434 us) | 6/6 |
| box (bike down) | 7,798 (7,739-7,896) | 7,327 (7,275-7,393) | 0.938 (0.923-0.950) | 6.2 % (472 us) | 6/6 |

- The per-run mean ratio gives the same picture (median 0.941-0.953, worst single pair 0.975). The per-run p95 step time also improves (median ratios 0.945-0.968); individual p95 pairs are noisy (one `wheelie` pair at 1.006), so p95 is supporting evidence only. The owner-machine run-to-run spread (about 1-3 % of the median) is much smaller than the gain, unlike in the agent's 1-vCPU sandbox.
- Per-class attribution, timers on, 3 repetitions, median of runs, microseconds per step (base -> optimized): hinge physical 1,416 -> 996 (straight), 1,405 -> 1,003 (steerwin), 1,416 -> 988 (wheelie), 1,419 -> 997 (box), about -30 %; hinge split 1,027 -> 928, 1,039 -> 933, 1,027 -> 918, 1,057 -> 962; hinge prepare 209 -> 223, 208 -> 223, 209 -> 223, 213 -> 227 (the list rebuild, about +14 us); profiled core step 9,627 -> 9,154, 9,397 -> 8,916, 8,916 -> 8,362, 8,295 -> 7,786.
- Profiler overhead on the owner's machine (timers versus off, per-run mean, informational): +4.6 % to +7.5 % across the eight scenario/tree combinations.
- Absolute step times on the owner's machine (about 9 ms) are about twice the agent sandbox's (about 4 ms) in these headless runs; this is a property of that machine and build, not a regression (base and candidate are measured on the same machine). The scenarios remain synthetic, and the `box` run was not checked against the D2 high-box proxy (`box_contact.physical_us > 1000`).
- NOT DONE: owner interactive riding recording with the candidate; D2 riding population comparison; frame time/FPS.

**Decision.** Retained: the hinge-class improvement is repeatable (physical time down by about 30 % in both environments), the whole-step median is faster in all four scenarios in both environments (agent sandbox: paired median ratio 0.935-0.960, faster in 5-6 of 6 pairs; owner machine: 0.938-0.953, faster in 6 of 6 pairs in every scenario) and no scenario regressed. The sandbox spread is large (single runs between 0.81 and 1.21 of base), so the sandbox figure is only a few percent; the owner-machine figure, about 5 % of the fixed step, is the better estimate. Acceptance and merge remain the owner's decision. Profiler overhead in the table is informational (3 repetitions) and is not a claim about the owner's machine.

**Revised understanding.** The hinge is a modest part of the step (about 1,150 us of about 4,100 us in the base: prepare, physical and split); skipping its inactive rows removes roughly a fifth of that. The remaining D3 candidates (D3-2 to D3-5) were not attempted here.

## 13. Stage D3-2 outcome: one-sided static-ground update of the tyre normal rows (§6.2, candidate 2)

**Status:** implemented, equivalence-tested and measured by the implementing agent in a headless sandbox, and re-run by the owner on the owner's machine (digest harness, A/B benchmark, interactive recordings; REPORTED below, the agent did not run them); **retained on that evidence; not accepted: acceptance and merge are the owner's decision.** Base: `main` `ff8fa8d` (PR #38 merged, D3-1 included). Commit and delivery identity are in `HANDOFF.md`.

**Implementation (tyre normal rows only; box-contact rows, the split path, `ConstraintRow`, `SimConstraint`, the solver and everything in section 5 of the assignment untouched).**
- `VelocityJacobianRow.solve_one_sided()`: `solve()` without the body-A terms. The B-side expressions keep their operands and order (`cdot = linear_b.dot(v_b) + velocity_angular_b.dot(w_b)`, then bias/softness, the clamp, the accumulated impulse, `linear_b * (inverse_mass_b * delta)` and `inverse_inertia_world_b * (angular_b * delta)`); `velocity_angular_b` (measured) and `angular_b` (the wrench) stay separate.
- `TirePatchNormalSupport._ground_is_inert()` is evaluated in **every `prepare()`** and stored in `_ground_inert`: body A must have `inverse_mass == 0`, `inverse_inertia_world` equal to the zero basis, and linear and angular velocity that are exactly **+0.0** in every component. The label "static" is not trusted; NaN, any non-zero value and a `-0.0` component send the support to the general update. `_solve_normal_rows()` dispatches per physical iteration: one-sided rows if the flag is set, otherwise `SimConstraint.solve_iteration()` (every row's unchanged `solve()`). Row order, bounds, warm start, split pass, aggregate, tangential response and the profiled branches are unchanged. The flag is false before the first `prepare()`.
- Why +0.0 and not `== 0`: the general update turns a `-0.0` ground velocity into `+0.0` (`-0.0 + (+0.0)`), the one-sided update would leave it; the strict guard keeps every compared byte equal.
- Correction after the PR #39 review (Finding 1; see the follow-up subsection at the end of this section): the flag is now evaluated at the end of `_update_rows()` and additionally requires `linear_a`, `angular_a` and `velocity_angular_a` of every active row to be finite; a non-finite omitted Jacobian runs the unchanged general update.

**Equivalence evidence (byte level, no tolerance; the numbers of this block are those of the original delivery, the follow-up subsection below adds 6 tests and 106 checks and gives the current totals).**
- Frozen references: `Tests/reference_velocity_jacobian_row_d3.gd` (the row at `ff8fa8d`, verbatim) and `Tests/reference_tire_patch_normal_support_d3.gd` (the live support with `_solve_normal_rows()` pinned to the general loop). New tests: `Tests/test_tire_one_sided_ground_row.gd`, 20 tests, 361 checks.
- Row level, inert ground, free / bottoming (clamped) / closed bounds, 120 random rows over 6 consecutive solves: bytes equal in 120 of 120 cases. The general `solve()` equals the frozen row bytewise for an inert, a moving-static and a dynamic body A. Finite overflow inputs: bytewise identical. NaN and inf inputs: the row fields and body B equal the frozen row's; the one **documented difference** (fault path only, same class as D3-1) is that the general update writes NaN into the GROUND's velocity (`0 * NaN`) and the one-sided update leaves it at exactly 0. The step aborts in both and `SimWorld` restores every body; verified bytewise at world level (below).
- Guard: true for the production-like ground; false for a static ground with a tiny non-zero linear or angular velocity, with NaN, with a non-zero inverse inertia, and for a dynamic body A; re-evaluated in both directions every step; a `-0.0` ground takes the general path for the first step only (which writes `+0.0`) and the run equals the frozen support bytewise.
- Support level, whole `world.step()` trajectories against the frozen support, per-step digest of both bodies and every script variable of the support (all rows field by field including `velocity_angular_*`, the warm-start dictionary, tangential carried impulses, aggregate, tyre-response state): unbottomed settling with spin and speed; persistently bottomed samples (more than 100 bottomed steps); a hop with separation and re-contact; camber + yaw + lateral motion; the Stage B patch without a tyre; a static ground with a non-zero vertical velocity and tilted spin (general path on every step); toggles during one run (ground starts and stops moving, surface friction changes); a dynamic body A driven in place. All bytewise identical on every step. The existing tyre suites (`test_tire_patch_normal_support`, `test_tire_patch_force_integration`, `test_tire_regression`, the motorcycle patch integration tests) pass unchanged.
- Fault path: a NaN written into the wheel velocity inside the solve: both supports abort with the same fault, the state after the abort and warm-start reset and during 90 recovery steps is bytewise identical.
- Defect injection (all detected, each with a passing control): a bypassed guard and a guard that only checks the static label, both on a ground that moves vertically; a guard evaluated once and never again; a one-sided row that measures the wrench Jacobian; a one-sided row without the bound clamp. (A ground moving horizontally or spinning about the vertical axis has exactly zero effect on a normal row; the injected scenarios use a vertical velocity and a tilted spin so that a wrong path is observable.)
- Whole-motorcycle digest (`Tools/d3_digest_harness.gd`, `main` `ff8fa8d` versus the candidate): identical per-step chains in 7 of 7 scenarios (ride, wheelie, idle, pid, hardsteer, random with mode switches, injected fault with 2 aborted steps). The harness now also excludes the new private flag `_ground_inert`, which the base tree does not have.
- Full suite: 878 passed, 0 failed, 0 skipped, 24,371 checks (base `ff8fa8d`: 858 passed, 24,010 checks).

**Measured outcome (agent-run headless, 1-vCPU sandbox, Godot 4.7.stable.official.5b4e0cb0f; NOT owner-machine validation).** Fixed-step time only (frame time and FPS were not measured). Scenarios are the synthetic D3 scenarios: `straight` (throttle 1, no steering, both tyres in contact), `steerwin` (throttle 1, small steering windows; the bike topples after about 13 m), `wheelie` (throttle 1 plus 3000 N*m pitch pulses; the front tyre is unloaded for roughly 100 steps per pulse) and `box` (no input; the bike tips over and lies down). None is the D2 riding population, and `box` was not checked against the D2 proxy `box_contact.physical_us > 1000`.
- Method change, recorded honestly: a first series with separate base and candidate processes (6 interleaved repetitions, `Tools/d3_benchmark.gd`) was **discarded**: in that session the same tree varied between about 3,400 and 6,300 us from run to run (paired ratios 0.66-1.32), so no conclusion could be drawn. The series below was measured with `Tools/d3_ab_benchmark.gd`, which steps two identical motorcycle worlds ALTERNATELY in one process (production build versus the same build with the reference support, i.e. the pre-change general update, order swapped every other pair), so machine noise hits both equally. The trajectories of the two worlds were identical at the end of every run. The first 200 pairs are warm-up and excluded; each run is 1,200 measured pairs.
- Profiling off, 6 runs per scenario (microseconds per step; ratio = one-sided / general, per run the median of the per-pair ratios):

| Scenario | Run | One-sided median (us) | General median (us) | Paired ratio median (q25-q75) | One-sided faster in pairs | Identical trajectories |
|---|---|---|---|---|---|---|
| straight | 1 | 3890 | 4238 | 0.920 (0.893-0.948) | 89 % | true |
| straight | 2 | 5418 | 5917 | 0.914 (0.897-0.933) | 94 % | true |
| straight | 3 | 3820 | 4155 | 0.918 (0.901-0.935) | 96 % | true |
| straight | 4 | 3669 | 4000 | 0.917 (0.897-0.936) | 92 % | true |
| straight | 5 | 4951 | 5471 | 0.918 (0.897-0.938) | 94 % | true |
| straight | 6 | 5317 | 5800 | 0.915 (0.894-0.935) | 92 % | true |
| steerwin | 1 | 3459 | 3783 | 0.971 (0.927-0.996) | 79 % | true |
| steerwin | 2 | 4045 | 4199 | 0.969 (0.923-1.004) | 72 % | true |
| steerwin | 3 | 3669 | 3866 | 0.973 (0.931-0.999) | 76 % | true |
| steerwin | 4 | 4731 | 4849 | 0.974 (0.929-1.004) | 72 % | true |
| steerwin | 5 | 5199 | 5456 | 0.973 (0.935-1.001) | 74 % | true |
| steerwin | 6 | 4715 | 4770 | 0.973 (0.939-1.000) | 75 % | true |
| wheelie | 1 | 3796 | 4129 | 0.921 (0.896-0.952) | 90 % | true |
| wheelie | 2 | 3836 | 4184 | 0.924 (0.905-0.951) | 90 % | true |
| wheelie | 3 | 5251 | 5697 | 0.929 (0.905-0.959) | 89 % | true |
| wheelie | 4 | 3666 | 4004 | 0.924 (0.897-0.961) | 87 % | true |
| wheelie | 5 | 4110 | 4451 | 0.932 (0.901-0.968) | 85 % | true |
| wheelie | 6 | 3712 | 4072 | 0.926 (0.897-0.958) | 89 % | true |
| box (bike down) | 1 | 3872 | 4027 | 0.975 (0.925-1.005) | 71 % | true |
| box (bike down) | 2 | 4538 | 4539 | 0.982 (0.940-1.003) | 72 % | true |
| box (bike down) | 3 | 4600 | 4668 | 0.979 (0.953-0.995) | 80 % | true |
| box (bike down) | 4 | 3599 | 3867 | 0.971 (0.928-0.999) | 76 % | true |
| box (bike down) | 5 | 4959 | 5015 | 0.980 (0.944-1.003) | 73 % | true |
| box (bike down) | 6 | 3259 | 3352 | 0.975 (0.947-0.994) | 80 % | true |

| Scenario | One-sided median of run medians (min-max) | General (min-max) | Paired ratio, median of the 6 runs (min-max) | Gain | One-sided faster in pairs (min-max over runs) |
|---|---|---|---|---|---|
| straight | 4420 (3669-5418) | 4854 (4000-5917) | 0.917 (0.914-0.920) | 8.3 % | 93 % (89-96) |
| steerwin | 4380 (3459-5199) | 4484 (3783-5456) | 0.973 (0.969-0.974) | 2.7 % | 75 % (72-79) |
| wheelie | 3816 (3666-5251) | 4156 (4004-5697) | 0.925 (0.921-0.932) | 7.5 % | 89 % (85-90) |
| box (bike down) | 4205 (3259-4959) | 4283 (3352-5015) | 0.977 (0.971-0.982) | 2.3 % | 74 % (71-80) |

- Per-class attribution, D1 timers attached to both worlds (the profiler adds overhead to both equally; 3 runs, median of runs):

| Scenario | Quantity (us per step unless noted) | One-sided | General | Ratio |
|---|---|---|---|---|
| straight | front normal rows | 360.4 | 580.1 | 0.621 |
| straight | rear normal rows | 281.9 | 451.1 | 0.625 |
| straight | front normal rows, ns per row-iteration | 642.5 | 1034.1 | 0.621 |
| straight | rear normal rows, ns per row-iteration | 652.5 | 1044.2 | 0.625 |
| straight | front tyre physical stage | 654.6 | 880.0 | 0.744 |
| straight | rear tyre physical stage | 535.6 | 711.0 | 0.753 |
| straight | front tyre split stage | 109.6 | 111.4 | 0.984 |
| straight | rear tyre split stage | 89.5 | 86.0 | 1.041 |
| straight | hinge physical (unchanged class, noise reference) | 509.9 | 494.4 | 1.031 |
| straight | profiled core step | 4348.8 | 4712.0 | 0.923 |
| steerwin | front normal rows | 95.3 | 153.3 | 0.621 |
| steerwin | rear normal rows | 218.5 | 347.0 | 0.630 |
| steerwin | front normal rows, ns per row-iteration | 669.9 | 1078.0 | 0.621 |
| steerwin | rear normal rows, ns per row-iteration | 713.5 | 1133.1 | 0.630 |
| steerwin | front tyre physical stage | 189.6 | 248.3 | 0.763 |
| steerwin | rear tyre physical stage | 496.3 | 623.6 | 0.796 |
| steerwin | front tyre split stage | 38.8 | 38.8 | 1.001 |
| steerwin | rear tyre split stage | 73.2 | 72.8 | 1.006 |
| steerwin | hinge physical (unchanged class, noise reference) | 551.2 | 545.7 | 1.010 |
| steerwin | profiled core step | 4740.5 | 4901.5 | 0.967 |
| wheelie | front normal rows | 270.3 | 433.1 | 0.624 |
| wheelie | rear normal rows | 281.7 | 452.9 | 0.622 |
| wheelie | front normal rows, ns per row-iteration | 661.6 | 1060.2 | 0.624 |
| wheelie | rear normal rows, ns per row-iteration | 668.7 | 1075.0 | 0.622 |
| wheelie | front tyre physical stage | 491.2 | 653.6 | 0.752 |
| wheelie | rear tyre physical stage | 531.6 | 705.6 | 0.753 |
| wheelie | front tyre split stage | 87.5 | 87.6 | 0.999 |
| wheelie | rear tyre split stage | 87.4 | 88.2 | 0.991 |
| wheelie | hinge physical (unchanged class, noise reference) | 510.5 | 509.8 | 1.001 |
| wheelie | profiled core step | 4182.5 | 4539.0 | 0.921 |
| box (bike down) | front normal rows | 81.8 | 129.3 | 0.633 |
| box (bike down) | rear normal rows | 164.4 | 256.8 | 0.640 |
| box (bike down) | front normal rows, ns per row-iteration | 674.3 | 1065.3 | 0.633 |
| box (bike down) | rear normal rows, ns per row-iteration | 724.1 | 1131.2 | 0.640 |
| box (bike down) | front tyre physical stage | 166.0 | 213.8 | 0.777 |
| box (bike down) | rear tyre physical stage | 444.4 | 540.7 | 0.822 |
| box (bike down) | front tyre split stage | 35.8 | 36.3 | 0.984 |
| box (bike down) | rear tyre split stage | 55.4 | 56.0 | 0.989 |
| box (bike down) | hinge physical (unchanged class, noise reference) | 522.0 | 513.0 | 1.018 |
| box (bike down) | profiled core step | 4090.7 | 4212.6 | 0.971 |

- The profiler overhead itself could not be measured here: comparing separate runs with the timers on and off gave differences between -9 % and +14 %, which is the sandbox drift, not overhead; no uninstrumented claim is derived from the timers-on runs (the whole-step figures above come from the profiling-off runs only). The existing no-profiler benchmark (`Tools/profile_overhead_benchmark.gd`) was not run.
- Reading: the cost of a normal row falls from 1,034-1,133 to 642-724 ns per row-iteration (-36 to -38 %) for both wheels, the tyre physical stage (both wheels, general -> one-sided, us per step) from 1591 to 1190 in `straight` and 1368 to 1016 in `wheelie` (about -25 %) and from 878 to 696 in `steerwin` and 747 to 604 when the bike is down (about -21 % and -19 %), and the fixed step by 8 % (straight, wheelie) or 2-3 % (steerwin, bike down). Normal-row time of both wheels per step, general -> one-sided, in us: straight 1,031 -> 642, wheelie 895 -> 553, steerwin 508 -> 322, bike down 382 -> 245; the absolute saving (about 390, 340, 190 and 140 us per step) follows the number of active rows, which is why the two scenarios with fewer active rows gain less. The split stage and the hinge class are unchanged (ratios 0.98-1.04: noise), as expected.
- Split path: not optimized. Its measured stage cost is 36-110 us per wheel per step (2.2-5.0 % of the profiled step for both wheels together) and it was not changed; evaluating it separately would need its own benchmark.

**Owner-machine results (REPORTED by the owner; the agent did not run them; the raw files `digest_*.txt`, `ab_p0.txt`, `ab_p1.txt` and ten `.jsonl` recordings were supplied by the owner and analysed by the agent).** Machine: AMD Ryzen 5 2600, Windows 10 Pro (10.0.19045), Godot 4.7.2-stable (official), debug build. The owner built a base tree (`ff8fa8d`) and a candidate tree (`ff8fa8d` plus the D3-2 patch applied with `git am`; the candidate recordings carry `git_commit` `724eadc`, the owner's local commit).
- Digest harness (`Tools/d3_digest_harness.gd`, run on both trees): IDENTICAL in 7 of 7 scenarios (ride, wheelie, idle, pid, hardsteer, random, fault; the fault run shows `aborted=2`). Chain values are build-specific and are not recorded.
- In-process A/B benchmark, profiling off (`Tools/d3_ab_benchmark.gd`, 6 runs per scenario, 1,200 measured pairs each, trajectories identical in every run). One-sided build versus the pre-change general update, microseconds per step:

| Scenario | Run | One-sided median (us) | General median (us) | Paired ratio median (q25-q75) | One-sided faster in pairs | Identical trajectories |
|---|---|---|---|---|---|---|
| straight | 1 | 8165 | 8859 | 0.922 (0.913-0.931) | 98 % | true |
| straight | 2 | 8221 | 8886 | 0.925 (0.917-0.933) | 99 % | true |
| straight | 3 | 8263 | 8952 | 0.924 (0.915-0.932) | 99 % | true |
| straight | 4 | 8273 | 8976 | 0.922 (0.912-0.931) | 99 % | true |
| straight | 5 | 8174 | 8857 | 0.922 (0.914-0.930) | 99 % | true |
| straight | 6 | 8197 | 8884 | 0.922 (0.913-0.931) | 98 % | true |
| steerwin | 1 | 8049 | 8672 | 0.974 (0.943-0.989) | 86 % | true |
| steerwin | 2 | 7982 | 8615 | 0.975 (0.946-0.988) | 90 % | true |
| steerwin | 3 | 8204 | 8843 | 0.973 (0.943-0.987) | 89 % | true |
| steerwin | 4 | 8191 | 8900 | 0.974 (0.942-0.989) | 89 % | true |
| steerwin | 5 | 8098 | 8723 | 0.975 (0.943-0.990) | 88 % | true |
| steerwin | 6 | 8041 | 8720 | 0.975 (0.942-0.988) | 89 % | true |
| wheelie | 1 | 8032 | 8699 | 0.928 (0.917-0.945) | 94 % | true |
| wheelie | 2 | 8151 | 8815 | 0.928 (0.916-0.948) | 91 % | true |
| wheelie | 3 | 8175 | 8850 | 0.928 (0.915-0.948) | 93 % | true |
| wheelie | 4 | 8115 | 8779 | 0.927 (0.917-0.945) | 94 % | true |
| wheelie | 5 | 8085 | 8736 | 0.928 (0.916-0.946) | 93 % | true |
| wheelie | 6 | 8053 | 8696 | 0.928 (0.916-0.945) | 92 % | true |
| box (bike down) | 1 | 7210 | 7334 | 0.978 (0.959-0.989) | 91 % | true |
| box (bike down) | 2 | 7328 | 7454 | 0.980 (0.958-0.988) | 91 % | true |
| box (bike down) | 3 | 7368 | 7503 | 0.979 (0.955-0.991) | 89 % | true |
| box (bike down) | 4 | 7198 | 7322 | 0.978 (0.960-0.990) | 91 % | true |
| box (bike down) | 5 | 7186 | 7292 | 0.980 (0.963-0.991) | 91 % | true |
| box (bike down) | 6 | 7207 | 7327 | 0.979 (0.959-0.988) | 92 % | true |

| Scenario | One-sided median of run medians (min-max) | General (min-max) | Paired ratio, median of the 6 runs (min-max) | Gain | One-sided faster in pairs (min-max over runs) |
|---|---|---|---|---|---|
| straight | 8209 (8165-8273) | 8885 (8857-8976) | 0.922 (0.922-0.925) | 7.8 % | 99 % (98-99) |
| steerwin | 8074 (7982-8204) | 8722 (8615-8900) | 0.974 (0.973-0.975) | 2.6 % | 89 % (86-90) |
| wheelie | 8100 (8032-8175) | 8758 (8696-8850) | 0.928 (0.927-0.928) | 7.2 % | 93 % (91-94) |
| box (bike down) | 7208 (7186-7368) | 7330 (7292-7503) | 0.979 (0.978-0.980) | 2.1 % | 91 % (89-92) |

- Per-class attribution, D1 timers on both worlds, 3 runs (median of runs):

| Scenario | Quantity (us per step unless noted) | One-sided | General | Ratio |
|---|---|---|---|---|
| straight | front normal rows | 775.1 | 1178.6 | 0.658 |
| straight | rear normal rows | 606.6 | 919.5 | 0.660 |
| straight | front normal rows, ns per row-iteration | 1381.7 | 2100.9 | 0.658 |
| straight | rear normal rows, ns per row-iteration | 1404.3 | 2128.6 | 0.660 |
| straight | front tyre physical stage | 1326.9 | 1732.6 | 0.766 |
| straight | rear tyre physical stage | 1111.7 | 1427.3 | 0.779 |
| straight | front tyre split stage | 245.3 | 246.7 | 0.994 |
| straight | rear tyre split stage | 192.9 | 193.8 | 0.995 |
| straight | hinge physical (unchanged class, noise reference) | 989.2 | 988.5 | 1.001 |
| straight | profiled core step | 8341.2 | 9085.5 | 0.918 |
| steerwin | front normal rows | 207.8 | 313.2 | 0.663 |
| steerwin | rear normal rows | 430.7 | 645.0 | 0.668 |
| steerwin | front normal rows, ns per row-iteration | 1391.5 | 2097.4 | 0.663 |
| steerwin | rear normal rows, ns per row-iteration | 1419.4 | 2125.6 | 0.668 |
| steerwin | front tyre physical stage | 375.4 | 480.4 | 0.781 |
| steerwin | rear tyre physical stage | 873.1 | 1086.8 | 0.803 |
| steerwin | front tyre split stage | 82.5 | 82.0 | 1.006 |
| steerwin | rear tyre split stage | 146.5 | 146.8 | 0.998 |
| steerwin | hinge physical (unchanged class, noise reference) | 1004.8 | 1000.4 | 1.004 |
| steerwin | profiled core step | 8620.1 | 8922.8 | 0.966 |
| wheelie | front normal rows | 561.5 | 854.9 | 0.657 |
| wheelie | rear normal rows | 587.0 | 887.2 | 0.662 |
| wheelie | front normal rows, ns per row-iteration | 1373.9 | 2091.7 | 0.657 |
| wheelie | rear normal rows, ns per row-iteration | 1393.9 | 2107.0 | 0.662 |
| wheelie | front tyre physical stage | 956.4 | 1249.7 | 0.765 |
| wheelie | rear tyre physical stage | 1049.1 | 1350.2 | 0.777 |
| wheelie | front tyre split stage | 183.9 | 184.7 | 0.996 |
| wheelie | rear tyre split stage | 188.2 | 188.7 | 0.997 |
| wheelie | hinge physical (unchanged class, noise reference) | 981.4 | 978.1 | 1.003 |
| wheelie | profiled core step | 7712.9 | 8305.3 | 0.929 |
| box (bike down) | front normal rows | 167.3 | 255.0 | 0.656 |
| box (bike down) | rear normal rows | 330.5 | 492.4 | 0.671 |
| box (bike down) | front normal rows, ns per row-iteration | 1378.8 | 2101.8 | 0.656 |
| box (bike down) | rear normal rows, ns per row-iteration | 1455.5 | 2168.6 | 0.671 |
| box (bike down) | front tyre physical stage | 301.9 | 389.6 | 0.775 |
| box (bike down) | rear tyre physical stage | 782.7 | 943.8 | 0.829 |
| box (bike down) | front tyre split stage | 69.6 | 69.7 | 0.999 |
| box (bike down) | rear tyre split stage | 118.1 | 117.7 | 1.004 |
| box (bike down) | hinge physical (unchanged class, noise reference) | 983.8 | 982.5 | 1.001 |
| box (bike down) | profiled core step | 7476.0 | 7711.6 | 0.969 |

- Profiler overhead on the owner's machine (one-sided world, timers on versus off; separate runs, informational): +6.3 % to +7.3 % across the four scenarios.

| Scenario | One-sided world, profiling off (us) | One-sided world, timers on (us) | Timers-on overhead |
|---|---|---|---|
| straight | 8209 | 8806 | +7.3 % |
| steerwin | 8074 | 8583 | +6.3 % |
| wheelie | 8100 | 8629 | +6.5 % |
| box (bike down) | 7208 | 7714 | +7.0 % |

- Interactive recordings (phase-profiled, `Scenes/motorcycle_test.tscn`, F4 armed, F9/F10): 3 ordinary-riding and 2 bike-down recordings per tree, base and candidate alternated in time; all ten carry `profiling.enabled = true` and the expected `git_commit` (`ff8fa8d` for the base files, `724eadc` for the candidate files). Per recording the first 120 steps and non-completed or faulted steps are excluded; the table gives the median over recordings of each recording's median (min-max over recordings). The hand-ridden inputs differ between recordings, so the comparison is shown for all steps and for a stratum matched on active tyre rows; the hinge and box-contact classes (not changed) are the noise reference. The values are instrumented step times (profiler overhead included in both trees equally), not frame times.

*Ordinary riding, all steps after the first 120* (base files 3, steps [3080, 2970, 2970]; candidate files 3, steps [3150, 3180, 3210]):

| Quantity (us per step unless noted) | Base median of recording medians (min-max) | Candidate (min-max) | Ratio |
|---|---|---|---|
| whole profiled step, median | 10995 (10929-11010) | 10186 (10158-10333) | 0.926 |
| whole profiled step, p95 | 11805 (11498-11925) | 10844 (10786-11125) | 0.919 |
| front tyre physical stage | 2151 (2137-2185) | 1689 (1680-1707) | 0.785 |
| rear tyre physical stage | 1650 (1626-1666) | 1329 (1308-1337) | 0.805 |
| front normal rows | 1457 (1445-1485) | 994 (987-1003) | 0.682 |
| rear normal rows | 1037 (1013-1051) | 718 (698-718) | 0.692 |
| front normal rows, ns per row-iteration | 2480 (2476-2506) | 1684 (1682-1713) | 0.679 |
| rear normal rows, ns per row-iteration | 2510 (2504-2521) | 1725 (1720-1753) | 0.687 |
| hinge physical (unchanged class, noise reference) | 1167 (1166-1171) | 1168 (1166-1184) | 1.001 |
| box-contact physical (unchanged) | 277 (277-279) | 277 (277-282) | 1.000 |
| active tyre rows, front | 29 (29-29) | 29 (29-29) | 1.000 |
| active tyre rows, rear | 20 (20-21) | 20 (20-21) | 1.000 |

*Ordinary riding, row-matched stratum (front 28-30 and rear 20-22 active rows)* (base files 3, steps [1088, 795, 786]; candidate files 3, steps [1059, 920, 975]):

| Quantity (us per step unless noted) | Base median of recording medians (min-max) | Candidate (min-max) | Ratio |
|---|---|---|---|
| whole profiled step, median | 10936 (10909-10964) | 10162 (10124-10264) | 0.929 |
| whole profiled step, p95 | 11398 (11290-11508) | 10637 (10492-10975) | 0.933 |
| front tyre physical stage | 2117 (2110-2120) | 1660 (1656-1679) | 0.784 |
| rear tyre physical stage | 1667 (1665-1670) | 1334 (1322-1347) | 0.800 |
| front normal rows | 1431 (1422-1434) | 974 (971-984) | 0.681 |
| rear normal rows | 1050 (1050-1055) | 720 (712-729) | 0.686 |
| front normal rows, ns per row-iteration | 2481 (2477-2502) | 1684 (1682-1707) | 0.679 |
| rear normal rows, ns per row-iteration | 2509 (2500-2514) | 1723 (1718-1743) | 0.687 |
| hinge physical (unchanged class, noise reference) | 1164 (1161-1165) | 1163 (1163-1177) | 0.999 |
| box-contact physical (unchanged) | 277 (277-278) | 277 (277-282) | 1.000 |
| active tyre rows, front | 29 (29-29) | 29 (29-29) | 1.000 |
| active tyre rows, rear | 21 (21-21) | 21 (21-21) | 1.000 |

*Bike down, front tyre unloaded (0 front rows)* (base files 2, steps [1704, 1674]; candidate files 2, steps [1785, 1725]):

| Quantity (us per step unless noted) | Base median of recording medians (min-max) | Candidate (min-max) | Ratio |
|---|---|---|---|
| whole profiled step, median | 8718 (8702-8734) | 8643 (8612-8674) | 0.991 |
| whole profiled step, p95 | 10142 (9610-10674) | 10016 (9397-10635) | 0.988 |
| rear tyre physical stage | 994 (991-996) | 858 (854-863) | 0.864 |
| rear normal rows | 466 (464-468) | 328 (325-331) | 0.704 |
| rear normal rows, ns per row-iteration | 2586 (2572-2600) | 1819 (1806-1833) | 0.704 |
| hinge physical (unchanged class, noise reference) | 1166 (1162-1170) | 1176 (1171-1182) | 1.009 |
| box-contact physical (unchanged) | 1618 (1613-1624) | 1626 (1621-1631) | 1.005 |
| active tyre rows, rear | 9 (9-9) | 9 (9-9) | 1.000 |

- In the bike-down recordings the front tyre has no active rows (0), the rear tyre has 9, and the box-contact class costs about 1,620 us per step (base 1,618, candidate 1,626): this recording state does reach the D2 high-box proxy (`box_contact.physical_us > 1000`), which the headless `box` scenario did not.
- Reading: on the owner's machine the one-sided update lowers the cost of a normal row from about 2,480-2,510 to 1,684-1,725 ns per row-iteration in ordinary riding (-31 to -32 %; the cost per row-iteration is higher than in the agent sandbox because the debug build and the profiler are slower there), the tyre physical stage by 20-22 % and the profiled step by about 7.4 % (the p95 by 8.1 %); the uninstrumented in-process A/B gives 7.2-7.8 % in the two scenarios with both tyres loaded and 2.1-2.6 % where the tyre rows are few. With the front tyre unloaded and the bike down, the whole profiled step improves by only 0.9 %: the 9 remaining rear rows save about 140 us, while the box contacts (about 1,620 us) and the hinges dominate. The unchanged hinge and box-contact classes differ by at most 0.9 % between trees (noise reference).
- NOT DONE: frame time and FPS (not measured); a front-unloaded (wheelie) interactive recording (not recorded; the headless `wheelie` scenario covers it); more than three riding recordings per tree.

**Decision.** Retained on this evidence: the row-level cost reduction is large and repeatable, the whole-step improvement exceeds the (small, in-process) spread in all four scenarios with the one-sided build faster in 71-96 % of all pairs, no scenario regressed, and the trajectories are bit-identical. The owner-machine results (digest identical in 7 of 7 scenarios, A/B ratios 0.922-0.979 with the one-sided build faster in 89-99 % of pairs, interactive riding -7.4 % of the profiled step, normal rows -31 to -32 % per row-iteration) agree with the agent-sandbox direction and are much tighter. Acceptance and merge remain the owner's decision.

**Revised understanding.** The normal rows are the largest single block of the tyre stage; removing the exact-zero ground terms removes more than a third of their cost, but the whole step gains less because the rest of the step (aggregate, tangential response, hinges, box contacts, integration) is unchanged. In the bike-down state the box-contact class (about 1,620 us of about 8,700 us) is larger than everything the tyre normal rows cost (about 330 us), which is why that state gains almost nothing here. Box-contact rows have the same ground structure (`BoxGroundContact`, plain `ConstraintRow`); extending the optimization to them is a separate change (not attempted).

### 13.1 Follow-up correction after the PR #39 review (Finding 1: finite omitted ground-side Jacobians)

**Status:** implemented and validated by the implementing agent (headless sandbox); not accepted; the owner-machine results above were measured on the version BEFORE this correction and were not repeated.

**Defect.** The guard established that body A is inert but not that the ground-side Jacobians omitted by `solve_one_sided()` are finite. `0 * inf` and `0 * NaN` are NaN, so with a non-finite ground-side Jacobian the general update produces a numerical fault that the one-sided update (which never evaluates those terms) hides. Mechanism: in `_update_rows()` the row Jacobian `angular_a = -(r_a x n)` with `r_a = sample position - body_a.position` is built in float32; a FINITE state can overflow it (wheel at +2e38 m and ground at -2e38 m on the x axis gives `angular_a = (0.04, NaN, -inf)`, with every position and velocity finite). `prepare()` then computes a NaN `K`, so `effective_mass` is set to 0 by the `denominator > min_denominator` test in both paths; the general `solve()` then gets `cdot = NaN` and faults, whereas the one-sided update ran silently with a dead row. Warm starting on: the unchanged warm start writes NaN into the ground's angular velocity (`0 * NaN`), which makes the ground ineligible from the next step on, so the optimized support reported the fault one step late; warm starting off: not reported in the first step. (Reproduced on the PR head `10c3358` before the fix.)

**Fix (tyre normal rows only).** `_ground_inert` is now assigned at the end of `_update_rows()` (cleared at its start, so any early return selects the general path) as `_ground_is_inert() and _omitted_a_terms_finite()`; `_omitted_a_terms_finite()` checks `linear_a`, `angular_a` and `velocity_angular_a` of every active row. It runs once per `prepare()` after the Jacobians exist; section 13.2 adds the checks that run per row iteration and per iteration (finite operands do not make the omitted products finite). A non-finite omitted Jacobian runs the unchanged general update; nothing is sanitised, clamped or skipped. The general solver, `ConstraintRow`, the split path and every other constraint are untouched; the frozen references are unchanged.

**Tests** (`Tests/test_tire_one_sided_ground_row.gd`, tests `g1`-`g6`): finite inert rows stay on the one-sided path, including 1e30 m separations (large but finite Jacobians are not excluded); the check covers each of the three omitted vectors and NaN, +inf and -inf on the first and last row; the overflow state is finite everywhere and rejects the one-sided path while the ground itself is still inert; the observable fault outcome (step aborted, the same fault message, identical state after the abort, three consecutive steps) equals the frozen general implementation with warm starting on and off; defect injection: a guard that ignores the omitted Jacobians (the pre-correction behaviour) lets the step succeed where the general implementation faults, and the comparison detects it, with the real guard as control; and the complement: with finite Jacobians neither implementation faults and they stay bytewise equal for 120 steps with warm starting on and off. Run against the pre-correction simulator code, the fault-outcome test (`g4`) and the real-guard control of `g5` fail.

**Validation (agent-run, Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless, 1-vCPU sandbox).** Full suite on the PR head before the change and with the correction: no failures, no skipped tests (recorded totals: `PROJECT_STATE.md`). Whole-motorcycle digest against `ff8fa8d`: identical in 7 of 7 scenarios (same chains as before the correction; fault run `aborted=2`). Fast-path regression measurement (in-process A/B, profiling off, 6 runs per scenario, trajectories identical in all 24 runs): paired ratio median before / after the correction 0.9173 / 0.9155 (straight), 0.9731 / 0.9743 (steerwin), 0.9247 / 0.9224 (wheelie), 0.9770 / 0.9762 (bike down); the differences (-0.0022 to +0.0011) are inside the run-to-run spread, so no impact of the once-per-step check on the fast path was measurable and no new performance claim is made.

### 13.2 Second correction after the PR #39 review (finite operands whose product overflows) and its performance cost

**Status:** implemented and validated by the implementing agent (headless sandbox); not accepted; the owner-machine results of section 13 were measured on the version before the corrections and were not repeated.

**Defect.** Section 13.1 made the omitted ground-side Jacobians finite, but the omitted general operation is `ground.inverse_inertia_world * (angular_a * delta)`: `angular_a * delta` is a float32 product that overflows although both operands are finite, and the ground's zero inverse inertia then turns the infinity into `0 * inf = NaN`. The next row reads it (`velocity_angular_a . ground.angular_velocity` in `cdot`), the wheel velocity becomes NaN and the step faults. The one-sided update omits all of this and completed the step silently. `max_impulse` is `INF`, so `delta` has no static bound and a check made once in `prepare()` cannot establish safety. Reproduction on the PR head `a89e907` (warm starting off; ground at x = -1.5e38 m and wheel at +1.5e38 m, so `angular_a` has a finite component of 3.0e38; wheel falling at 0.798, 5 and 20 m/s): the frozen general implementation aborts the step ("non-finite or invalid linear velocity ... after the constraint solve"), the PR head completes it.

**Fix (tyre normal rows only).**
- `VelocityJacobianRow.solve_one_sided()` computes the final `delta` (after the bound clamp) first and returns `false`, changing nothing, unless `delta * delta < one_sided_max_delta_squared`. A NaN or infinite `delta` fails the test. The bound is `one_sided_delta_limit_squared(angular_a)`: with `m = max(1, max|angular_a_i|)` the limit is `FLT_MAX (1 - 2^-20) / m`, set per row in every `prepare()` for a step that selected the one-sided path (a non-finite `angular_a` or a row without a bound accepts nothing).
- Why it covers every omitted A-side operation for an accepted row iteration: the ground's inverse mass and inverse inertia are exactly zero and its velocities exactly zero (checked in `prepare()` and at the start of every iteration), so the two A dot products of `cdot` are `finite * 0` sums, which are exact zeros for finite Jacobians. The linear update is `linear_a * (0 * delta)`: for a finite `delta` the scalar is exactly 0 and `linear_a * 0` is 0 for a finite `linear_a`, so it needs no magnitude bound. The angular update is the only one that can overflow: the float64 `delta` is narrowed to float32 and each product is rounded, each with relative error at most 2^-24, so under the bound every `|angular_a_i| |delta|` rounds to less than `FLT_MAX` (the margin 2^-20 is derived from those roundings, not tuned); the zero matrix then sees a finite vector. The bound is sufficient, not necessary: it can refuse a row whose product would not overflow, which only selects the general update.
- Fallback: on the first refusal the refused row and every later row of the iteration, and every later iteration of the step, run the unchanged general `solve()` in registration order (`_ground_inert` is cleared for the rest of the step). Returning to the one-sided update after one refused row would skip the NaN that the general update just wrote into the ground.
- `_ground_at_rest()`: at the start of every one-sided iteration the ground's linear and angular velocity must still be exactly zero (a NaN or infinity compares unequal). This is a second mechanism found in this round: the ground body is shared (front patch, rear patch, box contacts), and the unchanged warm start or another constraint's general update can write NaN into it after `prepare()` has selected the one-sided path. A single re-check at the end of the own `prepare()` (the first idea) would not see another constraint that runs later; the per-iteration test also runs after the warm start and before the first row solve, so it covers the warm-start route.
- Not changed: the general solver, `ConstraintRow`, the split path, other constraints, the frozen references, any parameter. Nothing is sanitised, clamped or skipped; rejected alternatives: a finite `max_impulse` (a physics change that would also allow a once-per-prepare bound), a magnitude threshold without a derivation, and a prepare-time check only.

**Tests** (`Tests/test_tire_one_sided_ground_row.gd`, `h1`-`h8`; the earlier row and guard tests were adapted: rows receive their bound, refusals are followed by the general solve, and the guard mutants also disable the second defence so that they still isolate the defect they target): `h1` the omitted product overflows for finite operands, the linear product never does, no overflowing row is accepted, every refused row changed nothing; `h2` fault message, step abort, rollback of every body and the complete state equal the frozen general implementation at 0.798, 5 and 20 m/s with warm starting off and on; `h3` mutants (PR head behaviour, bound ignoring the Jacobian magnitude, one-row fallback) complete the step silently where the frozen implementation faults, with the real support as control; `h4` the bound at 0, 0.5 and 0.999999 of the limit is accepted and bytewise equal to the frozen solve, at 1.000001, 2 and 1e30 of it refused without any state change, NaN or infinite `delta`, a missing bound and a non-finite `angular_a` refused; `h5` warm-start route: a constructed state (rows created by one real step, then a finite carried impulse of 1.2 N s per row, bodies moved to 1.5e38 m apart, wheel velocity matching the carried impulses so that no `delta` exceeds the bound) in which every warm-start product overflows; after the warm start the eligibility flag is still set, the ground test clears it at the first iteration, the outcome equals the frozen implementation, and the variant without the ground test completes the step silently (the bound alone does not see it); `h6` a constraint registered before the support writes NaN into the shared ground during an armed iteration: the real support and the frozen one fault identically, the variant without the ground test does not; `h7` hard landings with bottomed samples stay on the one-sided path on every step and bytewise equal to the frozen support; `h8` the PR head behaviour differs observably from the frozen implementation on the constructed input. Reproduction on the unmodified PR head (probe run in a pristine worktree): the frozen implementation faults and the PR head completes the step at all three speeds.

**Validation (agent-run, Godot 4.7.stable.official.5b4e0cb0f, Linux x86_64, headless, 1-vCPU sandbox).** Results (suite totals, digest): `PROJECT_STATE.md`. Digest against `ff8fa8d`: identical in 7 of 7 scenarios.

**Performance cost (agent-run; in-process interleaved A/B, `Tools/d3_ab_benchmark.gd`, profiling off, 6 runs per scenario and tree alternating the order, trajectories identical in every run; the PR head `a89e907` and the corrected tree measured in the same session).** Whole-step paired ratio median (one-sided / general; gain = 1 - ratio), PR head to corrected: straight 0.915 to 0.929 (gain 8.5 % to 7.1 %), wheelie 0.927 to 0.938 (7.3 % to 6.2 %), steerwin 0.971 to 0.976 (2.9 % to 2.4 %), bike down (`box`) 0.975 to 0.983 (2.5 % to 1.7 %); the one-sided build is faster in 64-91 % of pairs of the corrected tree (70-94 % at the PR head). Per row-iteration (profiling on, 4 runs, straight): the one-sided update goes from about 703 / 708 ns (front / rear) to about 767 / 769 ns, about +65 ns; the general update is unchanged (about 1,135 / 1,138 ns at the PR head, 1,122 / 1,126 ns corrected, within run-to-run noise); the profiled paired ratio is 0.923 at the PR head and 0.937 corrected. The cost comes from the delta test of every row iteration (a property read, a multiplication, a comparison and the returned flag) and the ground test of every iteration; they were not measured separately. This is not negligible: the correction removes roughly 15-20 % of the measured gain of D3-2 in every scenario, and a gain remains in all four. The per-run ratios of the two trees are separated for wheelie and bike down and overlap slightly for straight and steerwin (run ranges 0.910-0.922 against 0.920-0.935, and 0.965-0.980 against 0.975-0.982), so the direction is consistent but the size of the difference for those two is uncertain by about a percentage point.

**Remaining uncertainty and limits.**
- The overflow scenario needs positions of about 1e38 m; it is a robustness case, not an operating regime. Ordinary landings never leave the one-sided path (`h7`).
- Other constraints on the shared ground (box contacts) still use the general update; their own overflow behaviour was not changed or newly tested beyond `h6`, which uses a probe constraint.
- The ground test compares with zero, so a `-0.0` written into the ground mid-step would not be noticed. The code base never writes one (adding `-0` to `+0` gives `+0`), and `prepare()` still requires strict `+0`.
- The owner-machine benchmark and recordings of section 13 predate both corrections and were not repeated; the figures above are from a 1-vCPU sandbox.

## 14. Candidate 3 (D3-3): reuse the corner geometry in `BoxGroundContact.prepare()` (outcome)

**Status:** implemented, validated by the implementing agent (headless sandbox), retained on the measured evidence; delivered for owner review, not accepted. Base: `main` `e254796` (PR #39 merged). Owner-machine numbers: none yet.

**Change.** `BoxGroundContact.prepare()` evaluated `corner_geometry()` twice per corner per step for the same pose: once in `refresh()` (re-seating the anchors) and again for the activation test (section 6.3, Candidate 3). The body of `refresh()` is now `_refresh_geometry()`, which returns the geometry it computed; `refresh()` is a thin wrapper with unchanged behaviour and `prepare()` uses the returned geometry for the activation test. Nothing is cached between calls: the dictionary is a local value of one `prepare()`, so a geometry cannot outlive its pose. No other file of `Simulation/` changed. Why it is exact: `refresh()` writes only `refresh_count`, `geometry_valid`, the two local anchors, the local normal and the friction, and none of these is an input of `corner_geometry()` (box, corner index, body B pose, plane point and normal), so the second evaluation returned bit-identical values; the activation expression, the inactive path (rows disabled, carried impulses discarded) and the `refresh_count` semantics (one per `prepare()` with a valid box, none for an invalid box) are unchanged.

**Equivalence evidence (agent-run; results and totals: `PROJECT_STATE.md`).** `Tests/test_box_corner_geometry_reuse.gd` against the frozen contact `Tests/reference_box_ground_contact_d3.gd`, bytewise (no tolerance) on every contact field and row, every warm-start impulse, every body: a counting spy (one evaluation per `prepare()` against two in the reference); a random pose sweep of all corners; height scans across the exact activation threshold at one-float32-ulp resolution for five vertical velocities; invalid and non-finite geometry with recovery; the public `refresh()`; six box trajectories; an injected numerical fault, warm-start toggles, a manual reset and a friction change; the whole motorcycle with all 32 slots replaced by the reference (bike down and hard steering with a fault); defect injection (geometry of the previous step, culling the refresh as rejected in section 6.3, a drifted gap, a lost corner velocity), each detected, each with a passing control. Whole-motorcycle digest (`Tools/d3_digest_harness.gd`, now 8 scenarios: `topple` added, box activity counters added) against `e254796`: identical chains in every scenario, with box corners active in 78 (`wheelie`) to 2,684 (`random`) steps per scenario.

**Measurement (agent-run, in-process interleaved A/B, `Tools/d3_box_ab_benchmark.gd`; Intel Xeon 2.10 GHz, 1 vCPU, Ubuntu 24.04.5, Godot 4.7.stable.official.5b4e0cb0f headless; 1,200 measured pairs per run after 200 warm-up pairs; trajectories identical in every run).**

| Scenario (steps with an active box corner of 1,200) | Whole-step paired ratio, median of 6 runs (range of run medians) | One-sided faster in pairs |
|---|---|---|
| straight (0) | 0.9897 (0.9890-0.9984) | 61 % |
| wheelie (39) | 0.9882 (0.9854-0.9956) | 62 % |
| steerwin (906) | 0.9879 (0.9868-0.9904) | 62 % |
| bike down, `box` (953) | 0.9887 (0.9870-0.9943) | 64 % |
| hard steering, `hardsteer` (1,152) | 0.9903 (0.9866-0.9919) | 61 % |

`box_contact` prepare per step (profile 1, 4 runs per scenario; median of the per-run medians, reference B to candidate A; ratio A/B with the range of the run medians; saving in microseconds per step with its range):

| Population | B to A (us) | Ratio | Saving (us) |
|---|---|---|---|
| riding, `straight`, no active corner | 346 to 313 | 0.903 (0.897-0.909) | 32 (27-34) |
| front unloaded, `wheelie`, all steps | 347 to 309 (rounded) | 0.894 (0.882-0.904) | 36 (32-40) |
| bike down, all steps | 426 to 392 | 0.915 (0.909-0.918) | 35 (32-38) |
| bike down, no active corner (about 247 steps/run) | 334 to 297 | 0.899 (0.891-0.903) | 38 (31-39) |
| bike down, at least one active corner (about 953) | 450 to 414 | 0.918 (0.911-0.927) | 34 (31-43) |
| bike down, D2 timing proxy `box_contact.physical_us > 1,000` (about 99) | 602 to 550 | 0.932 (0.925-0.937) | 50 (37-54) |
| hard steering, all steps | 435 to 400 | 0.923 (0.914-0.930) | 34 (30-39) |
| hard steering, D2 timing proxy (about 248) | 538 to 482 | 0.925 (0.912-0.926) | 55 (31-58) |

The box physical and split stages (unchanged code) read 0.99-1.01 of the reference in every population: that is the noise floor of the method. The wheelie timing-proxy population (about 6 steps per run) is too small for any conclusion and is not used.

**Reading of the result.** The saving is about 30 us per step in every posture (about one microsecond per corner, 32 corners; the proxy populations also pay the activation work of more corners), repeatable in all 16 profiled runs and larger than its run-to-run spread, with no whole-step regression in any run. It is a small share of the step: the `box_contact` prepare is about 7-9 % of a step in these scenarios, so the whole-step effect is about 1 % (0.985-0.998), close to the spread of the whole-step runs of the less affected scenarios; the stage-level numbers above, not the whole-step ratio, are the evidence for this candidate. The candidate is retained under the rule of the assignment (stage improvement repeatable and above the spread, no material whole-step regression); it is not a significant frame-time gain by itself.

**Limits.** Sandbox timing on one virtual CPU, not the owner's machine or an interactive run; per-class times come from the D1 timers (the same instrumentation in both worlds); the number of repetitions is 6 (whole step) and 4 (profiled), above the required minimum of 3 and below the target of 7; the box contact costs outside `prepare()` were not changed.

## 15. Candidate 4 (D3-4): fuse the tyre aggregate into the normal-row loop (outcome: not retained)

**Status:** implemented, validated and benchmarked by the implementing agent (headless sandbox), then reverted under the retention rule of the assignment: the stage improvement that justified the change did not materialise. Base: `main` `2f021bb` (PR #40 merged). Nothing of the candidate is in the code base; the measured candidate is kept only as a reproducibility patch delivered with this change (`d3-4_candidate_not_retained.patch`, applies to `2f021bb`).

**Candidate (section 6.3, Candidate 4).** `_update_aggregate()` re-reads every row after the normal rows (a second pass over 22-28 rows per wheel per iteration, 20 iterations). The candidate formed the same sums (impulse, impulse-weighted position, same operands, same order, same finishing code) inside the normal-row loop of the iteration, only when the tyre response is live, and handed the result to `_solve_tire_iteration()` through a one-shot flag consumed in the same iteration (cleared at prepare, never carried; direct callers of `_solve_tire_iteration()`, the frozen D3-2 reference and mutants kept the unchanged re-summation). The three variants of the normal-row loop (one-sided, mid-iteration fallback, generic) were all covered.

**Equivalence was achieved.** Against a frozen copy of the whole base support the candidate was bytewise equal after every solver iteration (single wheel: zero, one and many rows, bottomed samples, zero load, non-finite aggregate, disabled response, invalid axes, separation, re-contact, row dropping, warm-start reset and toggles, an aborted step; whole motorcycle with both supports replaced), the whole-motorcycle digest against `2f021bb` was identical in all 8 scenarios, the full suite passed (after one correction: the D1 profiler test counts clock reads, so the profiled path keeps its two reads around the, now empty, aggregate step), and defect injection (reversed summation order, stale aggregate, dropped row, float32 operands) was detected. The sums are bit-identical; the question was only speed.

**Measurement (agent-run in-process interleaved A/B, `--profile=1`, Intel Xeon 2.10 GHz, 1 vCPU, Godot 4.7.stable.official.5b4e0cb0f headless; 4 runs per scenario, 1,200 measured pairs per run after 200 warm-up pairs; trajectories identical in every run).** Whole-step paired ratio candidate / base (below 1 would be a gain): `straight` 1.0045 (run medians 1.0030-1.0208), `wheelie` 1.0052 (1.0021-1.0105), bike down `box` 1.0078 (1.0050-1.0101); the candidate was faster in 47 %, 46 % and 42 % of the pairs. Per wheel, medians over the steps with active rows (base to candidate, microseconds; front f, rear r):

| Scenario, wheel | Normal rows | Aggregate timer | Rows + aggregate | Ratio of rows + aggregate (range of run medians) | Whole tyre stage ratio |
|---|---|---|---|---|---|
| straight, f | 428 to 564 | 121 to 4 | 550 to 568 | 1.007 (1.001-1.071) | 1.005 |
| straight, r | 329 to 434 | 94 to 4 | 424 to 438 | 1.009 (1.004-1.078) | 1.006 |
| wheelie, f | 428 to 544 | 120 to 4 | 548 to 549 | 1.005 (0.993-1.061) | 0.997 |
| wheelie, r | 331 to 430 | 96 to 4 | 428 to 434 | 1.014 (1.000-1.057) | 1.006 |
| box, f | 452 to 598 | 126 to 4 | 578 to 601 | 1.009 (0.996-1.035) | 1.003 |
| box, r | 180 to 253 | 66 to 4 | 248 to 258 | 1.032 (1.030-1.043) | 1.021 |

Per row-iteration (rows plus aggregate, ns): straight f 961 to 989, r 974 to 1,006; wheelie f 929 to 935, r 931 to 945; box f 1,048 to 1,068, r 1,242 to 1,297. The tangential stage (unchanged code) reads 0.98-1.00 of the base. A second implementation (an index loop over the rows that have positions, removing the per-row bound test and counter) was measured once (`straight`, 500 pairs, profile on): rows plus aggregate 1.034 (front) and 1.046 (rear) of the base, tyre stage 1.025 and 1.033, whole step 1.0145; it was not pursued. The aggregate timer of the candidate holds only the two clock reads that remain in the profiled path, so rows plus aggregate is the comparable quantity.

**Reading of the result.** The aggregate timer collapses as intended (about 100-125 us per step and wheel), but the normal-row time grows by almost the same amount: the saving expected from removing the second loop was only the loop overhead and the row indexing, while the per-row work that dominates the re-summation (reading the row's impulse, fetching its position, four multiply-adds in float64) is still done once per row per iteration, now inside the loop that also solves the row, together with an added bound test and counter. The measurements are consistent with most of the D2 aggregate sub-phase (section 6.3) being that per-row arithmetic and those property reads, not loop overhead (an interpretation of the numbers, not separately measured). No cell shows an improvement beyond its run-to-run spread; the whole step is slightly slower in every run. Under the retention rule (stage improvement repeatable and above the spread, no material whole-step regression) the candidate is not retained.

**Limits.** Sandbox timing on one virtual CPU, not the owner's machine; whole-step medians are from the profiled runs (the same instrumentation in both worlds), a series with profiling off was not run; 4 repetitions per scenario (the minimum is 3); the `hardsteer` and `steerwin` scenarios were not measured for this candidate because the three measured workloads already agree; the second implementation rests on a single run. A different algorithm (not a rearrangement of the same per-row operations) is outside this candidate.

## 16. D3-5: evidence study for Candidates 5 and 6 (no implementation)

**Status:** evidence only; neither candidate is implemented and no file of `Simulation/` or `Tests/` changed. Base: `main` `f7d9a67` (PR #41 merged). Tool: `Tools/d3_5_evidence_benchmark.gd` (benchmark only). Agent-run on a sandbox: Intel Xeon 2.10 GHz, 1 vCPU, Ubuntu 24.04.5, Godot 4.7.stable.official.5b4e0cb0f headless; 7 repetitions, no other Godot process during the measurements; medians of per-run medians (range in brackets). **Request to the owner: authorisation to implement Candidate 6 (section 16.4); Candidate 5 is not requested now.**

### 16.1 Workloads (1,200 measured steps per run after 200 warm-up; the pass without and the pass with the profiler ended with equal final chassis position, orientation and linear velocity in every run; no per-step or whole-world state comparison was made)

| Per step (us unless stated) | Riding (`straight`) | Front unloaded (`wheelie`) | Bike down (`box`) |
|---|---|---|---|
| fixed step, no profiler | 4,173 (3,311-4,280) | 4,069 (3,938-4,238) | 3,551 (3,028-3,620) |
| tyre sampling + row build, both wheels (timers) | 635 | 603 | 302 |
| compressed samples (front + rear) | 27 + 22 | 26 + 22 | 0 + 9 |
| hinge prepare / physical / split (timers) | 116 / 487 / 448 | 112 / 484 / 435 | 110 / 479 / 455 |
| active hinge rows per iteration / of which angular-only (physical; split) | 22 / 10; 8 | 22 / 10; 8 | 22 / 10; 9 |

High box workload (D2 timing proxy `box_contact.physical_us > 1,000`): the bike-down run has about 48 such steps per run (step 3,564 us; 9 compressed samples, hinge counts as above), the wheelie about 6 (too few to use). The proxy is a timing proxy, not proof of posture or active-corner count. Profiler overhead on this machine could not be resolved (`Tools/profile_overhead_benchmark.gd`, 3 repetitions: timers only -3 % with an 18 % spread, recording +16 %), so shares below use the uninstrumented step and the profiled stage times are approximate.

### 16.2 Candidate 5: per-compressed-sample dictionaries (sampler and `soft_coefficients()`)

Each compressed sample allocates two dictionaries per step: the 9-key sample (about 1,012 bytes of static memory) and the 2-key coefficient pair (about 564 bytes): about 98 / 96 / 18 allocations per step (about 77 KB per riding step), plus the containers. Isolated micro-benchmark of the same statements (28 samples; current against a float64 packed or inline form): storage and reads 41.2 to 5.4 us, coefficients 20.2 to 6.4 us, that is about 1.77 us saved per compressed sample at most. Upper bound per step: riding 87 us (2.1 %), wheelie 85 us (2.1 %), bike down and high-box proxy 16 us (0.45 %). The real `sample_compressed()` call costs about 152 (front, 30 compressed) and 141 us (rear, 22), dominated by the 432-sample loop, which this candidate does not touch.

**Assessment:** measurable in riding and wheelie, negligible with the bike down. It needs a coordinated change of the sampler's return format, its consumers and the reference sampler tests, and a packed form must be float64 (a `PackedFloat32Array` would silently change values). Smaller bound and larger change than Candidate 6: **not requested now**; not rejected.

### 16.3 Candidate 6: skip the zero linear-Jacobian terms of hinge rows

Five of the eight hinge row types (two axis rows, motor, two limits) set `linear_a` and `linear_b` to `Vector3.ZERO` literally; the three anchor rows do not and are not eligible. The hinge rows are plain `ConstraintRow` objects (`SimConstraint.add_row()`).

**Correction: the first Candidate 6 measurement of this study was invalid and its figures (995 to 564 ns, 998 to 564 ns, "bytewise equal") are withdrawn.** It timed `VelocityJacobianRow` objects, not the hinge's `ConstraintRow`, and copied `velocity_angular_a/b` from a source row that has no such fields, which left those velocity-side Jacobians zero: neither the baseline nor the variant read the angular velocities in `cdot`, the equality check compared two equally degenerate rows, and the repeated solves of one row converged to zero impulse.

**Corrected method** (`--mode=hinge`). Baseline: the production `ConstraintRow`. Candidate: a benchmark-only subclass that omits only the linear terms (same equations and operand order otherwise, on `angular_a` / `angular_b`). Inputs: at every 20th step after 200, a probe placed before each of the 4 hinges replays that hinge's rows in order on clones (first and eleventh iteration, physical and split) and records each angular-only row with the row data and body states it is about to see (per workload: 1,200 physical records; 960 split, 1,058 bike down). The capture run ended with all body states equal to a run without probes. Setup, not timed: one row with two cloned bodies per record; before each timed chunk of 100 rows their state is restored from the record. Timed: the plain loop `for r in rows: r.solve()` (or the candidate or split method), one first solve per row, loop and call cost included. A run is the median of 9 passes over all records; 7 separate processes per workload, variant order alternating.

**Self-checks (every run, identical results):** equal inputs; all row fields and both bodies compared bytewise after the solve (`var_to_bytes`; `mass_properties` objects excluded, the inverse mass included): 0 mismatches, physical and split; `angular_a` and `angular_b` nonzero in every record; angular velocity changed by the solve in 960 of 1,200 physical records riding and wheelie, 1,068 bike down, and in every split record but 2 bike down; two defective candidates (body B's update missing; `angular_b` scaled by 0.999) were detected (at least 960 records per physical workload). The equality claim covers these captured states only.

| Workload, solve | Runs: baseline / candidate ns, per run 1-7 | Baseline median (range) | Candidate median (range) | Saving median (range), ns | Saving median | Candidate faster |
|---|---|---|---|---|---|---|
| riding (`straight`), physical | 1874/1136; 1708/1051; 1689/1067; 1792/1122; 1712/1037; 1747/1066; 1818/1086 | 1747 (1689-1874) | 1067 (1037-1136) | 675 (622-738) | 39.0 % | 7 of 7 runs, 63 of 63 passes |
| riding (`straight`), split | 2735/2369; 1635/991; 1696/1052; 1517/926; 1601/968; 1719/1075; 1662/995 | 1662 (1517-2735) | 995 (926-2369) | 644 (367-667) | 38.9 % | 7 of 7 runs, 61 of 63 passes |
| `wheelie`, physical | 1858/1134; 1847/1131; 1876/1112; 1607/982; 1804/1082; 1662/1017; 1894/1162 | 1847 (1607-1894) | 1112 (982-1162) | 722 (624-763) | 38.8 % | 7 of 7 runs, 63 of 63 passes |
| `wheelie`, split | 1742/1085; 1781/1077; 1686/1044; 1416/873; 1650/1017; 1566/996; 1902/1156 | 1686 (1416-1902) | 1044 (873-1156) | 643 (543-746) | 38.3 % | 7 of 7 runs, 63 of 63 passes |
| bike down (`box`), physical | 1721/1092; 1778/1093; 1668/1035; 1727/1068; 1705/1087; 1644/1040; 1753/1072 | 1721 (1644-1778) | 1072 (1035-1093) | 633 (604-685) | 38.0 % | 7 of 7 runs, 63 of 63 passes |
| bike down (`box`), split | 1668/1026; 1735/1190; 1666/1048; 1801/1018; 1680/985; 1575/992; 1698/1076 | 1680 (1575-1801) | 1026 (985-1190) | 623 (545-783) | 37.1 % | 7 of 7 runs, 63 of 63 passes |

All runs completed with exit code 0; none was discarded. The `straight` split run 1 is an outlier (13 % against 37.5-40.1 % in the other six), cause unknown, kept. A first timed design (2,000 row instances per pass filled by cycling the records, not restored) gave a baseline of about 2.5 us and was replaced before the series as unrepresentative; its figures are not used. The restored-chunk baseline (1.6-1.9 us) is still above the about 1.1 us per row solve implied by the hinge physical stage in section 16.1 (487 us for 440 row solves). One single-run check (`straight`) with chunks of 10 instead of 100 gave the same level, so the working-set size does not explain it; the discrepancy is unresolved.

**Upper bound per step** (calls per step from section 16.1: 200 physical and 160 split, bike down 200 and 180). Because of that discrepancy a range is given: low, the relative saving (37-39 %) applied to 1.1 us per row solve; high, the isolated difference in ns times the calls. Riding about 155-238 us (3.7-5.7 % of the step), wheelie 155-247 us (3.8-6.1 %), bike down 160-239 us (4.5-6.7 %). These are bounds on removable work, not measured speed-ups; no whole-step measurement of a candidate exists. Warm start (also two linear updates) was not measured.

**The variant as measured is not safe to ship.** On `ConstraintRow` (`--mode=hazard`) it differs from the general row although it is equal on every captured ordinary state:
- A non-finite body linear velocity: the general row computes `0 * inf = NaN` in `cdot`, giving a NaN impulse; the variant keeps a finite impulse.
- A non-finite `delta`: the general update writes NaN into the linear velocities (`0 * inf`); the variant leaves them finite.
- A `-0.0` linear velocity: the general update turns it into `+0.0`; the variant does not (bytes differ).
These are the class of difference that needed two corrections in D3-2. Whether the step outcome (fault, abort, rollback) differs was not established.

**Assessment:** the corrected data justify a guarded implementation study, not a speed-up claim: the candidate was faster in all 42 runs, the removed work is real operations (not moved, as in D3-4), and ordinary states were bytewise equal. A guard will take part of the saving (D3-2's per-row guard measured about 65 ns; 360 calls would cost about 23 us, an estimate), and only an in-process A/B of a guarded implementation can show the effect.

### 16.4 Proposed scope, equivalence plan and risks for Candidate 6 (needs owner authorisation)

- **Scope:** a row method or `ConstraintRow` subclass used only by `HingeJointConstraint` for its angular-only rows (the hinge creates its rows with `add_row()`, so either `ConstraintRow` gains the method or the hinge creates the subclass; selected when the rows are built), for the physical and split solves; registration order and iteration order unchanged; anchor rows, warm start, other constraints and the existing `ConstraintRow.solve()` / `solve_split()` unchanged. A guard that falls back to the general `solve()` whenever exact equality cannot be established: finite `delta`, finite linear velocities of both bodies, and the signed-zero case resolved (either shown unreachable with a test or handled by the fallback).
- **Equivalence:** frozen reference of the hinge and row; bytewise comparison after every solver iteration (the D3-4 probe); motor on/off, limits active and violated, split pass, warm-start reset, break and re-seat paths; non-finite linear and angular velocities and impulses with fault, abort and rollback equality; zero and degenerate angular Jacobians; the whole-motorcycle digest (8 scenarios); defect injection (guard removed, anchor row treated as angular, stale row classification).
- **Measurement:** in-process A/B with the hinges of the second world replaced by the frozen reference, riding, wheelie and bike down, profiling off and on, 7 repetitions; retain only if the hinge stage improvement exceeds the spread without whole-step regression.
- **Risks:** hidden numerical faults (above); the guard may consume much of the gain; a larger row API; the gain is below the sandbox's step-time spread between processes, so only paired measurement can see it; the isolated timing level does not match the in-situ estimate, so the size of the bound is uncertain.
