extends "res://Tests/sim_test_case.gd"
## M2.5.4 Stage D1 phase profiling: the accumulators, the phase / class / tyre accounting and the guarantee that profiling is observational. Nothing here
## depends on how fast the machine is: the clock is a test double. Two kinds are used.
##  - ManualProfiler: the clock only moves when a test constraint "does work" (clock.t += cost), so every expected number is the arithmetic sum of the
##    costs of the calls that the documented structure assigns to it (phase partition, class runs, stage totals).
##  - TickProfiler: every clock READ advances the clock by one, so a segment equals the number of reads inside it. That makes the instrumented tyre code
##    exactly checkable (which reads fall into which sub-phase) and every duration is a deterministic positive integer.
## Integer microseconds everywhere, so all comparisons are exact (==); no tolerance is used except for the bit-identity comparison, which is also exact.

const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const BallJointScript = preload("res://Simulation/Solver/ball_joint_constraint.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")


class ManualProfiler extends "res://Simulation/Debug/step_profiler.gd":
	var t: int = 0

	func now() -> int:
		return t

	## Test constraints carry their class (a test double has no script file name to classify by).
	func classify(constraint) -> int:
		return int(constraint.cls)


class TickProfiler extends "res://Simulation/Debug/step_profiler.gd":
	var t: int = 0

	func now() -> int:
		t += 1
		return t


## A constraint that does no physics: it logs each call and advances the manual clock by a configured cost (optionally scaled by the world's step index, so
## the cost of a call identifies the step it ran in). `nan_on_prepare_call` > 0 corrupts a velocity on that prepare call (an aborting step).
class Work extends "res://Simulation/Solver/sim_constraint.gd":
	var cls: int = 9
	var tag: String = ""
	var clock = null
	var call_log: Array = []
	var world = null
	var scale_with_step: bool = false
	var cost_prepare: int = 0
	var cost_iter: int = 0
	var cost_split: int = 0
	var cost_finish: int = 0
	var prepare_calls: int = 0
	var nan_on_prepare_call: int = -1

	func _spend(n: int) -> void:
		if clock != null:
			clock.t += n * (world.step_count + 1 if scale_with_step else 1)

	func prepare(_dt: float, _config) -> void:
		prepare_calls += 1
		call_log.append(tag + ":prepare")
		_spend(cost_prepare)
		if prepare_calls == nan_on_prepare_call:
			body_b.linear_velocity = Vector3(NAN, 0.0, 0.0)

	func solve_iteration() -> void:
		call_log.append(tag + ":iter")
		_spend(cost_iter)

	func solve_split_iteration() -> void:
		call_log.append(tag + ":split")
		_spend(cost_split)

	func finish() -> void:
		call_log.append(tag + ":finish")
		_spend(cost_finish)


## Collects what the profiler holds at the end of every step attempt (the same moment the telemetry probe reads it).
class Collector extends RefCounted:
	var profiler = null
	var records: Array = []
	var complete: Array = []

	func on_step_begin(_w) -> void:
		pass

	func on_step_end(_w, completed: bool) -> void:
		complete.append(completed and profiler.step_complete)
		records.append(profiler.build_record(profiler.core_us + 7) if completed and profiler.step_complete else null)


# --- builders ---

## A world whose constraints are Work doubles. specs: {tag, cls, prepare, iter, split, finish, enabled, scale}.
func _work_world(profiler, iterations: int, specs: Array, call_log: Array) -> Dictionary:
	var w: SimWorld = make_world()
	w.config.solver_iterations = iterations
	var a: SimRigidBody = w.add_body(make_static())
	var b: SimRigidBody = w.add_body(make_sphere(1.0, 0.1, Vector3(1, 0, 0)))
	var works: Array = []
	for spec in specs:
		var c = Work.new(a, b)
		c.tag = spec.tag
		c.cls = spec.cls
		c.cost_prepare = spec.get("prepare", 0)
		c.cost_iter = spec.get("iter", 0)
		c.cost_split = spec.get("split", 0)
		c.cost_finish = spec.get("finish", 0)
		c.enabled = spec.get("enabled", true)
		c.scale_with_step = spec.get("scale", false)
		c.clock = profiler
		c.world = w
		c.call_log = call_log
		w.add_constraint(c)
		works.append(c)
	if profiler != null:
		w.profiler = profiler
	return {"world": w, "works": works}


func _class_us(p, stage: int, cls: int) -> int:
	return p.class_us[stage * p.CLASS_COUNT + cls]


func _standard_specs() -> Array:
	# registration order hinge, box, hinge: three class RUNS per iteration; D is disabled and must neither be called nor counted
	return [
		{"tag": "A", "cls": 0, "prepare": 5, "iter": 11, "split": 7, "finish": 2},
		{"tag": "B", "cls": 6, "prepare": 13, "iter": 17, "split": 19, "finish": 3},
		{"tag": "C", "cls": 0, "prepare": 23, "iter": 29, "split": 31, "finish": 4},
		{"tag": "D", "cls": 6, "prepare": 1000, "iter": 1000, "split": 1000, "finish": 1000, "enabled": false}]


# --- initialization and reset ---

func test_every_accumulator_starts_at_zero_and_reset_clears_each_one() -> void:
	var p: StepProfiler = StepProfiler.new()
	var arrays: Dictionary = {"phase_us": p.phase_us, "class_us": p.class_us, "class_constraints": p.class_constraints, "class_rows": p.class_rows,
		"tire_us": p.tire_us, "tire_active_rows": p.tire_active_rows, "tire_seen": p.tire_seen}
	var sizes: Dictionary = {"phase_us": p.PHASE_COUNT, "class_us": p.STAGE_COUNT * p.CLASS_COUNT, "class_constraints": p.CLASS_COUNT, "class_rows": p.CLASS_COUNT,
		"tire_us": p.WHEEL_COUNT * p.TIRE_FIELD_COUNT, "tire_active_rows": p.WHEEL_COUNT, "tire_seen": p.WHEEL_COUNT}
	for name in arrays:
		check(arrays[name].size() == sizes[name], "%s has its documented size %d" % [name, sizes[name]])
		check(arrays[name].count(0) == arrays[name].size(), "%s starts at zero" % name)
	check(p.tire_sampled_at.count(-1) == p.WHEEL_COUNT, "the sampler boundary starts as 'none' (-1) for both wheels")
	check(p.physical_iterations == 0 and p.split_iterations == 0 and p.constraints_active == 0 and p.rows_total == 0 and p.core_us == 0, "the scalar counters start at zero")
	check(not p.step_open and not p.step_complete, "no step is open or complete before the first begin_step()")
	# dirty every field, then reset
	for a in [p.phase_us, p.class_us, p.tire_us]:
		for i in a.size():
			a[i] = 99
	for a in [p.class_constraints, p.class_rows, p.tire_active_rows, p.tire_seen]:
		for i in a.size():
			a[i] = 5
	p.physical_iterations = 3
	p.split_iterations = 3
	p.constraints_active = 4
	p.rows_total = 9
	p.core_us = 77
	p.tire_aggregate_scratch = 8
	p.step_open = true
	p.step_complete = true
	p.reset()
	for name in arrays:
		check(arrays[name].count(0) == arrays[name].size(), "reset() zeroes %s" % name)
	check(p.tire_sampled_at.count(-1) == p.WHEEL_COUNT and p.tire_aggregate_scratch == 0, "reset() restores the sampler boundary and the aggregate scratch")
	check(p.physical_iterations == 0 and p.split_iterations == 0 and p.constraints_active == 0 and p.rows_total == 0 and p.core_us == 0, "reset() zeroes the counters")
	check(not p.step_open and not p.step_complete, "reset() closes the step")


func test_begin_step_clears_the_previous_steps_values() -> void:
	var p: ManualProfiler = ManualProfiler.new()
	p.t = 100
	p.begin_step()
	p.t = 130
	p.mark(p.PH_FORCES)
	p.t = 135
	p.end_step()
	check(p.phase_us[p.PH_FORCES] == 30 and p.phase_us[p.PH_POST_SOLVE] == 5 and p.core_us == 35, "the first step holds 30 us of forces, 5 us post-solve, core 35")
	p.t = 200
	p.begin_step()
	check(p.phase_us.count(0) == p.PHASE_COUNT and p.core_us == 0 and p.step_open and not p.step_complete, "begin_step() starts from zero: nothing of the previous step remains")


# --- phase partition, class runs, stages ---

func test_phases_partition_the_core_and_class_times_add_up_to_each_solver_phase() -> void:
	var p: ManualProfiler = ManualProfiler.new()
	var call_log: Array = []
	var rig: Dictionary = _work_world(p, 3, _standard_specs(), call_log)
	var world: SimWorld = rig.world
	check(world.step(), "the step completes")
	# Expected from the costs alone (3 iterations): prepare 5+13+23; physical 3*(11+17+29); split 3*(7+19+31); finish 2+3+4; every other phase moves no clock
	check(p.phase_us[p.PH_SOLVER_PREPARE] == 41, "solver_prepare = 41 us (got %d)" % p.phase_us[p.PH_SOLVER_PREPARE])
	check(p.phase_us[p.PH_SOLVER_PHYSICAL] == 171, "solver_physical = 171 us (got %d)" % p.phase_us[p.PH_SOLVER_PHYSICAL])
	check(p.phase_us[p.PH_SOLVER_SPLIT] == 171, "solver_split = 171 us (got %d)" % p.phase_us[p.PH_SOLVER_SPLIT])
	check(p.phase_us[p.PH_SOLVER_FINISH] == 9, "solver_finish = 9 us (got %d)" % p.phase_us[p.PH_SOLVER_FINISH])
	for ph in [p.PH_CAPTURE_STATE, p.PH_FORCES, p.PH_INTEGRATE_VELOCITIES, p.PH_SOLVER_SPLIT_SETUP, p.PH_POST_SOLVE]:
		check(p.phase_us[ph] == 0, "%s moves no clock" % p.PHASE_NAMES[ph])
	var sum: int = 0
	for ph in p.PHASE_COUNT:
		sum += p.phase_us[ph]
	check(p.core_us == sum and sum == 392, "core_us equals the sum of the exclusive phases (%d == %d == 392)" % [p.core_us, sum])
	# class times: hinge = A + C, box = B (the disabled D contributes nothing)
	check(_class_us(p, p.ST_PREPARE, p.CL_HINGE) == 28 and _class_us(p, p.ST_PREPARE, p.CL_BOX_CONTACT) == 13, "prepare: hinge 5+23, box 13")
	check(_class_us(p, p.ST_PHYSICAL, p.CL_HINGE) == 120 and _class_us(p, p.ST_PHYSICAL, p.CL_BOX_CONTACT) == 51, "physical: hinge 3*(11+29), box 3*17")
	check(_class_us(p, p.ST_SPLIT, p.CL_HINGE) == 114 and _class_us(p, p.ST_SPLIT, p.CL_BOX_CONTACT) == 57, "split: hinge 3*(7+31), box 3*19")
	check(_class_us(p, p.ST_FINISH, p.CL_HINGE) == 6 and _class_us(p, p.ST_FINISH, p.CL_BOX_CONTACT) == 3, "finish: hinge 2+4, box 3")
	for stage in p.STAGE_COUNT:
		var stage_sum: int = 0
		for k in p.CLASS_COUNT:
			stage_sum += _class_us(p, stage, k)
		var phase: int = [p.PH_SOLVER_PREPARE, p.PH_SOLVER_PHYSICAL, p.PH_SOLVER_SPLIT, p.PH_SOLVER_FINISH][stage]
		check(stage_sum == p.phase_us[phase], "the class times of stage %s add up to the %s phase (%d == %d)" % [p.STAGE_NAMES[stage], p.PHASE_NAMES[phase], stage_sum, p.phase_us[phase]])
	check(p.class_constraints[p.CL_HINGE] == 2 and p.class_constraints[p.CL_BOX_CONTACT] == 1 and p.constraints_active == 3, "two hinge-class and one box-class constraint are active; the disabled one is not counted")
	check(p.physical_iterations == 3 and p.split_iterations == 3, "the iteration counters equal solver_iterations")
	# the observer interval around the core is longer: the difference is the unclassified time
	var record: Dictionary = p.build_record(400)
	check(record.unclassified_us == 8 and record.total_us == 400 and record.core_us == 392, "unclassified_us = total_us - core_us (400 - 392 = 8)")
	check(record.classes.keys().size() == 2 and record.classes.has("hinge") and record.classes.has("box_contact"), "only the classes that took part are in the record")
	check(record.tire.is_empty(), "no tyre block without a labelled tyre patch")


func test_a_class_run_interrupted_by_another_class_is_attributed_to_both_in_order() -> void:
	# hinge, box, hinge: if the runs were merged by class (a reorder) the per-run costs would still add up, but the CALL LOG would change: it must not
	var p: ManualProfiler = ManualProfiler.new()
	var profiled_log: Array = []
	var rig: Dictionary = _work_world(p, 2, _standard_specs(), profiled_log)
	rig.world.step()
	var plain_log: Array = []
	var plain: Dictionary = _work_world(null, 2, _standard_specs(), plain_log)
	plain.world.step()
	check(profiled_log == plain_log, "the profiled step makes exactly the calls of the unprofiled step, in the same order")
	check(profiled_log.size() == 3 + 2 * 3 + 2 * 3 + 3, "3 prepare + 2x3 iter + 2x3 split + 3 finish calls (got %d)" % profiled_log.size())
	var expected_head: Array = ["A:prepare", "B:prepare", "C:prepare", "A:iter", "B:iter", "C:iter", "A:iter", "B:iter", "C:iter", "A:split"]
	check(profiled_log.slice(0, 10) == expected_head, "registration order is kept: prepare A B C, then A B C per iteration, then the split pass")
	check(not profiled_log.has("D:prepare") and not profiled_log.has("D:iter"), "the disabled constraint is never called")
	check(rig.world._solver.last_iterations == plain.world._solver.last_iterations and rig.world._solver.last_split_iterations == plain.world._solver.last_split_iterations,
			"the solver's iteration counters are equal with and without profiling")


# --- step association ---

func test_each_steps_profile_belongs_to_that_step() -> void:
	var p: ManualProfiler = ManualProfiler.new()
	var specs: Array = [{"tag": "S", "cls": 0, "iter": 10, "scale": true}]  # the cost of an iteration is 10 * (step index + 1)
	var rig: Dictionary = _work_world(p, 2, specs, [])
	var collector: Collector = Collector.new()
	collector.profiler = p
	rig.world.step_observer = collector
	for i in 5:
		rig.world.step()
	check(collector.records.size() == 5, "one profile per step")
	for k in 5:
		var physical: int = collector.records[k].phases_us.solver_physical
		check(physical == 2 * 10 * (k + 1), "step %d: solver_physical = 2 iterations * 10 * %d = %d (got %d)" % [k, k + 1, 2 * 10 * (k + 1), physical])
		check(collector.records[k].core_us == physical, "step %d: the core holds only that step's work" % k)


func test_an_aborted_step_is_never_reported_and_the_next_step_starts_clean() -> void:
	var p: ManualProfiler = ManualProfiler.new()
	var rig: Dictionary = _work_world(p, 2, [{"tag": "F", "cls": 0, "prepare": 3, "iter": 4}], [])
	var collector: Collector = Collector.new()
	collector.profiler = p
	rig.world.step_observer = collector
	rig.works[0].nan_on_prepare_call = 2
	check(rig.world.step(), "step 0 completes")
	check(not rig.world.step(), "step 1 is aborted by the injected non-finite velocity")
	check(collector.complete == [true, false] and collector.records[1] == null, "the aborted step has no profile (its accumulators are partial)")
	check(not p.step_open and not p.step_complete, "an aborted step leaves no open or complete profile behind")
	rig.world.clear_numerical_fault()
	rig.works[0].nan_on_prepare_call = -1
	check(rig.world.step(), "after clearing the fault the next step completes")
	check(collector.complete[2] and collector.records[2].phases_us.solver_prepare == 3 and collector.records[2].phases_us.solver_physical == 8,
			"the first step after the abort holds only its own work (prepare 3, physical 2*4), nothing of the aborted one")


func test_without_a_profiler_nothing_is_measured_or_emitted() -> void:
	var p: ManualProfiler = ManualProfiler.new()
	var rig: Dictionary = _work_world(null, 2, _standard_specs(), [])
	check(rig.world.profiler == null and rig.world._solver.profiler == null, "a world has no profiler by default")
	var collector: Collector = Collector.new()
	collector.profiler = p
	rig.world.step_observer = collector
	rig.world.step()
	check(p.phase_us.count(0) == p.PHASE_COUNT and p.class_us.count(0) == p.class_us.size() and not p.step_complete, "a profiler that is not attached stays untouched")
	check(collector.records.size() == 1 and collector.records[0] == null and collector.complete == [false], "an unprofiled step has no profile (nothing is reported as measured)")


func test_the_profiler_property_reaches_the_solver_and_can_be_removed() -> void:
	var p: ManualProfiler = ManualProfiler.new()
	var w: SimWorld = make_world()
	w.profiler = p
	check(w._solver.profiler == p, "setting world.profiler gives the same object to the solver")
	w.profiler = null
	check(w._solver.profiler == null and w.profiler == null, "clearing it clears the solver's reference too")


func test_a_solver_whose_profiler_has_no_open_step_runs_the_plain_path() -> void:
	# SimWorld opens the step. A direct solver call (as some tests make) with a profiler attached but no open step must neither profile nor break.
	var p: ManualProfiler = ManualProfiler.new()
	var call_log: Array = []
	var rig: Dictionary = _work_world(p, 2, [{"tag": "A", "cls": 0, "iter": 5}], call_log)
	rig.world._solver.solve(rig.world.constraints, rig.world.config.fixed_timestep, rig.world.config)
	check(p.phase_us.count(0) == p.PHASE_COUNT and p.class_us.count(0) == p.class_us.size(), "no step open: nothing is accumulated")
	check(call_log == ["A:prepare", "A:iter", "A:iter", "A:split", "A:split", "A:finish"], "the plain path ran the normal sequence")


# --- classification ---

func test_classification_by_script_file_with_the_wheel_label() -> void:
	var world: SimWorld = SimWorld.new()
	var assembly = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var p: StepProfiler = StepProfiler.new()
	var seen: Dictionary = {}
	for c in world.constraints:
		var k: int = p.classify(c)
		seen[p.CLASS_NAMES[k]] = int(seen.get(p.CLASS_NAMES[k], 0)) + 1
	check(seen.get("hinge", 0) == 4 and seen.get("prismatic", 0) == 1, "4 hinges and the prismatic fork joint are recognized")
	check(seen.get("box_contact", 0) > 0, "box-ground corner contacts are recognized")
	check(seen.get("tire_patch_other", 0) == 2 and not seen.has("tire_patch_front") and not seen.has("tire_patch_rear"), "unlabelled patches are tire_patch_other")
	check(seen.get("other", 0) == 0, "every constraint of the assembly has a class")
	assembly.front_tire_patch.profile_wheel = p.WHEEL_FRONT
	assembly.rear_tire_patch.profile_wheel = p.WHEEL_REAR
	check(p.classify(assembly.front_tire_patch) == p.CL_TIRE_PATCH_FRONT and p.classify(assembly.rear_tire_patch) == p.CL_TIRE_PATCH_REAR, "the wheel label splits the patch class")
	var plain: SimConstraint = SimConstraint.new(world.bodies[0], world.bodies[1])
	check(p.classify(plain) == p.CL_OTHER, "the bare SimConstraint is 'other'")
	var ball = BallJointScript.new(world.bodies[0], world.bodies[1], Vector3.ZERO, Vector3.ZERO)
	check(p.classify(ball) == p.CL_BALL_JOINT, "the ball joint is recognized")


# --- the real assembly: tyre sub-phases, wheels, counters, bit identity ---

func _tick_rig(label_swapped: bool = false, profile: bool = true) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var assembly = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var p: TickProfiler = TickProfiler.new()
	if profile:
		world.profiler = p
		assembly.front_tire_patch.profiler = p
		assembly.rear_tire_patch.profiler = p
		assembly.front_tire_patch.profile_wheel = p.WHEEL_REAR if label_swapped else p.WHEEL_FRONT
		assembly.rear_tire_patch.profile_wheel = p.WHEEL_FRONT if label_swapped else p.WHEEL_REAR
	return {"world": world, "assembly": assembly, "p": p}


func test_the_tyre_sub_phases_are_exactly_the_reads_that_fall_inside_them() -> void:
	var rig: Dictionary = _tick_rig()
	var p: TickProfiler = rig.p
	for i in 6:
		rig.world.step()
	var iterations: int = rig.world.config.solver_iterations
	for w in p.WHEEL_COUNT:
		var base: int = w * p.TIRE_FIELD_COUNT
		var name: String = p.WHEEL_NAMES[w]
		check(p.tire_seen[w] == 1 and p.tire_active_rows[w] > 0, "%s: the patch took part and has active rows (%d)" % [name, p.tire_active_rows[w]])
		# prepare(): reads t0 | capture | t1 | _update_rows: the sampler boundary read | ... | t2 | row loop | t3 | _prepare_tire | t4
		check(p.tire_us[base + p.TF_SAMPLING] == 1, "%s: sampling = 1 tick (got %d)" % [name, p.tire_us[base + p.TF_SAMPLING]])
		check(p.tire_us[base + p.TF_ROW_BUILD] == 1, "%s: row_build = 1 tick (got %d)" % [name, p.tire_us[base + p.TF_ROW_BUILD]])
		check(p.tire_us[base + p.TF_ROW_PREPARE] == 1, "%s: row_prepare = 1 tick (got %d)" % [name, p.tire_us[base + p.TF_ROW_PREPARE]])
		check(p.tire_us[base + p.TF_TIRE_PREPARE] == 2, "%s: tire_prepare = frame capture (1) + tyre warm start (1) = 2 ticks (got %d)" % [name, p.tire_us[base + p.TF_TIRE_PREPARE]])
		# solve_iteration(), once per iteration: t0 | normal rows | t1 | aggregate pre | aggregate post | t2
		check(p.tire_us[base + p.TF_NORMAL_ROWS] == iterations, "%s: normal_rows = 1 tick x %d iterations (got %d)" % [name, iterations, p.tire_us[base + p.TF_NORMAL_ROWS]])
		check(p.tire_us[base + p.TF_AGGREGATE] == iterations, "%s: aggregate = 1 tick x %d iterations (got %d)" % [name, iterations, p.tire_us[base + p.TF_AGGREGATE]])
		check(p.tire_us[base + p.TF_TANGENTIAL] == 2 * iterations, "%s: tangential = 2 ticks x %d iterations (got %d)" % [name, iterations, p.tire_us[base + p.TF_TANGENTIAL]])


func test_tyre_timings_follow_the_wheel_label_of_the_patch_not_the_order() -> void:
	var rig: Dictionary = _tick_rig()
	var swapped: Dictionary = _tick_rig(true)
	for i in 6:
		rig.world.step()
		swapped.world.step()
	var front_rows: int = rig.assembly.front_tire_patch.rows.size()
	var rear_rows: int = rig.assembly.rear_tire_patch.rows.size()
	check(front_rows > 0 and rear_rows > 0, "both patches carry rows at rest")
	check(rig.p.tire_active_rows[rig.p.WHEEL_FRONT] == front_rows and rig.p.tire_active_rows[rig.p.WHEEL_REAR] == rear_rows,
			"the row counts land on the labelled wheels (front %d, rear %d)" % [front_rows, rear_rows])
	if front_rows != rear_rows:
		var sp: TickProfiler = swapped.p
		check(sp.tire_active_rows[sp.WHEEL_REAR] == swapped.assembly.front_tire_patch.rows.size() and sp.tire_active_rows[sp.WHEEL_FRONT] == swapped.assembly.rear_tire_patch.rows.size(),
				"with the labels swapped the counts swap with them: attribution follows the label")
	var rec: Dictionary = rig.p.build_record(rig.p.core_us)
	check(rec.tire.has("front") and rec.tire.has("rear") and rec.classes.has("tire_patch_front") and rec.classes.has("tire_patch_rear"), "front and rear are reported separately")
	check(rec.tire.front.active_rows == front_rows and rec.tire.rear.active_rows == rear_rows, "the record carries each wheel's own active rows")


func test_nested_tyre_times_are_contained_in_their_class_times_and_the_partition_is_exact() -> void:
	var rig: Dictionary = _tick_rig()
	var p: TickProfiler = rig.p
	for i in 4:
		rig.world.step()
	var sum: int = 0
	for ph in p.PHASE_COUNT:
		sum += p.phase_us[ph]
	check(sum == p.core_us, "phases add up to core_us (%d == %d)" % [sum, p.core_us])
	for stage in p.STAGE_COUNT:
		var stage_sum: int = 0
		for k in p.CLASS_COUNT:
			stage_sum += _class_us(p, stage, k)
		var phase: int = [p.PH_SOLVER_PREPARE, p.PH_SOLVER_PHYSICAL, p.PH_SOLVER_SPLIT, p.PH_SOLVER_FINISH][stage]
		check(stage_sum == p.phase_us[phase], "stage %s: class times add up to the phase (%d == %d)" % [p.STAGE_NAMES[stage], stage_sum, p.phase_us[phase]])
	for w in p.WHEEL_COUNT:
		var base: int = w * p.TIRE_FIELD_COUNT
		var cls: int = p.CL_TIRE_PATCH_FRONT if w == p.WHEEL_FRONT else p.CL_TIRE_PATCH_REAR
		var prepare_nested: int = p.tire_us[base + p.TF_SAMPLING] + p.tire_us[base + p.TF_ROW_BUILD] + p.tire_us[base + p.TF_ROW_PREPARE] + p.tire_us[base + p.TF_TIRE_PREPARE]
		var physical_nested: int = p.tire_us[base + p.TF_NORMAL_ROWS] + p.tire_us[base + p.TF_AGGREGATE] + p.tire_us[base + p.TF_TANGENTIAL]
		check(prepare_nested <= _class_us(p, p.ST_PREPARE, cls), "%s: the nested prepare sub-phases (%d) do not exceed the class prepare time (%d)" % [p.WHEEL_NAMES[w], prepare_nested, _class_us(p, p.ST_PREPARE, cls)])
		check(physical_nested <= _class_us(p, p.ST_PHYSICAL, cls), "%s: the nested physical sub-phases (%d) do not exceed the class physical time (%d)" % [p.WHEEL_NAMES[w], physical_nested, _class_us(p, p.ST_PHYSICAL, cls)])


func test_counters_match_the_real_constraint_set() -> void:
	var rig: Dictionary = _tick_rig()
	rig.world.step()
	var p: TickProfiler = rig.p
	var rows: int = 0
	for c in rig.world.constraints:
		rows += c.rows.size()
	check(p.constraints_active == rig.world.constraints.size(), "every registered constraint is enabled and counted (%d)" % p.constraints_active)
	check(p.rows_total == rows, "the row counter equals the sum of the constraints' rows (%d == %d)" % [p.rows_total, rows])
	var class_rows_sum: int = 0
	var class_constraints_sum: int = 0
	for k in p.CLASS_COUNT:
		class_rows_sum += p.class_rows[k]
		class_constraints_sum += p.class_constraints[k]
	check(class_rows_sum == p.rows_total and class_constraints_sum == p.constraints_active, "the per-class counters add up to the totals")
	check(p.physical_iterations == rig.world.config.solver_iterations and p.split_iterations == rig.world.config.solver_iterations, "iteration counters equal solver_iterations")


## Complete observable state of the world: every body field the solver or integrator writes, and every carried row impulse.
func _state_bytes(world: SimWorld) -> PackedByteArray:
	var data: Array = []
	for body in world.bodies:
		data.append([body.position, body.orientation, body.linear_velocity, body.angular_velocity, body.split_linear_velocity, body.split_angular_velocity])
	for c in world.constraints:
		var impulses: Array = []
		for row in c.rows:
			impulses.append([row.accumulated_impulse, row.split_accumulated_impulse, row.effective_mass, row.bias])
		data.append(impulses)
	data.append([world.step_count, world.simulation_time])
	return var_to_bytes(data)


func test_a_profiled_run_is_bit_identical_to_an_unprofiled_run() -> void:
	var profiled: Dictionary = _tick_rig()
	var plain: Dictionary = _tick_rig(false, false)
	for rig in [profiled, plain]:
		rig.assembly.controls.set_inputs(0.4, 0.0, 0.3)
	check(profiled.world.profiler != null and plain.world.profiler == null, "one world is profiled, the other is not")
	for i in 120:
		var a: bool = profiled.world.step()
		var b: bool = plain.world.step()
		if not (a and b):
			check(false, "step %d completes in both worlds" % i)
			break
		if i % 40 == 0:
			check(_state_bytes(profiled.world) == _state_bytes(plain.world), "after %d steps the complete state (bodies, split velocities, every carried impulse) is bit-identical" % (i + 1))
	check(_state_bytes(profiled.world) == _state_bytes(plain.world), "after the whole run the state is bit-identical")
	check(profiled.p.step_complete and profiled.p.core_us > 0, "the profiled world did measure")
