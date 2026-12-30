extends SceneTree
## BENCHMARK ONLY (M2.5.4 Stage D3-5 evidence study for Candidates 5 and 6). Changes no production code and implements neither candidate: the variant code below exists
## only here, to put a number on the work a candidate could remove. Not part of the test suite. See TESTING.md, Stage D3-5 evidence study.
##
##   godot --headless --path <tree> --script res://Tools/d3_5_evidence_benchmark.gd -- --mode=step --scenario=<straight|wheelie|box> [--steps=1400]
##   godot --headless --path <tree> --script res://Tools/d3_5_evidence_benchmark.gd -- --mode=micro
##   godot --headless --path <tree> --script res://Tools/d3_5_evidence_benchmark.gd -- --mode=hazard
##
## step:   two passes over the same deterministic trajectory in one process. Pass 1 without any profiler (fixed-step time), pass 2 with the D1 timers (tyre sampling and row
##         build, hinge class times, box class time) and the counts of the candidate work: compressed samples per step (Candidate 5) and active hinge rows whose linear
##         Jacobians are both exactly zero (Candidate 6), physical and split. 200 warm-up steps excluded. Populations: all; high box workload = box_contact.physical_us > 1,000 (timing proxy).
## micro:  nanoseconds per operation (interleaved blocks of the two forms, empty-loop cost subtracted, median of 9 blocks).
## hazard: what the skipped linear terms of Candidate 6 would change (non-finite values and signed zeros).
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const SimRigidBody = preload("res://Simulation/Core/sim_rigid_body.gd")
const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const Row = preload("res://Simulation/Solver/velocity_jacobian_row.gd")
const Sampler = preload("res://Simulation/Motorcycle/tire_patch_sampler.gd")
const Support = preload("res://Simulation/Motorcycle/tire_patch_normal_support.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")


## BENCHMARK-ONLY variant of solve() / solve_split() for a row whose two linear Jacobians are zero. NOT a proposal to ship as written (see --mode=hazard).
class AngularRow extends "res://Simulation/Solver/velocity_jacobian_row.gd":
	func solve_angular() -> void:
		var ba: SimRigidBody = body_a
		var bb: SimRigidBody = body_b
		var cdot: float = velocity_angular_a.dot(ba.angular_velocity) + velocity_angular_b.dot(bb.angular_velocity)
		var delta: float = -effective_mass * (cdot + bias + softness * accumulated_impulse)
		var new_total: float = clampf(accumulated_impulse + delta, min_impulse, max_impulse)
		delta = new_total - accumulated_impulse
		accumulated_impulse = new_total
		ba.angular_velocity += ba.inverse_inertia_world * (angular_a * delta)
		bb.angular_velocity += bb.inverse_inertia_world * (angular_b * delta)

	func solve_split_angular() -> void:
		if not split_enabled:
			return
		var ba: SimRigidBody = body_a
		var bb: SimRigidBody = body_b
		var cdot: float = velocity_angular_a.dot(ba.split_angular_velocity) + velocity_angular_b.dot(bb.split_angular_velocity)
		var delta: float = -effective_mass * (cdot + split_bias + softness * split_accumulated_impulse)
		var new_total: float = clampf(split_accumulated_impulse + delta, split_min_impulse, split_max_impulse)
		delta = new_total - split_accumulated_impulse
		split_accumulated_impulse = new_total
		ba.split_angular_velocity += ba.inverse_inertia_world * (velocity_angular_a * delta)
		bb.split_angular_velocity += bb.inverse_inertia_world * (velocity_angular_b * delta)


func _med(a) -> float:
	var s: Array = Array(a)
	if s.is_empty():
		return 0.0
	s.sort()
	return s[s.size() / 2]


func _inputs(scenario: String, i: int, asm) -> void:
	var th := 0.0
	if scenario == "straight" or scenario == "wheelie":
		th = 1.0
	if scenario == "wheelie" and i >= 300 and (i - 300) % 400 < 20:
		asm.chassis.apply_torque((asm.chassis.orientation * Vector3.RIGHT) * 3000.0)
	asm.controls.set_inputs(th, 0.0, 0.0)


func _is_hinge(c) -> bool:
	return c.get_script().resource_path.ends_with("hinge_joint_constraint.gd")


func _zero_linear(row) -> bool:
	return row.linear_a == Vector3.ZERO and row.linear_b == Vector3.ZERO


func _step_mode(scenario: String, steps: int) -> void:
	var warm := 200
	var plain := PackedFloat64Array()
	var w = SimWorld.new()
	var asm = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), w)
	for i in steps:
		_inputs(scenario, i, asm)
		var t0 := Time.get_ticks_usec()
		w.step()
		if i >= warm:
			plain.append(Time.get_ticks_usec() - t0)
	var final_plain: PackedByteArray = var_to_bytes([asm.chassis.position, asm.chassis.orientation, asm.chassis.linear_velocity])
	w = SimWorld.new()
	asm = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), w)
	var p = StepProfiler.new()
	w.profiler = p
	asm.front_tire_patch.profiler = p; asm.front_tire_patch.profile_wheel = 0
	asm.rear_tire_patch.profiler = p; asm.rear_tire_patch.profile_wheel = 1
	var C := StepProfiler.CLASS_COUNT
	var T := StepProfiler.TIRE_FIELD_COUNT
	var keys := ["sampling_f", "sampling_r", "rowbuild_f", "rowbuild_r", "samples_f", "samples_r", "hinge_prepare", "hinge_physical", "hinge_split", "hinge_rows_active", "hinge_rows_angular", "hinge_split_angular", "box_physical"]
	var data: Dictionary = {}
	for k in keys:
		data[k] = []
	for i in steps:
		_inputs(scenario, i, asm)
		w.step()
		if i < warm:
			continue
		data["sampling_f"].append(p.tire_us[0 * T + StepProfiler.TF_SAMPLING])
		data["sampling_r"].append(p.tire_us[1 * T + StepProfiler.TF_SAMPLING])
		data["rowbuild_f"].append(p.tire_us[0 * T + StepProfiler.TF_ROW_BUILD])
		data["rowbuild_r"].append(p.tire_us[1 * T + StepProfiler.TF_ROW_BUILD])
		data["samples_f"].append(p.tire_active_rows[0])
		data["samples_r"].append(p.tire_active_rows[1])
		data["hinge_prepare"].append(p.class_us[StepProfiler.ST_PREPARE * C + StepProfiler.CL_HINGE])
		data["hinge_physical"].append(p.class_us[StepProfiler.ST_PHYSICAL * C + StepProfiler.CL_HINGE])
		data["hinge_split"].append(p.class_us[StepProfiler.ST_SPLIT * C + StepProfiler.CL_HINGE])
		data["box_physical"].append(p.class_us[StepProfiler.ST_PHYSICAL * C + StepProfiler.CL_BOX_CONTACT])
		var active := 0
		var angular := 0
		var split_angular := 0
		for c in w.constraints:
			if _is_hinge(c):
				for row in c._physical_rows:
					active += 1
					if _zero_linear(row):
						angular += 1
				for row in c._split_rows:
					if _zero_linear(row):
						split_angular += 1
		data["hinge_rows_active"].append(active)
		data["hinge_rows_angular"].append(angular)
		data["hinge_split_angular"].append(split_angular)
	var same: bool = final_plain == var_to_bytes([asm.chassis.position, asm.chassis.orientation, asm.chassis.linear_velocity])
	for pop in ["all", "high_box"]:
		var idx: Array = []
		for k in plain.size():
			if pop == "all" or data["box_physical"][k] > 1000:
				idx.append(k)
		var line := "RESULT STEP scenario=%s pop=%s n=%d same_trajectory=%s solver_iterations=%d" % [scenario, pop, idx.size(), same, w.config.solver_iterations]
		var v: Array = []
		for k in idx:
			v.append(plain[k])
		line += " step_us=%.1f" % _med(v)
		for key in keys:
			v = []
			for k in idx:
				v.append(data[key][k])
			line += " %s=%.1f" % [key, _med(v)]
		print(line)


## ns per call of `f` minus ns per call of an empty Callable, median of 9 blocks; A and B blocks are interleaved by the caller's order of measurement.
func _pair(name: String, a: Callable, b: Callable, inner: int) -> void:
	var ta: Array = []
	var tb: Array = []
	var empty := func() -> void: pass
	for block in 9:
		var order: Array = [0, 1] if block % 2 == 0 else [1, 0]
		for which in order:
			var f: Callable = a if which == 0 else b
			var t0 := Time.get_ticks_usec()
			for i in inner:
				f.call()
			var t1 := Time.get_ticks_usec()
			for i in inner:
				empty.call()
			var t2 := Time.get_ticks_usec()
			(ta if which == 0 else tb).append(1000.0 * float((t1 - t0) - (t2 - t1)) / inner)
	ta.sort(); tb.sort()
	print("RESULT MICRO %s current_ns=%.0f current_min=%.0f current_max=%.0f alternative_ns=%.0f alternative_min=%.0f alternative_max=%.0f difference_ns=%.0f" % [name, ta[4], ta[0], ta[8], tb[4], tb[0], tb[8], ta[4] - tb[4]])


func _motorcycle_after(steps: int):
	var w = SimWorld.new()
	var asm = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), w)
	for i in steps:
		_inputs("straight", i, asm)
		w.step()
	return [w, asm]


func _micro_mode() -> void:
	var made = _motorcycle_after(400)
	var w = made[0]
	var asm = made[1]
	# --- Candidate 5: the real sampler at the real poses (share), then the statements a packed form would replace.
	for pair in [["front", asm.front_tire_patch], ["rear", asm.rear_tire_patch]]:
		var s = pair[1]
		var samples: int = 0
		var t: Array = []
		for block in 9:
			var t0 := Time.get_ticks_usec()
			for i in 200:
				samples = Sampler.sample_compressed(s.body_b.position, s.body_b.orientation, s.geometry, s.wheel_radius, s.plane_point, s.plane_normal, s.lateral_count, s.circumferential_count).samples.size()
			t.append((Time.get_ticks_usec() - t0) / 200.0)
		t.sort()
		print("RESULT SAMPLER %s wheel: sample_compressed_us=%.1f (min %.1f max %.1f) compressed=%d grid=%d" % [pair[0], t[4], t[0], t[8], samples, s.lateral_count * s.circumferential_count])
	var position := Vector3(0.1, -0.005, 0.2)
	var normal := Vector3(0.0, -1.0, 0.0)
	var sink: Array = [0.0]
	# current: the sampler's 9-key Dictionary + append, then the reads of the row builder. alternative: float64 packed arrays, same values, same reads.
	var as_dictionary := func() -> void:
		var samples: Array = []
		for k in 28:
			samples.append({"lateral_index": 4, "angular_index": k, "lateral_offset": 0.01, "angle": 0.5, "position": position, "normal": normal, "radius": 0.3, "weight": 0.0002, "gap": -0.004})
		for s in samples:
			var gap: float = s["gap"]
			var area: float = s["weight"]
			var p: Vector3 = s["position"]
			sink[0] += gap + area + p.x + int(s["lateral_index"]) * 48 + int(s["angular_index"])
	var as_packed := func() -> void:
		var indices := PackedInt32Array()
		var positions := PackedVector3Array()
		var gaps := PackedFloat64Array()
		var weights := PackedFloat64Array()
		for k in 28:
			indices.append(4 * 48 + k)
			positions.append(position)
			gaps.append(-0.004)
			weights.append(0.0002)
		for k in indices.size():
			var gap: float = gaps[k]
			var area: float = weights[k]
			var p: Vector3 = positions[k]
			sink[0] += gap + area + p.x + indices[k]
	_pair("cand5_sample_storage_per_28_samples", as_dictionary, as_packed, 400)
	var coeff_dictionary := func() -> void:
		for k in 28:
			var c: Dictionary = Support.soft_coefficients(800.0, 20.0, 1.0 / 120.0)
			var gamma: float = c["gamma"]
			var bias: float = c["bias_per_gap"] * -0.004
			sink[0] += gamma + bias
	var coeff_inline := func() -> void:
		for k in 28:
			var stiffness := 800.0
			var damping := 20.0
			var dt := 1.0 / 120.0
			var gamma: float = NAN
			var bias_per_gap: float = NAN
			if is_finite(stiffness) and stiffness > 0.0 and is_finite(damping) and damping >= 0.0 and is_finite(dt) and dt > 0.0:
				var denominator: float = dt * (damping + dt * stiffness)
				gamma = 1.0 / denominator
				bias_per_gap = dt * stiffness / denominator
			sink[0] += gamma + bias_per_gap * -0.004
	_pair("cand5_soft_coefficients_per_28_samples", coeff_dictionary, coeff_inline, 400)
	# allocation size where measurable: static memory held by 20,000 retained sample dictionaries (release builds may report 0)
	var before: int = OS.get_static_memory_usage()
	var keep: Array = []
	for k in 20000:
		keep.append({"lateral_index": 4, "angular_index": k, "lateral_offset": 0.01, "angle": 0.5, "position": position, "normal": normal, "radius": 0.3, "weight": 0.0002, "gap": -0.004})
	var mid: int = OS.get_static_memory_usage()
	var coeffs: Array = []
	for k in 20000:
		coeffs.append(Support.soft_coefficients(800.0, 20.0, 1.0 / 120.0))
	print("RESULT ALLOC bytes_per_sample_dictionary=%d bytes_per_coefficient_dictionary=%d" % [(mid - before) / 20000, (OS.get_static_memory_usage() - mid) / 20000])
	keep.clear()
	coeffs.clear()
	# --- Candidate 6: real solve() / solve_split() of real angular-only hinge rows of the running motorcycle against the benchmark-only angular variant.
	var source = null
	for c in w.constraints:
		if _is_hinge(c):
			for row in c._physical_rows:
				if _zero_linear(row) and row.split_enabled:
					source = row
					break
		if source != null:
			break
	var full = Row.new(source.body_a, source.body_b)
	var angular = AngularRow.new(source.body_a, source.body_b)
	for row in [full, angular]:
		for name in ["linear_a", "angular_a", "linear_b", "angular_b", "velocity_angular_a", "velocity_angular_b", "bias", "softness", "effective_mass", "accumulated_impulse", "min_impulse", "max_impulse", "split_enabled", "split_bias", "split_min_impulse", "split_max_impulse", "split_accumulated_impulse"]:
			row.set(name, source.get(name))
	var ba = source.body_a
	var bb = source.body_b
	var state: Array = [ba.angular_velocity, bb.angular_velocity, ba.split_angular_velocity, bb.split_angular_velocity, ba.linear_velocity, bb.linear_velocity]
	var reset := func(row) -> void:
		ba.angular_velocity = state[0]; bb.angular_velocity = state[1]; ba.split_angular_velocity = state[2]; bb.split_angular_velocity = state[3]; ba.linear_velocity = state[4]; bb.linear_velocity = state[5]
		row.accumulated_impulse = source.accumulated_impulse; row.split_accumulated_impulse = source.split_accumulated_impulse
	var outcome := func(row) -> PackedByteArray:
		return var_to_bytes([row.accumulated_impulse, row.split_accumulated_impulse, ba.angular_velocity, bb.angular_velocity, ba.linear_velocity, bb.linear_velocity, ba.split_angular_velocity, bb.split_angular_velocity])
	reset.call(full)
	for i in 20:
		full.solve(); full.solve_split()
	var a_bytes: PackedByteArray = outcome.call(full)
	reset.call(angular)
	for i in 20:
		angular.solve_angular(); angular.solve_split_angular()
	print("RESULT CAND6_CHECK ordinary_row_bytewise_equal_over_20_iterations=%s" % [a_bytes == outcome.call(angular)])
	reset.call(full)
	_pair("cand6_physical_solve_per_row", func() -> void: full.solve(), func() -> void: angular.solve_angular(), 20000)
	reset.call(full)
	_pair("cand6_split_solve_per_row", func() -> void: full.solve_split(), func() -> void: angular.solve_split_angular(), 20000)


func _hazard_mode() -> void:
	var made = _motorcycle_after(5)
	var w = made[0]
	var hinge = null
	for c in w.constraints:
		if _is_hinge(c):
			hinge = c
			break
	var a = hinge.body_a
	var b = hinge.body_b
	for label in ["ordinary", "non-finite linear velocity on body A", "infinite impulse (delta)", "negative-zero linear velocity"]:
		var out: Array = []
		for variant in 2:
			var row = Row.new(a, b) if variant == 0 else AngularRow.new(a, b)
			row.angular_a = Vector3(-1.0, 0.0, 0.0); row.angular_b = Vector3(1.0, 0.0, 0.0)
			row.velocity_angular_a = row.angular_a; row.velocity_angular_b = row.angular_b
			row.effective_mass = 0.5; row.min_impulse = -INF; row.max_impulse = INF
			row.bias = INF if label == "infinite impulse (delta)" else 0.1
			a.linear_velocity = Vector3(INF, 0.0, 0.0) if label.begins_with("non-finite") else (Vector3(-0.0, -0.0, -0.0) if label.begins_with("negative") else Vector3(1.0, 2.0, 3.0))
			a.angular_velocity = Vector3(0.1, 0.2, 0.3); b.angular_velocity = Vector3.ZERO
			b.linear_velocity = Vector3(0.5, 0.0, 0.0)
			if variant == 0:
				row.solve()
			else:
				row.solve_angular()
			out.append([var_to_bytes([a.linear_velocity, b.linear_velocity, a.angular_velocity, b.angular_velocity, row.accumulated_impulse]), a.linear_velocity.is_finite() and b.linear_velocity.is_finite(), is_finite(row.accumulated_impulse)])
		print("RESULT HAZARD %s: bytewise_equal=%s general_linear_velocities_finite=%s angular_only_linear_velocities_finite=%s general_impulse_finite=%s angular_impulse_finite=%s" % [label, out[0][0] == out[1][0], out[0][1], out[1][1], out[0][2], out[1][2]])


func _initialize() -> void:
	var mode := "step"; var scenario := "straight"; var steps := 1400
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--mode="): mode = a.trim_prefix("--mode=")
		if a.begins_with("--scenario="): scenario = a.trim_prefix("--scenario=")
		if a.begins_with("--steps="): steps = int(a.trim_prefix("--steps="))
	match mode:
		"step": _step_mode(scenario, steps)
		"micro": _micro_mode()
		"hazard": _hazard_mode()
	quit(0)
