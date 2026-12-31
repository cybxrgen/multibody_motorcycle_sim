extends SceneTree
## BENCHMARK ONLY (M2.5.4 Stage D3-5 evidence study for Candidates 5 and 6). Changes no production code and implements neither candidate: the variant code below exists
## only here, to put a number on the work a candidate could remove. Not part of the test suite. See TESTING.md, Stage D3-5 evidence study.
##
##   godot --headless --path <tree> --script res://Tools/d3_5_evidence_benchmark.gd -- --mode=step --scenario=<straight|wheelie|box> [--steps=1400]
##   godot --headless --path <tree> --script res://Tools/d3_5_evidence_benchmark.gd -- --mode=micro
##   godot --headless --path <tree> --script res://Tools/d3_5_evidence_benchmark.gd -- --mode=hinge --scenario=<straight|wheelie|box> [--rep=N]
##   godot --headless --path <tree> --script res://Tools/d3_5_evidence_benchmark.gd -- --mode=hazard
##
## step:   two passes of the same deterministic scenario in one process (only the FINAL chassis position, orientation and linear velocity of the two passes are compared). Pass 1 without any profiler (fixed-step time), pass 2 with the D1 timers (tyre sampling and row
##         build, hinge class times, box class time) and the counts of the candidate work: compressed samples per step (Candidate 5) and active hinge rows whose linear
##         Jacobians are both exactly zero (Candidate 6), physical and split. 200 warm-up steps excluded. Populations: all; high box workload = box_contact.physical_us > 1,000 (timing proxy).
## micro:  nanoseconds per operation for Candidate 5 (interleaved blocks of the two forms, empty-Callable cost subtracted, median of 9 blocks).
## hinge:  Candidate 6. Baseline = the production ConstraintRow (the class HingeJointConstraint rows are). Candidate = a benchmark-only subclass that omits only the
##         linear-Jacobian work. Inputs are captured from the running motorcycle: at every 20th step (after 200) a probe placed immediately before each hinge replays that
##         hinge's rows in order on clones (first and eleventh iteration, physical and split) and records each angular-only row with the exact row data and body states
##         it is about to see. SETUP (not timed): one row instance with its own two cloned bodies per record. Rows are processed in chunks of 100 (--chunk): the chunk's state is
##         restored to the captured values (not timed), then TIMED: one plain loop `for r in rows: r.solve()` (or solve_angular / solve_split / solve_split_angular), i.e.
##         one first solve per instance, including the loop and method-call cost, as the hinge's own `for row in ...` loop pays it. A pass solves every record once (the order
##         of the two variants alternates per chunk); 9 passes per run; the run reports the median pass of each variant.
##         SELF-CHECKS (reported, not timed): equal inputs, bytewise equality of all row fields and both bodies after the solve, nonzero angular behaviour, and two
##         deliberately defective candidates that must be detected.
## hazard: where the candidate differs from ConstraintRow (non-finite values and signed zeros).
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const SimRigidBody = preload("res://Simulation/Core/sim_rigid_body.gd")
const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const ConstraintRow = preload("res://Simulation/Solver/constraint_row.gd")
const Sampler = preload("res://Simulation/Motorcycle/tire_patch_sampler.gd")
const Support = preload("res://Simulation/Motorcycle/tire_patch_normal_support.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")


const ROW_FIELDS: Array = ["linear_a", "angular_a", "linear_b", "angular_b", "bias", "softness", "effective_mass", "accumulated_impulse", "min_impulse", "max_impulse",
	"split_enabled", "split_bias", "split_min_impulse", "split_max_impulse", "split_accumulated_impulse"]
const BODY_FIELDS: Array = ["mass_properties", "position", "orientation", "linear_velocity", "angular_velocity", "split_linear_velocity", "split_angular_velocity", "inertia_world", "inverse_inertia_world"]


## BENCHMARK-ONLY candidate: ConstraintRow.solve() / solve_split() with the linear-Jacobian terms removed; every retained operation keeps its operands and order.
## Only meaningful for a row whose linear_a and linear_b are zero. NOT a proposal to ship as written (see --mode=hazard).
class AngularRow extends "res://Simulation/Solver/constraint_row.gd":
	func solve_angular() -> void:
		var ba: SimRigidBody = body_a
		var bb: SimRigidBody = body_b
		var cdot: float = angular_a.dot(ba.angular_velocity) + angular_b.dot(bb.angular_velocity)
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
		var cdot: float = angular_a.dot(ba.split_angular_velocity) + angular_b.dot(bb.split_angular_velocity)
		var delta: float = -effective_mass * (cdot + split_bias + softness * split_accumulated_impulse)
		var new_total: float = clampf(split_accumulated_impulse + delta, split_min_impulse, split_max_impulse)
		delta = new_total - split_accumulated_impulse
		split_accumulated_impulse = new_total
		ba.split_angular_velocity += ba.inverse_inertia_world * (angular_a * delta)
		bb.split_angular_velocity += bb.inverse_inertia_world * (angular_b * delta)


## Deliberately WRONG candidate (self-check only): body B's angular update is missing.
class DefectNoBodyB extends AngularRow:
	func solve_angular() -> void:
		var before: Vector3 = body_b.angular_velocity
		super()
		body_b.angular_velocity = before

	func solve_split_angular() -> void:
		var before: Vector3 = body_b.split_angular_velocity
		super()
		body_b.split_angular_velocity = before


## Deliberately WRONG candidate (self-check only): a changed angular Jacobian contribution (angular_b scaled by 0.999).
class DefectAngularB extends AngularRow:
	func solve_angular() -> void:
		var kept: Vector3 = angular_b
		angular_b = kept * 0.999
		super()
		angular_b = kept

	func solve_split_angular() -> void:
		var kept: Vector3 = angular_b
		angular_b = kept * 0.999
		super()
		angular_b = kept


## Records the inputs of the angular-only rows of one hinge. Registered immediately BEFORE that hinge; changes nothing in the world.
class CaptureProbe extends "res://Simulation/Solver/sim_constraint.gd":
	var hinge = null
	var owner_tool = null
	var capture: bool = false
	var iteration: int = 0
	var split_iteration: int = 0

	func prepare(_dt: float, _config) -> void:
		iteration = 0
		split_iteration = 0

	func solve_iteration() -> void:
		if capture and (iteration == 0 or iteration == 10):
			owner_tool._capture(hinge, false)
		iteration += 1

	func solve_split_iteration() -> void:
		if capture and (split_iteration == 0 or split_iteration == 10):
			owner_tool._capture(hinge, true)
		split_iteration += 1


var _records_physical: Array = []
var _records_split: Array = []
var _not_constraint_row: int = 0


func _body_record(body) -> Dictionary:
	var out: Dictionary = {}
	for name in BODY_FIELDS:
		out[name] = body.get(name)
	return out


func _make_body(record: Dictionary):
	var body = SimRigidBody.new()
	for name in BODY_FIELDS:
		body.set(name, record[name])
	return body


func _make_row(script, record: Dictionary):
	var row = script.new(_make_body(record["a"]), _make_body(record["b"]))
	for name in ROW_FIELDS:
		row.set(name, record["row"][name])
	return row


## Replays the hinge's row list on clones of its bodies, in order, recording each angular-only row with what it is about to see.
func _capture(hinge, split: bool) -> void:
	var a = _make_body(_body_record(hinge.body_a))
	var b = _make_body(_body_record(hinge.body_b))
	for source in (hinge._split_rows if split else hinge._physical_rows):
		if source.get_script() != ConstraintRow:
			_not_constraint_row += 1
			continue
		var row = ConstraintRow.new(a, b)
		for name in ROW_FIELDS:
			row.set(name, source.get(name))
		if _zero_linear(source):
			var record_row: Dictionary = {}
			for name in ROW_FIELDS:
				record_row[name] = source.get(name)
			(_records_split if split else _records_physical).append({"row": record_row, "a": _body_record(a), "b": _body_record(b)})
		if split:
			row.solve_split()
		else:
			row.solve()


func _state_bytes(row) -> PackedByteArray:
	var f: Array = []
	for name in ROW_FIELDS:
		f.append(row.get(name))
	for body in [row.body_a, row.body_b]:
		for name in BODY_FIELDS:
			if name != "mass_properties":
				f.append(body.get(name))
		f.append(body.inverse_mass)
	return var_to_bytes(f)


var _chunk: int = 100  # --chunk=N (sensitivity of the absolute level to the working-set size)


## One instance (row + its own two bodies) per captured record, grouped in chunks of `_chunk`.
func _instances(script, records: Array) -> Array:
	var chunks: Array = []
	for i in records.size():
		if i % _chunk == 0:
			chunks.append([])
		chunks[-1].append(_make_row(script, records[i]))
	return chunks


## Puts every state that a solve changes back to the captured value (NOT timed; it also leaves the chunk's data warm, as it is for the hinge in a running solver).
func _restore(rows: Array, records: Array, offset: int) -> void:
	for k in rows.size():
		var row = rows[k]
		var record: Dictionary = records[offset + k]
		row.accumulated_impulse = record["row"]["accumulated_impulse"]
		row.split_accumulated_impulse = record["row"]["split_accumulated_impulse"]
		for pair in [[row.body_a, record["a"]], [row.body_b, record["b"]]]:
			var body = pair[0]
			body.linear_velocity = pair[1]["linear_velocity"]
			body.angular_velocity = pair[1]["angular_velocity"]
			body.split_linear_velocity = pair[1]["split_linear_velocity"]
			body.split_angular_velocity = pair[1]["split_angular_velocity"]


func _run(rows: Array, split: bool, candidate: bool) -> int:
	var t0 := Time.get_ticks_usec()
	if not split and not candidate:
		for r in rows:
			r.solve()
	elif not split:
		for r in rows:
			r.solve_angular()
	elif not candidate:
		for r in rows:
			r.solve_split()
	else:
		for r in rows:
			r.solve_split_angular()
	return Time.get_ticks_usec() - t0


## Self-checks on one solve of every captured record. Returns the printable result fields.
func _checks(records: Array, split: bool) -> String:
	var inputs_differ := 0
	var mismatch := 0
	var nonzero_a := 0
	var nonzero_b := 0
	var changed_w := 0
	var defect_no_b := 0
	var defect_angular_b := 0
	for record in records:
		var base = _make_row(ConstraintRow, record)
		var cand = _make_row(AngularRow, record)
		var bad1 = _make_row(DefectNoBodyB, record)
		var bad2 = _make_row(DefectAngularB, record)
		if _state_bytes(base) != _state_bytes(cand):
			inputs_differ += 1
		if base.angular_a != Vector3.ZERO:
			nonzero_a += 1
		if base.angular_b != Vector3.ZERO:
			nonzero_b += 1
		var wa: Vector3 = base.body_a.split_angular_velocity if split else base.body_a.angular_velocity
		var wb: Vector3 = base.body_b.split_angular_velocity if split else base.body_b.angular_velocity
		_run([base], split, false)
		for other in [cand, bad1, bad2]:
			_run([other], split, true)
		if wa != (base.body_a.split_angular_velocity if split else base.body_a.angular_velocity) or wb != (base.body_b.split_angular_velocity if split else base.body_b.angular_velocity):
			changed_w += 1
		var reference: PackedByteArray = _state_bytes(base)
		if reference != _state_bytes(cand):
			mismatch += 1
		if reference != _state_bytes(bad1):
			defect_no_b += 1
		if reference != _state_bytes(bad2):
			defect_angular_b += 1
	var tag: String = "split" if split else "physical"
	return "%s_records=%d %s_inputs_differ=%d %s_bytewise_mismatches=%d %s_nonzero_angular_a=%d %s_nonzero_angular_b=%d %s_rows_changing_angular_velocity=%d %s_defect_no_body_b_detected=%d %s_defect_angular_b_detected=%d" % [
		tag, records.size(), tag, inputs_differ, tag, mismatch, tag, nonzero_a, tag, nonzero_b, tag, changed_w, tag, defect_no_b, tag, defect_angular_b]


func _hinge_mode(scenario: String, rep_index: int) -> void:
	var w = SimWorld.new()
	var asm = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), w)
	var plain = SimWorld.new()
	var plain_asm = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), plain)
	var probes: Array = []
	var i: int = w.constraints.size() - 1
	while i >= 0:
		var c = w.constraints[i]
		if _is_hinge(c):
			var probe = CaptureProbe.new(c.body_a, c.body_b)
			probe.hinge = c
			probe.owner_tool = self
			w.constraints.insert(i, probe)
			probes.append(probe)
		i -= 1
	for step in 1400:
		for probe in probes:
			probe.capture = step >= 200 and step % 20 == 0
		_inputs(scenario, step, asm)
		_inputs(scenario, step, plain_asm)
		w.step()
		plain.step()
	var undisturbed := true
	for k in w.bodies.size():
		if var_to_bytes(_body_record(w.bodies[k]).values().slice(1)) != var_to_bytes(_body_record(plain.bodies[k]).values().slice(1)):
			undisturbed = false
	print("RESULT HINGE_CHECK scenario=%s hinges=%d capture_run_final_bodies_equal_to_plain_run=%s rows_not_constraint_row=%d %s %s" % [scenario, probes.size(), undisturbed, _not_constraint_row,
		_checks(_records_physical, false), _checks(_records_split, true)])
	for split in [false, true]:
		var records: Array = _records_split if split else _records_physical
		var times: Array = [[], []]
		var faster := 0
		var sets: Array = [_instances(ConstraintRow, records), _instances(AngularRow, records)]
		for pass_index in 9:
			var total: Array = [0, 0]
			for chunk_index in sets[0].size():
				var order: Array = [0, 1] if (pass_index + chunk_index + rep_index) % 2 == 0 else [1, 0]
				for which in order:
					var rows: Array = sets[which][chunk_index]
					_restore(rows, records, chunk_index * _chunk)
					total[which] += _run(rows, split, which == 1)
			var pass_ns: Array = [1000.0 * total[0] / records.size(), 1000.0 * total[1] / records.size()]
			times[0].append(pass_ns[0])
			times[1].append(pass_ns[1])
			if pass_ns[1] < pass_ns[0]:
				faster += 1
		print("RESULT HINGE scenario=%s rep=%d kind=%s chunk=%d passes=9 baseline_ns=%.1f candidate_ns=%.1f difference_ns=%.1f difference_pct=%.1f passes_candidate_faster=%d baseline_min=%.1f baseline_max=%.1f candidate_min=%.1f candidate_max=%.1f" % [
			scenario, rep_index, "split" if split else "physical", _chunk, _med(times[0]), _med(times[1]), _med(times[0]) - _med(times[1]),
			100.0 * (_med(times[0]) - _med(times[1])) / _med(times[0]), faster, times[0].min(), times[0].max(), times[1].min(), times[1].max()])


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
		var line := "RESULT STEP scenario=%s pop=%s n=%d final_chassis_state_equal=%s solver_iterations=%d" % [scenario, pop, idx.size(), same, w.config.solver_iterations]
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
			var row = ConstraintRow.new(a, b) if variant == 0 else AngularRow.new(a, b)
			row.angular_a = Vector3(-1.0, 0.0, 0.0); row.angular_b = Vector3(1.0, 0.0, 0.0)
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
	var mode := "step"; var scenario := "straight"; var steps := 1400; var rep_index := 0
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--mode="): mode = a.trim_prefix("--mode=")
		if a.begins_with("--scenario="): scenario = a.trim_prefix("--scenario=")
		if a.begins_with("--steps="): steps = int(a.trim_prefix("--steps="))
		if a.begins_with("--rep="): rep_index = int(a.trim_prefix("--rep="))
		if a.begins_with("--chunk="): _chunk = maxi(1, int(a.trim_prefix("--chunk=")))
	match mode:
		"step": _step_mode(scenario, steps)
		"micro": _micro_mode()
		"hinge": _hinge_mode(scenario, rep_index)
		"hazard": _hazard_mode()
	quit(0)
