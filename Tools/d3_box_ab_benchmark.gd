extends SceneTree
## Stage D3-3 in-process A/B step-time benchmark for the box-ground contacts (tool, not part of the suite; see TESTING.md, Stage D3 validation).
## Builds TWO identical motorcycle worlds in ONE process. World A is the production build (BoxGroundContact.prepare() evaluates the corner geometry once). World B
## is the same build with all 32 box-contact slots replaced by Tests/reference_box_ground_contact_d3.gd (the accepted contact before D3-3, which evaluates it twice), every
## parameter copied. The worlds are stepped ALTERNATELY (A,B,A,B... with the order swapped every other pair), so machine noise and drift hit both equally; the trajectories
## are identical (checked at the end), so both do the same work.
## Output (microseconds per fixed step, 200 warm-up pairs excluded): median / mean of each world, the paired ratio A/B (median and quartiles of the per-pair ratios), the share
## of pairs in which A is faster. With --profile=1 the D1 timers are attached to both worlds (same instrumentation cost in both) and the box_contact class times of the three
## solver stages are reported per world, overall and per workload population: steps without any active box corner ("inactive", the riding case) and steps with at least one
## ("active"), plus the D2 timing proxy (box_contact.physical_us of world B > 1,000 us; a timing proxy, not proof of posture or active-corner count).
## Usage: godot --headless --path <tree> --script res://Tools/d3_box_ab_benchmark.gd -- --scenario=<straight|steerwin|wheelie|box|hardsteer> [--pairs=1400] [--profile=0|1]
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const RefContact = preload("res://Tests/reference_box_ground_contact_d3.gd")


## The swapped-in reference contact must be counted as box_contact (the profiler classifies by script file name).
class BoxProfiler extends "res://Simulation/Debug/step_profiler.gd":
	func classify(constraint) -> int:
		var script = constraint.get_script()
		if script != null and String(script.resource_path).get_file() == "reference_box_ground_contact_d3.gd":
			return CL_BOX_CONTACT
		return super(constraint)


func _swap_box_contacts_for_reference(world) -> int:
	var count: int = 0
	for i in world.constraints.size():
		var c = world.constraints[i]
		if c.get_script().resource_path.ends_with("box_ground_contact.gd"):
			var r = RefContact.new(c.body_a, c.body_b, c.box, c.corner_index, c.plane_point, c.plane_normal, c.activation_distance, c.local_anchor_a, c.local_anchor_b, c.local_normal_a)
			r.geometry_valid = c.geometry_valid
			world.constraints[i] = r
			count += 1
	return count


func _inputs(scenario: String, i: int, asm) -> void:
	var th := 0.0; var st := 0.0
	match scenario:
		"straight":
			th = 1.0
		"steerwin":
			th = 1.0
			var m := i % 480
			st = 0.02 if (m >= 120 and m < 240) else (-0.02 if m >= 360 else 0.0)
		"wheelie":
			th = 1.0
			if i >= 300 and (i - 300) % 400 < 20:
				asm.chassis.apply_torque((asm.chassis.orientation * Vector3.RIGHT) * 3000.0)
		"hardsteer":
			th = 0.6
			st = 1.0 if (i / 90) % 2 == 0 else -1.0
		"box":
			pass
	asm.controls.set_inputs(th, 0.0, st)


func _med(a: PackedFloat64Array) -> float:
	if a.is_empty():
		return 0.0
	var s := a.duplicate(); s.sort()
	return s[s.size() / 2]


func _q(a: PackedFloat64Array, f: float) -> float:
	if a.is_empty():
		return 0.0
	var s := a.duplicate(); s.sort()
	return s[int(f * (s.size() - 1))]


func _active_corners(world) -> int:
	var n: int = 0
	for c in world.constraints:
		if "corner_index" in c and "contact_active" in c and c.contact_active:
			n += 1
	return n


func _initialize() -> void:
	var scenario := "straight"; var pairs := 1400; var profile := 0
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--scenario="): scenario = a.trim_prefix("--scenario=")
		if a.begins_with("--pairs="): pairs = int(a.trim_prefix("--pairs="))
		if a.begins_with("--profile="): profile = int(a.trim_prefix("--profile="))
	var wa = SimWorld.new(); var wb = SimWorld.new()
	var aa = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), wa)
	var ab = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), wb)
	var swapped: int = _swap_box_contacts_for_reference(wb)
	var profs: Array = [null, null]
	if profile == 1:
		for k in 2:
			var prof = BoxProfiler.new()
			profs[k] = prof
			(wa if k == 0 else wb).profiler = prof
	var C := StepProfiler.CLASS_COUNT
	var warm := 200
	var ta := PackedFloat64Array(); var tb := PackedFloat64Array(); var ratios := PackedFloat64Array()
	var wins := 0
	# per-step box_contact times: [stage][world], stages 0 prepare, 1 physical, 2 split; and the active-corner count of world A
	var stage_us: Array = [[PackedFloat64Array(), PackedFloat64Array()], [PackedFloat64Array(), PackedFloat64Array()], [PackedFloat64Array(), PackedFloat64Array()]]
	var active_counts := PackedInt32Array()
	for i in pairs:
		_inputs(scenario, i, aa)
		_inputs(scenario, i, ab)
		var first_is_a: bool = (i % 2 == 0)
		var dta := 0; var dtb := 0
		var snap_a: Array = []
		var snap_b: Array = []
		for turn in 2:
			var run_a: bool = (turn == 0) == first_is_a
			var t0 := Time.get_ticks_usec()
			if run_a:
				wa.step()
				dta = Time.get_ticks_usec() - t0
				if profile == 1 and i >= warm:
					var p = profs[0]
					snap_a = [p.class_us[StepProfiler.ST_PREPARE * C + StepProfiler.CL_BOX_CONTACT], p.class_us[StepProfiler.ST_PHYSICAL * C + StepProfiler.CL_BOX_CONTACT], p.class_us[StepProfiler.ST_SPLIT * C + StepProfiler.CL_BOX_CONTACT]]
			else:
				wb.step()
				dtb = Time.get_ticks_usec() - t0
				if profile == 1 and i >= warm:
					var p = profs[1]
					snap_b = [p.class_us[StepProfiler.ST_PREPARE * C + StepProfiler.CL_BOX_CONTACT], p.class_us[StepProfiler.ST_PHYSICAL * C + StepProfiler.CL_BOX_CONTACT], p.class_us[StepProfiler.ST_SPLIT * C + StepProfiler.CL_BOX_CONTACT]]
		if i >= warm:
			ta.append(float(dta)); tb.append(float(dtb)); ratios.append(float(dta) / float(dtb))
			if dta < dtb: wins += 1
			active_counts.append(_active_corners(wa))
			if profile == 1:
				for s in 3:
					stage_us[s][0].append(float(snap_a[s]))
					stage_us[s][1].append(float(snap_b[s]))
	var n := ta.size()
	var ma := 0.0; var mb := 0.0
	for k in n: ma += ta[k]; mb += tb[k]
	ma /= n; mb /= n
	var same := true
	for k in wa.bodies.size():
		var x = wa.bodies[k]; var y = wb.bodies[k]
		if var_to_bytes([x.position, x.orientation, x.linear_velocity, x.angular_velocity]) != var_to_bytes([y.position, y.orientation, y.linear_velocity, y.angular_velocity]):
			same = false
	var steps_active := 0
	for c in active_counts:
		if c > 0: steps_active += 1
	var line := "BOXAB %s pairs=%d swapped_slots=%d A_median=%.1f B_median=%.1f A_mean=%.1f B_mean=%.1f ratio_of_medians=%.4f paired_ratio_median=%.4f q25=%.4f q75=%.4f A_faster_pairs=%.3f trajectories_identical=%s steps_with_active_corner=%d final_z=%.2f" % [
		scenario, n, swapped, _med(ta), _med(tb), ma, mb, _med(ta) / _med(tb), _med(ratios), _q(ratios, 0.25), _q(ratios, 0.75), float(wins) / n, str(same), steps_active, aa.chassis.position.z]
	print("RESULT ", line)
	if profile == 1:
		# populations: all steps, steps without an active corner, steps with at least one, and the D2 timing proxy (world B physical box time > 1000 us)
		var pops: Dictionary = {"all": [], "inactive": [], "active": [], "proxy_high": []}
		for k in n:
			pops["all"].append(k)
			if active_counts[k] > 0: pops["active"].append(k)
			else: pops["inactive"].append(k)
			if stage_us[1][1][k] > 1000.0: pops["proxy_high"].append(k)
		for pop in ["all", "inactive", "active", "proxy_high"]:
			var idx: Array = pops[pop]
			var out := "BOXAB_PROFILE %s pop=%s n=%d" % [scenario, pop, idx.size()]
			for s in 3:
				var stage: String = ["prepare", "physical", "split"][s]
				var va := PackedFloat64Array(); var vb := PackedFloat64Array(); var vr := PackedFloat64Array()
				for k in idx:
					va.append(stage_us[s][0][k]); vb.append(stage_us[s][1][k])
					if stage_us[s][1][k] > 0.0: vr.append(stage_us[s][0][k] / stage_us[s][1][k])
				out += " %s_A=%.1f %s_B=%.1f %s_ratio_median=%.4f %s_A_min=%.1f %s_B_min=%.1f" % [stage, _med(va), stage, _med(vb), stage, _med(vr), stage, _q(va, 0.0), stage, _q(vb, 0.0)]
			print("RESULT ", out)
	quit(0)
