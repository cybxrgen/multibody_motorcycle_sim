extends SceneTree
## Stage D3-2 in-process A/B step-time benchmark (tool, not part of the suite; see TESTING.md, Stage D3 validation).
## Builds TWO identical motorcycle worlds in ONE process. World A is the production build (tyre normal rows use the one-sided update while the ground is
## inert). World B is the same build with its tyre patch supports replaced by Tests/reference_tire_patch_normal_support_d3.gd (the general two-body row
## update, the behaviour before D3-2), with every parameter copied. The two worlds are stepped ALTERNATELY (A,B,A,B... with the order swapped every other pair), so
## machine noise and drift hit both equally; the trajectories are identical (checked at the end) so both do the same work.
## Output (microseconds per fixed step, 200 warm-up pairs excluded): median / mean of each world, the paired ratio A/B (median and quartiles of the
## per-pair ratios), the share of pairs in which A is faster. With --profile=1 the D1 timers are attached to both worlds and the per-wheel tyre normal-row,
## tyre physical, tyre split and hinge times and the cost per row-iteration are reported (the profiler adds overhead to both worlds equally).
## Usage: godot --headless --path <tree> --script res://Tools/d3_ab_benchmark.gd -- --scenario=<straight|steerwin|wheelie|box> [--pairs=1400] [--profile=0|1]
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const RefSupport = preload("res://Tests/reference_tire_patch_normal_support_d3.gd")

func _swap_supports_for_reference(world, asm) -> Array:
	var supports: Array = []
	for i in world.constraints.size():
		var c = world.constraints[i]
		if c.get_script().resource_path.ends_with("tire_patch_normal_support.gd"):
			var r = RefSupport.new(c.body_a, c.body_b, c.geometry, c.wheel_radius, c.plane_point, c.plane_normal, c.stiffness_density, c.damping_density,
					c.max_compression, c.lateral_count, c.circumferential_count)
			r.tire = c.tire.duplicate_spec() if c.tire != null else null
			r.surface_friction = c.surface_friction
			r.plane_normal = c.plane_normal
			world.constraints[i] = r
			supports.append(r)
		else:
			pass
	return supports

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
		"box":
			pass
	asm.controls.set_inputs(th, 0.0, st)

func _med(a: PackedFloat64Array) -> float:
	var s := a.duplicate(); s.sort()
	return s[s.size() / 2]

func _q(a: PackedFloat64Array, f: float) -> float:
	var s := a.duplicate(); s.sort()
	return s[int(f * (s.size() - 1))]

func _initialize() -> void:
	var scenario := "straight"; var pairs := 1400; var profile := 0
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--scenario="): scenario = a.trim_prefix("--scenario=")
		if a.begins_with("--pairs="): pairs = int(a.trim_prefix("--pairs="))
		if a.begins_with("--profile="): profile = int(a.trim_prefix("--profile="))
	var wa = SimWorld.new(); var wb = SimWorld.new()
	var aa = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), wa)
	var ab = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), wb)
	var sup_b: Array = _swap_supports_for_reference(wb, ab)
	var profs: Array = [null, null]
	if profile == 1:
		for k in 2:
			var prof = StepProfiler.new()
			profs[k] = prof
			var w = wa if k == 0 else wb
			w.profiler = prof
		aa.front_tire_patch.profiler = profs[0]; aa.rear_tire_patch.profiler = profs[0]
		aa.front_tire_patch.profile_wheel = 0; aa.rear_tire_patch.profile_wheel = 1
		# World B's supports in world.constraints order: front then rear (same order as the builder registered them)
		sup_b[0].profiler = profs[1]; sup_b[1].profiler = profs[1]
		sup_b[0].profile_wheel = 0; sup_b[1].profile_wheel = 1
	var warm := 200
	var ta := PackedFloat64Array(); var tb := PackedFloat64Array(); var ratios := PackedFloat64Array()
	var wins := 0
	var acc := [{"nr_f": 0, "nr_r": 0, "tp_f": 0, "tp_r": 0, "ts_f": 0, "ts_r": 0, "hp": 0, "hs": 0, "nrc_f": 0, "nrc_r": 0, "rit_f": 0, "rit_r": 0, "core": 0},
		{"nr_f": 0, "nr_r": 0, "tp_f": 0, "tp_r": 0, "ts_f": 0, "ts_r": 0, "hp": 0, "hs": 0, "nrc_f": 0, "nrc_r": 0, "rit_f": 0, "rit_r": 0, "core": 0}]
	for i in pairs:
		_inputs(scenario, i, aa)
		_inputs(scenario, i, ab)
		var first_is_a: bool = (i % 2 == 0)
		var dta := 0; var dtb := 0
		for turn in 2:
			var run_a: bool = (turn == 0) == first_is_a
			var t0 := Time.get_ticks_usec()
			if run_a:
				wa.step()
				dta = Time.get_ticks_usec() - t0
			else:
				wb.step()
				dtb = Time.get_ticks_usec() - t0
		if i >= warm:
			ta.append(float(dta)); tb.append(float(dtb)); ratios.append(float(dta) / float(dtb))
			if dta < dtb: wins += 1
			if profile == 1:
				for k in 2:
					var p = profs[k]
					var s: Dictionary = acc[k]
					var C := StepProfiler.CLASS_COUNT
					var T := StepProfiler.TIRE_FIELD_COUNT
					var nrf: int = p.tire_us[0 * T + StepProfiler.TF_NORMAL_ROWS]
					var nrr: int = p.tire_us[1 * T + StepProfiler.TF_NORMAL_ROWS]
					s.nr_f += nrf; s.nr_r += nrr
					s.tp_f += p.class_us[StepProfiler.ST_PHYSICAL * C + StepProfiler.CL_TIRE_PATCH_FRONT]
					s.tp_r += p.class_us[StepProfiler.ST_PHYSICAL * C + StepProfiler.CL_TIRE_PATCH_REAR]
					s.ts_f += p.class_us[StepProfiler.ST_SPLIT * C + StepProfiler.CL_TIRE_PATCH_FRONT]
					s.ts_r += p.class_us[StepProfiler.ST_SPLIT * C + StepProfiler.CL_TIRE_PATCH_REAR]
					s.hp += p.class_us[StepProfiler.ST_PHYSICAL * C + StepProfiler.CL_HINGE]
					s.hs += p.class_us[StepProfiler.ST_SPLIT * C + StepProfiler.CL_HINGE]
					s.core += p.core_us
					if p.tire_active_rows[0] > 0:
						s.rit_f += p.tire_active_rows[0] * 20; s.nrc_f += nrf
					if p.tire_active_rows[1] > 0:
						s.rit_r += p.tire_active_rows[1] * 20; s.nrc_r += nrr
	var n := ta.size()
	var ma := 0.0; var mb := 0.0
	for k in n: ma += ta[k]; mb += tb[k]
	ma /= n; mb /= n
	# trajectory identity of the two worlds (bytes of all body states)
	var same := true
	for k in wa.bodies.size():
		var x = wa.bodies[k]; var y = wb.bodies[k]
		if var_to_bytes([x.position, x.orientation, x.linear_velocity, x.angular_velocity]) != var_to_bytes([y.position, y.orientation, y.linear_velocity, y.angular_velocity]):
			same = false
	var line := "AB %s pairs=%d A_median=%.1f B_median=%.1f A_mean=%.1f B_mean=%.1f ratio_of_medians=%.4f paired_ratio_median=%.4f q25=%.4f q75=%.4f A_faster_pairs=%.3f trajectories_identical=%s final_z=%.2f" % [
		scenario, n, _med(ta), _med(tb), ma, mb, _med(ta) / _med(tb), _med(ratios), _q(ratios, 0.25), _q(ratios, 0.75), float(wins) / n, str(same), aa.chassis.position.z]
	if profile == 1:
		for k in 2:
			var s: Dictionary = acc[k]
			var tag := "A" if k == 0 else "B"
			line += " | %s: core=%.1f nr_f=%.2f nr_r=%.2f tphys_f=%.2f tphys_r=%.2f tsplit_f=%.2f tsplit_r=%.2f hinge_phys=%.2f hinge_split=%.2f ns_rowit_f=%.1f ns_rowit_r=%.1f" % [tag,
				s.core / float(n), s.nr_f / float(n), s.nr_r / float(n), s.tp_f / float(n), s.tp_r / float(n), s.ts_f / float(n), s.ts_r / float(n), s.hp / float(n), s.hs / float(n),
				1000.0 * s.nrc_f / maxf(1.0, s.rit_f), 1000.0 * s.nrc_r / maxf(1.0, s.rit_r)]
	print("RESULT ", line)
	quit(0)
