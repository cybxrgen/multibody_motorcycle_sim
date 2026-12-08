extends SceneTree
## Stage D3 step-time benchmark (tool, not part of the suite; see TESTING.md, Stage D3 validation). One run = one scenario on the tree given by --path. --mode=off: no profiler, time world.step() only.
## --mode=timers: StepProfiler attached (D1 timers), per-step phase/class means. First 200 steps are warm-up and excluded.
## Scenarios: straight (throttle 1, no steering), steerwin (throttle 1, +-0.02 steering windows; the bike eventually falls), wheelie (throttle 1 + 3000 N*m pitch pulses), box (no input; the bike tips over and lies on its box contacts).
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
func _initialize() -> void:
	var scenario := "riding"; var mode := "off"; var total := 1400
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--scenario="): scenario = a.trim_prefix("--scenario=")
		if a.begins_with("--mode="): mode = a.trim_prefix("--mode=")
		if a.begins_with("--steps="): total = int(a.trim_prefix("--steps="))
	var world = SimWorld.new()
	var asm = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var prof = null
	if mode == "timers":
		prof = StepProfiler.new()
		world.profiler = prof
		asm.front_tire_patch.profiler = prof; asm.rear_tire_patch.profiler = prof
		asm.front_tire_patch.profile_wheel = 0; asm.rear_tire_patch.profile_wheel = 1
	var warm := 200
	var times: PackedFloat64Array = PackedFloat64Array()
	var sums := {"core": 0, "hinge_prep": 0, "hinge_phys": 0, "hinge_split": 0, "hinge_fin": 0}
	var n := 0
	for i in total:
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
		var t0 := Time.get_ticks_usec()
		world.step()
		var dt := Time.get_ticks_usec() - t0
		if i >= warm:
			times.append(float(dt)); n += 1
			if prof != null:
				sums.core += prof.core_us
				var C := StepProfiler.CLASS_COUNT
				sums.hinge_prep += prof.class_us[StepProfiler.ST_PREPARE * C + StepProfiler.CL_HINGE]
				sums.hinge_phys += prof.class_us[StepProfiler.ST_PHYSICAL * C + StepProfiler.CL_HINGE]
				sums.hinge_split += prof.class_us[StepProfiler.ST_SPLIT * C + StepProfiler.CL_HINGE]
				sums.hinge_fin += prof.class_us[StepProfiler.ST_FINISH * C + StepProfiler.CL_HINGE]
	var sorted := times.duplicate(); sorted.sort()
	var mean := 0.0
	for t in times: mean += t
	mean /= n
	var line := "%s %s mean_us=%.1f median_us=%.1f p95_us=%.1f n=%d final_z=%.2f" % [scenario, mode, mean, sorted[n / 2], sorted[int(n * 0.95)], n, asm.chassis.position.z]
	if prof != null:
		line += " core_mean=%.1f hinge_prep=%.2f hinge_phys=%.2f hinge_split=%.2f hinge_fin=%.2f" % [sums.core / float(n), sums.hinge_prep / float(n), sums.hinge_phys / float(n), sums.hinge_split / float(n), sums.hinge_fin / float(n)]
	print("RESULT ", line)
	quit(0)
