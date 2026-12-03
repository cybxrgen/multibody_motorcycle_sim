extends SceneTree
## M2.5.4 Stage D1: instrumentation overhead benchmark (headless, no rendering). Same workload for every configuration: the production prototype with contact
## patches, throttle 0.4, steering 0.1, 120 Hz, the project's solver iterations, N fixed steps stepped back to back (NOT paced by a frame loop, so the
## number is the CPU cost of a step, not FPS).
##   godot --headless --path <project_dir> --script res://Tools/profile_overhead_benchmark.gd -- [--steps=3000] [--warmup=500] [--reps=5]
## Configurations (each repetition builds a fresh world; the order of the three is rotated between repetitions so a slow start or thermal drift does not
## always fall on the same configuration):
##   off       no probe, no profiler (the step as it was before D1)
##   timers    StepProfiler attached, no recorder, no probe (phase timers only)
##   recorded  telemetry probe with profiling + RuntimeRecorder writing the real JSONL file (the normal recording workflow)
##   recnoprof telemetry probe WITHOUT profiling + recorder (the M2.5.4.5 recording, to separate the recorder's cost from the profiler's)
## Output: one line per repetition and configuration (mean microseconds per step), then median / min / max / (max-min)/median per configuration and the
## ratios to `off`. Absolute numbers are machine-specific: compare configurations within one run, never across machines.

const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const Recorder = preload("res://Simulation/Debug/runtime_recorder.gd")
const Probe = preload("res://Simulation/Debug/motorcycle_telemetry_probe.gd")
const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")

const CONFIGS: Array = ["off", "timers", "recorded", "recnoprof"]


func _initialize() -> void:
	var steps: int = 3000
	var warmup: int = 500
	var reps: int = 5
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--steps="):
			steps = int(arg.trim_prefix("--steps="))
		elif arg.begins_with("--warmup="):
			warmup = int(arg.trim_prefix("--warmup="))
		elif arg.begins_with("--reps="):
			reps = int(arg.trim_prefix("--reps="))
	print("overhead benchmark: steps=%d warmup=%d reps=%d engine=%s" % [steps, warmup, reps, Engine.get_version_info().string])
	var results: Dictionary = {}
	for c in CONFIGS:
		results[c] = []
	for rep in reps:
		for k in CONFIGS.size():
			var name: String = CONFIGS[(k + rep) % CONFIGS.size()]
			var us: float = _run(name, steps, warmup)
			results[name].append(us)
			print("rep %d  %-9s %9.2f us/step" % [rep, name, us])
	var base: float = _median(results["off"])
	print("--- summary (us per step) ---")
	for c in CONFIGS:
		var v: Array = results[c]
		var med: float = _median(v)
		var lo: float = v.min()
		var hi: float = v.max()
		print("%-9s median %9.2f  min %9.2f  max %9.2f  spread %5.1f%%  ratio to off %.3f  (+%.2f us)" % [c, med, lo, hi, 100.0 * (hi - lo) / med, med / base, med - base])
	quit(0)


func _median(v: Array) -> float:
	var s: Array = v.duplicate()
	s.sort()
	var n: int = s.size()
	return s[n / 2] if n % 2 == 1 else 0.5 * (s[n / 2 - 1] + s[n / 2])


func _run(config: String, steps: int, warmup: int) -> float:
	var world: SimWorld = SimWorld.new()
	var assembly = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	assembly.controls.set_inputs(0.4, 0.0, 0.1)
	var probe: Probe = null
	var recorder: Recorder = null
	var timers: StepProfiler = null
	var dir: String = "user://bench_%08x" % randi()
	if config == "timers":
		timers = StepProfiler.new()
		world.profiler = timers
		assembly.front_tire_patch.profiler = timers
		assembly.rear_tire_patch.profiler = timers
		assembly.front_tire_patch.profile_wheel = 0
		assembly.rear_tire_patch.profile_wheel = 1
	elif config == "recorded" or config == "recnoprof":
		recorder = Recorder.new()
		recorder.log_dir = dir
		probe = Probe.new()
		probe.profiling_enabled = config == "recorded"
		probe.attach(world, assembly, recorder)
		if not recorder.start(probe.session_metadata("bench", "prototype")):
			push_error("recorder did not start: " + recorder.last_error)
			return -1.0
	for i in warmup:
		world.step()
	var t0: int = Time.get_ticks_usec()
	for i in steps:
		world.step()
	var elapsed: int = Time.get_ticks_usec() - t0
	if recorder != null:
		probe.detach()
		recorder.stop()
		var d: DirAccess = DirAccess.open(ProjectSettings.globalize_path(dir))
		if d != null:
			for f in d.get_files():
				d.remove(f)
			DirAccess.remove_absolute(ProjectSettings.globalize_path(dir))
	return float(elapsed) / float(steps)
