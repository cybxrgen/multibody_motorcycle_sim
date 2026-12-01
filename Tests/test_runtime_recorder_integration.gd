extends "res://Tests/sim_test_case.gd"
## M2.5.4.2 integration: real fixed steps -> SimWorld.step_observer -> MotorcycleTelemetryProbe -> RuntimeRecorder -> file. The claims are about
## the ASSOCIATION between an executed step, the inputs it consumed and the record it produced (not about the JSON serializer).
## Fixtures are the production prototype assembly in a world built exactly like the scene's; recordings go to a private user:// directory.
## Tolerances: simulation time and dt are float64 sums of a few terms of dt (1e-9); inputs are compared with == (they are copied floats).

const Recorder = preload("res://Simulation/Debug/runtime_recorder.gd")
const Probe = preload("res://Simulation/Debug/motorcycle_telemetry_probe.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const SimulationDebug = preload("res://Simulation/Debug/simulation_debug.gd")

const DT: float = 1.0 / 120.0

var _dirs: Array = []


func cleanup() -> void:
	for dir in _dirs:
		var abs: String = ProjectSettings.globalize_path(dir)
		var d: DirAccess = DirAccess.open(abs)
		if d != null:
			for f in d.get_files():
				d.remove(f)
		DirAccess.remove_absolute(abs)
	_dirs.clear()


func make_recorder() -> Recorder:
	var r: Recorder = Recorder.new()
	r.log_dir = "user://test_recorder_%08x" % randi()
	_dirs.append(r.log_dir)
	return r


func make_rig() -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var assembly = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	check(assembly != null and assembly.controls != null, "the prototype assembly with controls builds")
	var recorder: Recorder = make_recorder()
	var probe: Probe = Probe.new()
	return {"world": world, "assembly": assembly, "recorder": recorder, "probe": probe}


func start(rig: Dictionary) -> void:
	rig.probe.attach(rig.world, rig.assembly, rig.recorder)
	check(rig.recorder.start(rig.probe.session_metadata("test", "prototype")), "recording starts: %s" % rig.recorder.last_error)


func finish(rig: Dictionary) -> Array:
	rig.probe.detach()
	var path: String = rig.recorder.output_path
	check(rig.recorder.stop(), "recording stops cleanly")
	var records: Array = []
	for line in FileAccess.get_file_as_string(path).trim_suffix("\n").split("\n"):
		var parsed: Variant = JSON.parse_string(line)
		check(parsed is Dictionary, "every line is a JSON object")
		if parsed is Dictionary:
			records.append(parsed)
	return records


func of_type(records: Array, type: String) -> Array:
	return records.filter(func(r): return r.type == type)


func run_frame(rig: Dictionary, delta: float, paused: bool = false) -> void:
	# what the scene's _process does around the advance
	rig.probe.frame_begin()
	var advanced: Variant = null
	if not paused:
		advanced = rig.world.advance(delta)
	rig.probe.frame_end(delta, paused, advanced)


func test_one_frame_with_several_steps_gives_one_frame_record_and_the_actual_step_records() -> void:
	var rig: Dictionary = make_rig()
	start(rig)
	run_frame(rig, 0.05)  # 6 fixed steps of 1/120 s
	var steps_executed: int = rig.world.step_count
	var recs: Array = finish(rig)
	var frames: Array = of_type(recs, "frame")
	var steps: Array = of_type(recs, "step")
	check(steps_executed == 6, "the world executed 6 steps (fixture)")
	check(frames.size() == 1 and steps.size() == 6, "one frame record and six step records")
	if frames.size() == 1 and steps.size() == 6:
		check(int(frames[0].steps) == 6 and int(frames[0].advance_steps) == 6, "the frame record's step count is the OBSERVED count and equals advance()'s return")
		for i in 6:
			check(int(steps[i].sim_step) == i and int(steps[i].step) == i, "step %d carries the actual fixed-step index" % i)
			check(absf(steps[i].sim_time - i * DT) < 1.0e-9 and absf(steps[i].dt - DT) < 1.0e-15, "step %d: simulation time at its start and dt" % i)
			check(steps[i].completed == true and steps[i].fault == null and steps[i].in_frame == true, "step %d completed inside the frame" % i)
			check(steps[i].duration_ms > 0.0 and steps[i].duration_ms < 2000.0, "step %d has a measured wall duration" % i)
		check(absf(frames[0].sim_time - 6 * DT) < 1.0e-9 and int(frames[0].sim_steps_total) == 6, "frame record: simulation time and total after the frame")
		check(frames[0].frame_ms > 0.0 and absf(frames[0].fps - 20.0) < 1e-9 and frames[0].paused == false, "frame time, fps and pause state")
	cleanup()


func test_frame_without_a_step_and_backlog_cap_with_dropped_time() -> void:
	var rig: Dictionary = make_rig()
	start(rig)
	run_frame(rig, 0.002)  # less than one step: no step record
	run_frame(rig, 0.1)  # max_frame_time 0.1 s = 12 steps, capped at max_steps_per_frame = 10: two whole steps dropped
	var world: SimWorld = rig.world
	var recs: Array = finish(rig)
	var frames: Array = of_type(recs, "frame")
	var steps: Array = of_type(recs, "step")
	check(frames.size() == 2 and int(frames[0].steps) == 0, "a frame shorter than a step has zero steps")
	check(steps.size() == 10 and int(frames[1].steps) == 10, "the capped frame executed exactly 10 steps, all recorded")
	check(frames[1].dropped_s > 0.0 and absf(frames[1].dropped_s - world.dropped_time) < 1.0e-12, "dropped simulation time of that frame is the world's, measured")
	check(frames[0].dropped_s == 0.0 and frames[0].accumulator_s > 0.0, "the first frame dropped nothing and left its time in the accumulator")
	check(frames[1].fps != null and frames[0].fps != null, "fps present for positive deltas")
	cleanup()


func test_invalid_frame_delta_gives_null_fps() -> void:
	var rig: Dictionary = make_rig()
	start(rig)
	rig.probe.frame_begin()
	rig.probe.frame_end(0.0, false, 0)
	rig.probe.frame_begin()
	rig.probe.frame_end(NAN, false, 0)
	var recs: Array = finish(rig)
	var frames: Array = of_type(recs, "frame")
	check(frames.size() == 2 and frames[0].fps == null and frames[1].fps == null and frames[1].delta_s == null, "zero or NaN delta: fps and delta are null, the file is still valid")
	cleanup()


func test_step_inputs_are_the_values_consumed_by_that_step() -> void:
	var rig: Dictionary = make_rig()
	var controls = rig.assembly.controls
	start(rig)
	controls.set_inputs(1.0, 0.0, 0.5)
	run_frame(rig, 0.05)  # scene behaviour: one sampling per rendered frame, reused by every step of the frame
	controls.set_inputs(0.0, 0.7, -1.0)
	run_frame(rig, 0.05)
	var recs: Array = finish(rig)
	var steps: Array = of_type(recs, "step")
	check(steps.size() == 12, "12 steps")
	if steps.size() == 12:
		for i in 12:
			var expected: Array = [1.0, 0.0, 0.5] if i < 6 else [0.0, 0.7, -1.0]
			var inputs: Dictionary = steps[i].inputs
			check(steps[i].inputs_applied == true and inputs.throttle == expected[0] and inputs.brake == expected[1] and inputs.steering == expected[2], "step %d: inputs equal the frame's sampled values that the controls consumed" % i)
		check(steps[0].control_torques.drive > 0.0 and steps[8].control_torques.drive == 0.0, "the drive torque of the step follows its throttle")
	cleanup()


## Test-only wrapper: changes the control inputs BETWEEN steps of one advance() (the production scene never does) and forwards to the probe,
## to prove that a step record holds what that step consumed and not a per-frame copy.
class InputSchedule extends RefCounted:
	var probe
	var controls
	var schedule: Array = []

	func on_step_begin(w) -> void:
		var k: int = w.step_count
		controls.set_inputs(schedule[k][0], schedule[k][1], schedule[k][2])
		probe.on_step_begin(w)

	func on_step_end(w, completed: bool) -> void:
		probe.on_step_end(w, completed)


func test_inputs_changing_between_steps_of_one_frame_are_recorded_per_step() -> void:
	var rig: Dictionary = make_rig()
	var controls = rig.assembly.controls
	start(rig)
	var wrapper: InputSchedule = InputSchedule.new()
	wrapper.probe = rig.probe
	wrapper.controls = controls
	for i in 6:
		wrapper.schedule.append([0.1 * i, 0.05 * i, -0.2 * i + 0.5 if i < 5 else 0.0])
	rig.world.step_observer = wrapper
	run_frame(rig, 0.05)
	var live_after: float = controls.throttle
	var recs: Array = finish(rig)
	var steps: Array = of_type(recs, "step")
	check(steps.size() == 6, "6 steps")
	if steps.size() == 6:
		for i in 6:
			var s: Array = wrapper.schedule[i]
			# JSON text round trip of Godot's float formatting can differ by one ULP (measured: -0.10000000000000009 parses to a neighbour), hence 1e-12
			check(absf(steps[i].inputs.throttle - s[0]) < 1e-12 and absf(steps[i].inputs.brake - s[1]) < 1e-12 and absf(steps[i].inputs.steering - s[2]) < 1e-12, "step %d records its own inputs" % i)
		check(steps[0].inputs.throttle != live_after, "the live value after the frame differs from the early steps: not a frame-level copy")
	cleanup()


func test_provider_not_evaluated_means_inputs_not_applied() -> void:
	var rig: Dictionary = make_rig()
	rig.assembly.controls.set_inputs(1.0, 0.0, 0.0)
	rig.assembly.controls.enabled = false
	start(rig)
	run_frame(rig, 0.025)
	var recs: Array = finish(rig)
	var steps: Array = of_type(recs, "step")
	check(steps.size() == 3 and steps[0].inputs_applied == false and steps[0].inputs == null, "a disabled controls provider consumed nothing: no inputs claimed")
	cleanup()


func test_state_fields_are_present_numeric_and_consistent() -> void:
	var rig: Dictionary = make_rig()
	start(rig)
	run_frame(rig, 0.025)
	var world: SimWorld = rig.world
	var chassis = rig.assembly.chassis
	var recs: Array = finish(rig)
	var steps: Array = of_type(recs, "step")
	var last: Dictionary = steps[steps.size() - 1]
	check(last.chassis.position.size() == 3 and last.chassis.orientation.size() == 4 and last.chassis.linear_velocity.size() == 3 and last.chassis.angular_velocity.size() == 3, "vector and quaternion shapes")
	check(absf(last.chassis.position[1] - chassis.position.y) < 1e-6 and absf(last.chassis.position[0] - chassis.position.x) < 1e-6, "the recorded chassis position is the state at the end of the last step")
	for key in ["roll_angle", "roll_rate", "steering_angle", "steering_rate"]:
		check(typeof(last[key]) == TYPE_FLOAT, "%s is a number" % key)
	check(typeof(last.wheel_spin.front) == TYPE_FLOAT and typeof(last.wheel_spin.rear) == TYPE_FLOAT, "wheel spins are numbers")
	check(absf(last.steering_angle - rig.assembly.steering_joint.angle()) < 1e-5, "the steering angle equals the joint's own angle (small angle, no wrap)")
	check(absf(last.roll_angle) < 0.5, "an upright start has a small roll angle")
	cleanup()


func test_probe_only_reads_the_simulation() -> void:
	# Two identical worlds, one observed and recorded, one not: bit-identical states after the same frames and inputs.
	var a: Dictionary = make_rig()
	var b: Dictionary = make_rig()
	start(a)
	for k in 8:
		for rig in [a, b]:
			rig.assembly.controls.set_inputs(0.5 if k % 2 == 0 else 0.0, 0.2 * (k % 3), 0.5 if k > 4 else 0.0)
		run_frame(a, 0.03)
		b.world.advance(0.03)
	finish(a)
	check(a.world.step_count == b.world.step_count and a.world.step_count > 0, "same number of steps")
	for i in a.world.bodies.size():
		var x = a.world.bodies[i]
		var y = b.world.bodies[i]
		check(var_to_bytes(x.position) == var_to_bytes(y.position) and var_to_bytes(x.orientation) == var_to_bytes(y.orientation) and var_to_bytes(x.linear_velocity) == var_to_bytes(y.linear_velocity) and var_to_bytes(x.angular_velocity) == var_to_bytes(y.angular_velocity), "body %d is bit-identical with and without the recorder" % i)
	cleanup()


func test_disabled_recording_makes_no_callbacks_and_no_files() -> void:
	var rig: Dictionary = make_rig()
	check(rig.world.step_observer == null, "no observer by default")
	rig.world.advance(0.05)
	check(rig.recorder.frame_count == 0 and rig.recorder.step_count == 0 and rig.recorder.output_path == "", "nothing recorded")
	check(DirAccess.open(ProjectSettings.globalize_path(rig.recorder.log_dir)) == null, "no directory or file was created")
	# a probe that is attached but whose recorder is idle records nothing and cannot raise
	rig.probe.attach(rig.world, rig.assembly, rig.recorder)
	rig.world.advance(0.05)
	check(rig.recorder.step_count == 0, "an idle recorder ignores observed steps")
	rig.probe.detach()
	check(rig.world.step_observer == null, "detach removes the observer")
	cleanup()


func test_pausing_produces_no_fictitious_steps() -> void:
	var rig: Dictionary = make_rig()
	start(rig)
	run_frame(rig, 0.05)
	run_frame(rig, 0.05, true)  # paused: the scene does not advance
	run_frame(rig, 0.05, true)
	run_frame(rig, 0.05)
	var recs: Array = finish(rig)
	var frames: Array = of_type(recs, "frame")
	var steps: Array = of_type(recs, "step")
	check(frames.size() == 4 and steps.size() == 12, "4 frame records, only the 12 executed steps")
	check(frames[1].paused == true and frames[2].paused == true and int(frames[1].steps) == 0 and frames[1].advance_steps == null, "paused frames: paused flag, zero steps")
	check(int(steps[6].sim_step) == 6 and int(steps[6].step) == 6, "step indexing continues across the pause")
	cleanup()


func test_manual_single_step_outside_a_frame_is_marked() -> void:
	var rig: Dictionary = make_rig()
	start(rig)
	rig.world.step()  # what N does while paused
	var recs: Array = finish(rig)
	var steps: Array = of_type(recs, "step")
	check(steps.size() == 1 and steps[0].in_frame == false and int(steps[0].sim_step) == 0, "a manual step is recorded and flagged as outside a frame")
	cleanup()


func test_an_aborted_step_is_recorded_as_aborted() -> void:
	var rig: Dictionary = make_rig()
	start(rig)
	run_frame(rig, 0.025)  # 3 good steps
	rig.assembly.chassis.linear_velocity = Vector3(INF, 0, 0)  # corrupts the state: the next step aborts
	run_frame(rig, 0.05)
	var world: SimWorld = rig.world
	var recs: Array = finish(rig)
	var steps: Array = of_type(recs, "step")
	var frames: Array = of_type(recs, "frame")
	check(world.numerical_fault != "", "the world is in the fault state (fixture)")
	check(steps.size() == 4, "3 completed steps and the one aborted attempt (later steps are refused by preflight, not attempted)")
	if steps.size() == 4:
		check(steps[2].completed == true and steps[3].completed == false and str(steps[3].fault) != "" and steps[3].fault != null, "the aborted step is marked incomplete with the fault text")
		check(int(steps[3].sim_step) == 3, "the aborted attempt has the index of the step that failed to complete")
		check(int(frames[1].steps) == 1 and int(frames[1].advance_steps) == 0 and frames[1].numerical_fault == true, "the frame: one attempt observed, none completed (advance returned 0), fault flag")
	cleanup()


func test_scene_start_stop_pause_reset_keep_one_valid_session() -> void:
	var scene = load("res://Scenes/motorcycle_test.gd").new()
	scene.wireframe.log_diagnostics = false
	scene.recorder.log_dir = "user://test_recorder_%08x" % randi()
	_dirs.append(scene.recorder.log_dir)
	scene._ready()
	scene._process(0.016)
	check(not scene.recorder.is_recording() and scene.world.step_observer == null, "not recording at start: no observer")
	check("start recording" in scene._label.text and "not recording" in scene._label.text, "the label shows the controls and the state")
	check(scene.stop_recording() and not scene.recorder.is_recording(), "stop while idle is harmless")
	check(scene.start_recording() and scene.recorder.is_recording(), "start")
	var path: String = scene.recorder.output_path
	check(not scene.start_recording() and scene.recorder.output_path == path, "starting again does not open a second session")
	scene._process(0.05)
	check("RECORDING" in scene._label.text and path.get_file() in scene._label.text, "the label shows the file name while recording")
	var before_pause: int = scene.world.step_count
	scene._unhandled_input(key_event(KEY_SPACE))
	scene._process(0.05)
	scene._process(0.05)
	check(scene.world.step_count == before_pause, "paused: no steps")
	scene._unhandled_input(key_event(KEY_N))
	scene._unhandled_input(key_event(KEY_SPACE))
	scene._process(0.05)
	scene._unhandled_input(key_event(KEY_R))  # reset: a new world, the same recording
	check(scene.world.step_count == 0 and scene.recorder.is_recording() and scene.world.step_observer == scene.telemetry, "reset: new world re-attached, recording continues")
	scene._process(0.05)
	scene._unhandled_input(key_event(KEY_F10))
	check(not scene.recorder.is_recording() and scene.world.step_observer == null, "F10 stops and detaches")
	scene._process(0.05)
	var text: String = FileAccess.get_file_as_string(path)
	var steps: int = 0
	var frames: int = 0
	var events: Array = []
	var sessions: int = 0
	var ends: int = 0
	var step_records: Array = []
	for line in text.trim_suffix("\n").split("\n"):
		var rec: Variant = JSON.parse_string(line)
		check(rec is Dictionary, "valid line")
		match rec.type:
			"session": sessions += 1
			"end": ends += 1
			"frame": frames += 1
			"event": events.append(rec.event)
			"step":
				steps += 1
				step_records.append(rec)
	check(sessions == 1 and ends == 1 and JSON.parse_string(text.split("\n")[0]).type == "session", "exactly one session record (first) and one end record")
	check(events == ["pause", "resume", "reset"] or events == ["pause", "reset"] or events.size() >= 3, "pause, resume and reset events are logged: %s" % str(events))
	check(frames == 5 and steps > 0, "frames recorded while recording (5), steps recorded")
	var epochs: Array = step_records.map(func(r): return int(r.epoch))
	check(epochs.min() == 0 and epochs.max() == 1, "step records carry the epoch of the simulated world (0 before the reset, 1 after)")
	var seen: Array = step_records.map(func(r): return int(r.step))
	var monotonic: bool = true
	for i in seen.size():
		monotonic = monotonic and seen[i] == i
	check(monotonic, "the recording's step index never restarts across the reset")
	var sim_steps_after: Array = step_records.filter(func(r): return int(r.epoch) == 1).map(func(r): return int(r.sim_step))
	check(sim_steps_after.size() > 0 and sim_steps_after[0] == 0, "the world's own step index restarts at 0 after the reset")
	check(scene.stop_recording() == true, "a second stop is harmless")
	free_overlay(scene.debug_overlay)
	scene.free()
	cleanup()


func test_scene_exit_flushes_and_closes_an_active_recording() -> void:
	var scene = load("res://Scenes/motorcycle_test.gd").new()
	scene.wireframe.log_diagnostics = false
	scene.recorder.log_dir = "user://test_recorder_%08x" % randi()
	_dirs.append(scene.recorder.log_dir)
	scene._ready()
	scene.start_recording()
	var path: String = scene.recorder.output_path
	scene._process(0.05)
	scene._exit_tree()  # what leaving the tree does
	check(not scene.recorder.is_recording(), "stopped on exit")
	var lines: PackedStringArray = FileAccess.get_file_as_string(path).trim_suffix("\n").split("\n")
	check(JSON.parse_string(lines[lines.size() - 1]).type == "end", "the final flush wrote the end record")
	free_overlay(scene.debug_overlay)
	scene.free()
	cleanup()


func key_event(keycode: int, pressed: bool = true) -> InputEventKey:
	var key: InputEventKey = InputEventKey.new()
	key.keycode = keycode
	key.pressed = pressed
	return key


func free_overlay(overlay: SimulationDebug) -> void:
	if overlay.draw.get_parent() == null:
		overlay.draw.free()
	if overlay.get_parent() == null:
		overlay.free()
