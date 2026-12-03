extends "res://Tests/sim_test_case.gd"
## M2.5.4.5: steering-mode state in the runtime recording. Every claim is checked through the REAL path: MotorcycleControls (apply_forces,
## set_mode, mode_changed) -> SimWorld.step_observer -> MotorcycleTelemetryProbe -> RuntimeRecorder (serialization, buffer, flush) -> file, which is
## then read back line by line. No Dictionary is hand-built as a stand-in for a record. Fixtures are the production prototype assembly in a world
## built like the scene's; recordings go to a private user:// directory.
## Tolerances: values that went through the JSON text round trip are compared at 1e-9 (the integration tests measured 1 ULP differences, 1e-12 for
## inputs; the PID values here are sums of a few terms and 1e-9 is far above that and far below any physical effect); counters, indices and
## booleans are compared exactly. The tests assert on recorded content, not on dynamics, so no physical tolerance is involved.

const Recorder = preload("res://Simulation/Debug/runtime_recorder.gd")
const Probe = preload("res://Simulation/Debug/motorcycle_telemetry_probe.gd")
const Controls = preload("res://Simulation/Motorcycle/motorcycle_controls.gd")
const Validator = preload("res://Simulation/Debug/steering_jsonl_validator.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")

const DT: float = 1.0 / 120.0
const TOL: float = 1.0e-9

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


func make_recorder(recorder: Recorder = null) -> Recorder:
	var r: Recorder = recorder if recorder != null else Recorder.new()
	r.log_dir = "user://test_steering_%08x" % randi()
	_dirs.append(r.log_dir)
	return r


func make_rig(recorder: Recorder = null) -> Dictionary:
	var world: SimWorld = SimWorld.new()
	var assembly = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	check(assembly != null and assembly.controls != null, "the prototype assembly with controls builds")
	return {"world": world, "assembly": assembly, "recorder": make_recorder(recorder), "probe": Probe.new(), "path": ""}


func start(rig: Dictionary) -> void:
	rig.probe.attach(rig.world, rig.assembly, rig.recorder)
	check(rig.recorder.start(rig.probe.session_metadata("test", "prototype")), "recording starts: %s" % rig.recorder.last_error)
	rig["path"] = rig.recorder.output_path


## Detaches the probe, stops the recorder and reads the file back LINE BY LINE (every line must be a JSON object).
func finish(rig: Dictionary) -> Array:
	rig.probe.detach()
	check(rig.recorder.stop(), "recording stops cleanly")
	return read_records(rig.path)


func read_records(path: String) -> Array:
	var records: Array = []
	var f: FileAccess = FileAccess.open(path, FileAccess.READ)
	check(f != null, "the recording can be opened")
	if f == null:
		return records
	while not f.eof_reached():
		var line: String = f.get_line()
		if line == "":
			continue
		var parsed: Variant = JSON.parse_string(line)
		check(parsed is Dictionary, "every line is a JSON object")
		if parsed is Dictionary:
			records.append(parsed)
	f.close()
	return records


func of_type(records: Array, type: String) -> Array:
	return records.filter(func(r): return r.type == type)


func events_of(records: Array, name: String) -> Array:
	return records.filter(func(r): return r.type == "event" and r.event == name)


func step_n(rig: Dictionary, count: int) -> void:
	for i in count:
		rig.world.step()


## The mode of every step record as implied by the session's initial mode and the transition events in file order (what a reader of the file
## reconstructs without looking at the steps' own `steering.mode`).
func replayed_modes(records: Array) -> Array:
	var mode: String = records[0].controller.steering.initial_mode
	var modes: Array = []
	for r in records:
		if r.type == "event" and r.event == "steering_mode_change":
			mode = r.new_mode
		elif r.type == "step":
			modes.append(mode)
	return modes


# ---------------------------------------------------------------- 6.1 mode representation


func test_each_mode_is_serialized_distinctly_with_the_documented_names() -> void:
	check(Probe.mode_name(Controls.Mode.DISABLED) == "disabled", "DISABLED -> disabled")
	check(Probe.mode_name(Controls.Mode.MANUAL) == "manual", "MANUAL -> manual")
	check(Probe.mode_name(Controls.Mode.STEERING_ANGLE) == "steering_angle", "STEERING_ANGLE -> steering_angle")
	check(Probe.mode_name(-1) == "invalid" and Probe.mode_name(3) == "invalid" and Probe.mode_name(99) == "invalid", "an out-of-range value is named `invalid`, never a valid mode")
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	start(rig)
	for mode in [Controls.Mode.DISABLED, Controls.Mode.MANUAL, Controls.Mode.STEERING_ANGLE]:
		c.set_mode(mode)
		step_n(rig, 2)
	var steps: Array = of_type(finish(rig), "step")
	check(steps.size() == 6, "6 step records")
	if steps.size() == 6:
		var expected: Array = ["disabled", "disabled", "manual", "manual", "steering_angle", "steering_angle"]
		for i in 6:
			check(steps[i].steering.mode == expected[i], "step %d records the mode %s (got %s)" % [i, expected[i], steps[i].steering.mode])
	cleanup()


func test_invalid_mode_state_is_explicit_and_never_a_valid_mode() -> void:
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	start(rig)
	c.mode = 7  # a corrupted live value written directly (set_mode() would refuse it)
	step_n(rig, 1)
	var path: String = rig.path
	var steps: Array = of_type(finish(rig), "step")
	check(steps.size() == 1 and steps[0].steering.mode == "invalid" and steps[0].steering.pid == null, "an unknown mode value is recorded as `invalid` with no PID block")
	var report: Dictionary = Validator.new().validate_file(path)
	check(not report.ok and report.errors.any(func(e): return e.code == "MODE_INVALID"), "the validator rejects the `invalid` mode")
	cleanup()


func test_missing_steering_state_is_null_and_not_a_disabled_sample() -> void:
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	c.set_mode(Controls.Mode.DISABLED)
	c.enabled = false  # the provider is skipped: apply_forces() consumes nothing in these steps
	start(rig)
	step_n(rig, 2)
	var steps: Array = of_type(finish(rig), "step")
	check(steps.size() == 2, "2 step records")
	for s in steps:
		check(s.inputs_applied == false and s.has("steering") and s.steering == null, "controls not evaluated: `steering` is null (unknown), not a default Disabled sample")
	cleanup()


# ---------------------------------------------------------------- 6.2 motor-state representation


func test_released_motor_enabled_zero_speed_and_enabled_nonzero_speed_are_distinct() -> void:
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	var rate: float = c.spec.max_steering_rate
	var torque: float = c.spec.max_steering_torque
	start(rig)
	c.set_mode(Controls.Mode.DISABLED)
	step_n(rig, 1)  # 0: released (disabled)
	c.set_mode(Controls.Mode.MANUAL)
	c.set_inputs(0.0, 0.0, 0.5)
	step_n(rig, 1)  # 1: enabled, nonzero target
	c.set_inputs(0.0, 0.0, 0.0)
	step_n(rig, 1)  # 2: released (manual neutral)
	c.set_mode(Controls.Mode.STEERING_ANGLE)
	c.set_pid_gains(0.0, 0.0, 0.0)  # a valid configuration whose output is exactly 0 whatever the error
	step_n(rig, 1)  # 3: ENABLED with a target speed of exactly 0.0
	var steps: Array = of_type(finish(rig), "step")
	check(steps.size() == 4, "4 step records")
	if steps.size() == 4:
		var released: Dictionary = {"enabled": false, "target_speed": null, "max_torque": null}
		check(steps[0].steering.motor == released, "disabled mode: released motor, no command values")
		check(steps[2].steering.motor == released, "manual neutral: the same released representation")
		check(steps[1].steering.motor.enabled == true and absf(steps[1].steering.motor.target_speed - 0.5 * rate) < TOL and steps[1].steering.motor.max_torque == torque, "manual input 0.5: enabled, target 0.5 * max rate, the torque cap")
		var zero_speed: Dictionary = steps[3].steering.motor
		check(zero_speed.enabled == true and zero_speed.target_speed != null and zero_speed.target_speed == 0.0 and zero_speed.max_torque == torque, "enabled with a zero target speed: target_speed is the number 0.0, the torque cap is present")
		check(zero_speed != released and zero_speed.target_speed != steps[0].steering.motor.target_speed, "an enabled zero-speed motor is distinguishable from a released one")
	cleanup()


# ---------------------------------------------------------------- 6.3 PID-state representation


func test_steering_angle_records_setpoint_measurement_output_and_the_configuration() -> void:
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	var rate: float = c.spec.max_steering_rate
	start(rig)
	c.set_mode(Controls.Mode.STEERING_ANGLE)
	check(c.set_pid_setpoint(0.1), "setpoint 0.1 rad accepted")
	step_n(rig, 8)
	check(c.set_pid_gains(12.0, 0.0, 0.0), "gains changed mid-recording")
	step_n(rig, 4)
	var recs: Array = finish(rig)
	var steps: Array = of_type(recs, "step")
	check(steps.size() == 12, "12 step records")
	var kp_session: Dictionary = recs[0].controller.steering.pid
	check(kp_session.kp == 8.0 and kp_session.ki == 0.0 and kp_session.kd == 0.0 and kp_session.output_min == -rate and kp_session.output_max == rate, "the session record holds the PID configuration that interprets the first steps")
	var configs: Array = events_of(recs, "steering_pid_config")
	check(configs.size() == 1 and configs[0].kp == 12.0 and int(configs[0].next_step) == 8, "exactly one configuration event, for the gain change, ahead of step 8 (the session snapshot is not repeated)")
	if steps.size() == 12:
		for i in 12:
			var s: Dictionary = steps[i].steering
			var p: Dictionary = s.pid
			var kp: float = 8.0 if i < 8 else 12.0
			check(s.mode == "steering_angle" and p != null and p.valid == true, "step %d: steering_angle with a valid PID update" % i)
			check(absf(p.setpoint - 0.1) < TOL, "step %d: the setpoint is the commanded 0.1 rad" % i)
			check(absf(p.error - (p.setpoint - p.measurement)) < TOL, "step %d: error = setpoint - measurement" % i)
			var expected_output: float = clampf(kp * p.error, -rate, rate)
			check(absf(p.output - expected_output) < TOL, "step %d: output = Kp * error clamped to the rate limit (kp %s, got %s, want %s)" % [i, kp, p.output, expected_output])
			check(s.motor.enabled == true and s.motor.target_speed == p.output, "step %d: the motor target IS the PID output" % i)
			if i > 0:
				# the measurement is the hinge angle at the START of the step = the recorded end-of-step angle of the previous step
				check(absf(p.measurement - steps[i - 1].steering_angle) < TOL, "step %d: measurement equals the previous step's recorded hinge angle" % i)
	cleanup()


func test_disabled_and_manual_do_not_imply_active_pid_and_nothing_stale_survives_leaving_steering_angle() -> void:
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	start(rig)
	c.set_mode(Controls.Mode.STEERING_ANGLE)
	c.set_pid_setpoint(0.2)
	step_n(rig, 3)
	c.set_mode(Controls.Mode.MANUAL)
	step_n(rig, 2)
	c.set_mode(Controls.Mode.DISABLED)
	step_n(rig, 2)
	var steps: Array = of_type(finish(rig), "step")
	check(steps.size() == 7, "7 step records")
	if steps.size() == 7:
		for i in 3:
			check(steps[i].steering.pid != null and steps[i].steering.pid.valid == true, "step %d: PID object present while steering_angle is active" % i)
		for i in range(3, 7):
			check(steps[i].steering.has("pid") and steps[i].steering.pid == null, "step %d (%s): the pid key is present and null, no stale PID value is presented as current" % [i, steps[i].steering.mode])
		check(steps[3].steering.motor.enabled == false and steps[5].steering.motor.enabled == false, "leaving steering_angle released the motor: the old PID target does not survive")
	cleanup()


# ---------------------------------------------------------------- 6.4 mode transitions


## Test-only observer wrapper: switches the mode at the START of a chosen step, from inside the step observer (the one place a mode can change
## while a step is in progress; the scene itself only changes it between steps).
class ModeAtStep extends RefCounted:
	var probe
	var controls
	var at_step: int = 0
	var mode: int = 0

	func on_step_begin(w) -> void:
		if w.step_count == at_step:
			controls.set_mode(mode)
		probe.on_step_begin(w)

	func on_step_end(w, completed: bool) -> void:
		probe.on_step_end(w, completed)


func test_a_recording_through_all_three_modes_records_every_transition_in_order() -> void:
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	start(rig)
	step_n(rig, 2)                      # 0-1 manual (the initial mode)
	c.set_mode(Controls.Mode.DISABLED)
	step_n(rig, 2)                      # 2-3
	c.set_mode(Controls.Mode.MANUAL)
	step_n(rig, 2)                      # 4-5
	check(c.set_mode(Controls.Mode.MANUAL), "selecting the already active mode succeeds")
	step_n(rig, 2)                      # 6-7 (no transition)
	c.set_mode(Controls.Mode.STEERING_ANGLE)
	step_n(rig, 2)                      # 8-9
	check(not c.set_mode(99), "an unknown mode is refused")
	step_n(rig, 2)                      # 10-11 (still steering_angle, no transition)
	c.set_mode(Controls.Mode.DISABLED)
	step_n(rig, 2)                      # 12-13
	var path: String = rig.path
	var recs: Array = finish(rig)
	var events: Array = events_of(recs, "steering_mode_change")
	var expected: Array = [["manual", "disabled", 2], ["disabled", "manual", 4], ["manual", "steering_angle", 8], ["steering_angle", "disabled", 12]]
	check(events.size() == 4, "exactly 4 transitions (the repeated and the refused selection created none): got %d" % events.size())
	if events.size() == 4:
		for i in 4:
			var e: Dictionary = events[i]
			check(e.previous_mode == expected[i][0] and e.new_mode == expected[i][1], "transition %d: %s -> %s" % [i, expected[i][0], expected[i][1]])
			check(int(e.next_step) == expected[i][2] and int(e.sim_step) == expected[i][2] and absf(e.sim_time - expected[i][2] * DT) < TOL and int(e.epoch) == 0, "transition %d: next_step / sim_step %d, sim_time %d * dt" % [i, expected[i][2], expected[i][2]])
	# ordering: in file order, an event comes after exactly `next_step` step records and before the record with that index
	var steps_seen: int = 0
	for r in recs:
		if r.type == "step":
			steps_seen += 1
		elif r.type == "event" and r.event == "steering_mode_change":
			check(steps_seen == int(r.next_step), "the event sits after exactly next_step (%d) step records (found %d)" % [int(r.next_step), steps_seen])
	# every telemetry sample's mode is determinable from the events alone, and agrees with the mode the step itself records
	var replay: Array = replayed_modes(recs)
	var steps: Array = of_type(recs, "step")
	check(replay.size() == 14 and steps.size() == 14, "14 samples")
	if replay.size() == steps.size():
		for i in steps.size():
			check(replay[i] == steps[i].steering.mode, "sample %d: replayed mode %s equals the recorded mode %s" % [i, replay[i], steps[i].steering.mode])
	var report: Dictionary = Validator.new().validate_file(path)
	check(report.ok and report.mode_transitions == 4 and report.attribution_complete and report.modes_seen.size() == 3, "the validator accepts the recording: %s" % JSON.stringify(report.errors))
	cleanup()


func test_a_transition_made_inside_the_observer_precedes_the_first_step_in_the_new_mode() -> void:
	var rig: Dictionary = make_rig()
	start(rig)
	var wrapper: ModeAtStep = ModeAtStep.new()
	wrapper.probe = rig.probe
	wrapper.controls = rig.assembly.controls
	wrapper.at_step = 3
	wrapper.mode = Controls.Mode.DISABLED
	rig.world.step_observer = wrapper
	step_n(rig, 6)
	var recs: Array = finish(rig)
	var events: Array = events_of(recs, "steering_mode_change")
	check(events.size() == 1 and int(events[0].next_step) == 3 and events[0].previous_mode == "manual" and events[0].new_mode == "disabled", "one manual -> disabled transition for step 3")
	var steps: Array = of_type(recs, "step")
	if steps.size() == 6:
		check(steps[2].steering.mode == "manual" and steps[3].steering.mode == "disabled", "step 2 was consumed in manual, step 3 in disabled: the event splits them exactly")
	var index_event: int = recs.find(events[0]) if events.size() == 1 else -1
	var index_step3: int = recs.find(steps[3]) if steps.size() == 6 else -1
	check(index_event >= 0 and index_event < index_step3, "the event line precedes the record of step 3")
	cleanup()


func test_detach_stops_the_event_stream_and_attaching_twice_does_not_duplicate_it() -> void:
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	rig.probe.attach(rig.world, rig.assembly, rig.recorder)
	rig.probe.attach(rig.world, rig.assembly, rig.recorder)  # as the scene does on a reset: attach() replaces the previous connection
	check(rig.recorder.start(rig.probe.session_metadata("test", "prototype")), "recording starts")
	rig["path"] = rig.recorder.output_path
	c.set_mode(Controls.Mode.DISABLED)
	check(rig.recorder.event_count == 1, "a double attach still yields ONE event per transition (got %d)" % rig.recorder.event_count)
	rig.probe.detach()
	c.set_mode(Controls.Mode.MANUAL)
	check(rig.recorder.event_count == 1, "after detach() a mode change writes nothing")
	check(c.mode_changed.get_connections().is_empty(), "detach() disconnected the signal")
	check(rig.recorder.stop(), "stop")
	cleanup()


func test_a_reset_keeps_the_mode_continuous_and_writes_the_new_epochs_configuration() -> void:
	# what the scene does on R while recording: rebuild the world, restore gains / setpoint / mode, re-attach, write the reset event
	var rig: Dictionary = make_rig()
	var c = rig.assembly.controls
	start(rig)
	c.set_mode(Controls.Mode.STEERING_ANGLE)
	c.set_pid_gains(10.0, 0.0, 0.0)
	c.set_pid_setpoint(0.15)
	step_n(rig, 3)
	var saved: Dictionary = {"mode": c.mode, "kp": c.pid.kp, "ki": c.pid.ki, "kd": c.pid.kd, "setpoint": c.pid.setpoint}
	rig["world"] = SimWorld.new()
	rig["assembly"] = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), rig.world)
	var c2 = rig.assembly.controls
	c2.pid.set_gains(saved.kp, saved.ki, saved.kd)
	c2.set_pid_setpoint(saved.setpoint)
	c2.set_mode(saved.mode)
	rig.probe.epoch += 1
	rig.probe.attach(rig.world, rig.assembly, rig.recorder)
	rig.recorder.record_event("reset", {"epoch": rig.probe.epoch})
	step_n(rig, 3)
	var path: String = rig.path
	var recs: Array = finish(rig)
	var steps: Array = of_type(recs, "step")
	check(steps.size() == 6 and steps[2].steering.mode == "steering_angle" and steps[3].steering.mode == "steering_angle", "the mode is steering_angle on both sides of the reset")
	check(events_of(recs, "steering_mode_change").size() == 1, "the reset itself created no transition (only the initial manual -> steering_angle one)")
	var configs: Array = events_of(recs, "steering_pid_config")
	check(configs.size() == 2 and int(configs[0].next_step) == 0 and int(configs[1].next_step) == 3 and int(configs[1].epoch) == 1 and configs[1].kp == 10.0, "a configuration event precedes the first step of the new epoch")
	check(Validator.new().validate_file(path).ok, "the validator accepts the recording across the reset")
	cleanup()


# ---------------------------------------------------------------- 6.5 recorder integration


func test_serialization_buffering_and_flushing_preserve_the_steering_records() -> void:
	var recorder: Recorder = Recorder.new()
	recorder.flush_record_threshold = 3  # many mid-run flushes: events and steps cross several buffer writes
	var rig: Dictionary = make_rig(recorder)
	var c = rig.assembly.controls
	start(rig)
	c.set_inputs(0.3, 0.2, 0.4)
	for mode in [Controls.Mode.DISABLED, Controls.Mode.MANUAL, Controls.Mode.STEERING_ANGLE, Controls.Mode.MANUAL]:
		c.set_mode(mode)
		step_n(rig, 3)
	rig.probe.frame_begin()
	rig.probe.frame_end(0.016, false, 1)
	var path: String = rig.path
	var recs: Array = finish(rig)
	check(recorder.flush_count > 3, "the buffer was flushed several times during the run (%d flushes)" % recorder.flush_count)
	check(recorder.records_dropped == 0 and recorder.write_failures == 0, "nothing dropped, no write failure")
	check(recs.size() == recorder.records_written, "every written record was read back (%d of %d)" % [recs.size(), recorder.records_written])
	var steps: Array = of_type(recs, "step")
	var events: Array = events_of(recs, "steering_mode_change")
	check(steps.size() == 12 and events.size() == 4 and recs[0].type == "session" and recs[recs.size() - 1].type == "end", "12 steps, 4 transitions, session first, end last")
	check(int(recs[recs.size() - 1].steps) == 12 and int(recs[recs.size() - 1].events) == recorder.event_count, "the end record's counters match")
	var replay: Array = replayed_modes(recs)
	for i in steps.size():
		check(replay[i] == steps[i].steering.mode, "sample %d: the mode survives buffering and flushing" % i)
	# required fields, finite numbers
	for s in steps:
		check(s.has("steering") and s.steering.has("mode") and s.steering.has("motor") and s.steering.has("pid"), "every step has steering.mode / motor / pid keys")
		check(s.steering.motor.has("enabled") and s.steering.motor.has("target_speed") and s.steering.motor.has("max_torque"), "every motor object has enabled / target_speed / max_torque")
		for key in ["target_speed", "max_torque"]:
			check(s.steering.motor[key] == null or is_finite(float(s.steering.motor[key])), "motor.%s is null or a finite number" % key)
		if s.steering.pid != null:
			for key in ["setpoint", "measurement", "error", "output", "unsaturated_output"]:
				check(is_finite(float(s.steering.pid[key])), "pid.%s is finite" % key)
	check(Validator.new().validate_file(path).ok, "the validator accepts this recording")
	cleanup()


func test_existing_telemetry_fields_are_unchanged() -> void:
	var rig: Dictionary = make_rig()
	rig.assembly.controls.set_inputs(0.5, 0.0, 0.25)
	start(rig)
	rig.probe.frame_begin()
	step_n(rig, 2)
	rig.probe.frame_end(0.0167, false, 2)
	var recs: Array = finish(rig)
	var session: Dictionary = recs[0]
	for key in ["type", "schema_version", "session_id", "t", "file", "started_utc", "started_unix", "system", "scene", "motorcycle_prototype", "simulation", "controller", "git_commit", "input_semantics", "unavailable"]:
		check(session.has(key), "session field %s still present" % key)
	check(int(session.schema_version) == Recorder.SCHEMA_VERSION and Recorder.SCHEMA_VERSION == 2, "schema version is 2")
	# D1: the commit is now read at run time. It is either a full hash (and then not listed as unavailable) or null WITH a reason; never invented.
	var commit_ok: bool = (session.git_commit is String and session.git_commit.length() in [40, 64] and not session.unavailable.has("git_commit")) \
			or (session.git_commit == null and session.unavailable.has("git_commit") and str(session.unavailable.git_commit) != "")
	check(commit_ok, "git_commit is a full object name, or null with an explicit reason")
	check(not session.unavailable.has("controller") and session.controller.steering.initial_mode == "manual", "the controller is now described, no longer `unavailable`")
	var step: Dictionary = of_type(recs, "step")[0]
	for key in ["type", "t", "step", "epoch", "sim_step", "sim_time", "dt", "duration_ms", "completed", "fault", "in_frame", "inputs_applied", "inputs", "control_torques", "chassis", "roll_angle", "roll_rate", "steering_angle", "steering_rate", "wheel_spin"]:
		check(step.has(key), "step field %s still present" % key)
	check(step.inputs.throttle == 0.5 and step.inputs.steering == 0.25, "inputs keep their meaning: the MANUAL inputs consumed by the step")
	check(step.steering_angle is float and step.steering_rate is float and step.chassis.has("position") and step.wheel_spin.has("front"), "the existing state fields keep their types")
	var frame: Dictionary = of_type(recs, "frame")[0]
	for key in ["type", "t", "frame", "epoch", "delta_s", "frame_ms", "fps", "steps", "advance_steps", "paused", "script_ms", "sim_time", "sim_steps_total"]:
		check(frame.has(key), "frame field %s still present" % key)
	cleanup()


## A recorder whose writes fail after the session record (the same seam as test_runtime_recorder.gd).
class FailingWriter extends "res://Simulation/Debug/runtime_recorder.gd":
	func _write_text(text: String) -> bool:
		if records_written == 0 and flush_count == 0:
			return super._write_text(text)  # the session record
		return false


func trajectory_bytes(rig: Dictionary) -> PackedByteArray:
	var a = rig.assembly
	var state: Array = []
	for b in [a.chassis, a.steering, a.fork_slider, a.swingarm, a.front_wheel, a.rear_wheel]:
		state.append([b.position, b.orientation, b.linear_velocity, b.angular_velocity])
	state.append([a.steering_joint.motor_enabled, a.steering_joint.motor_target_speed, a.steering_joint.motor_max_torque])
	return var_to_bytes(state)


func drive_all_modes(rig: Dictionary) -> void:
	var c = rig.assembly.controls
	c.set_inputs(0.4, 0.0, 0.6)
	step_n(rig, 10)
	c.set_mode(Controls.Mode.DISABLED)
	step_n(rig, 10)
	c.set_mode(Controls.Mode.STEERING_ANGLE)
	c.set_pid_setpoint(0.2)
	step_n(rig, 12)
	c.set_pid_gains(15.0, 1.0, 0.1)
	step_n(rig, 12)
	c.set_mode(Controls.Mode.MANUAL)
	step_n(rig, 10)


func test_recording_changes_nothing_in_the_simulation_not_even_with_a_failing_recorder() -> void:
	var plain: Dictionary = make_rig()
	drive_all_modes(plain)
	var healthy: Dictionary = make_rig()
	start(healthy)
	drive_all_modes(healthy)
	var failing_recorder: FailingWriter = FailingWriter.new()
	failing_recorder.flush_record_threshold = 4
	failing_recorder.max_buffer_records = 12
	var failing: Dictionary = make_rig(failing_recorder)
	start(failing)
	drive_all_modes(failing)
	check(failing.recorder.is_failed() and failing.recorder.records_dropped > 0, "the failing recorder entered FAILED and counted dropped records (%d)" % failing.recorder.records_dropped)
	check(trajectory_bytes(healthy) == trajectory_bytes(plain), "a healthy recording leaves every body and the hinge motor bit-identical to an unrecorded run")
	check(trajectory_bytes(failing) == trajectory_bytes(plain), "a FAILED recorder leaves them bit-identical too: it cannot affect the simulation or the controller")
	check(failing.assembly.controls.mode == Controls.Mode.MANUAL and failing.assembly.controls.pid_step_count == plain.assembly.controls.pid_step_count, "controller mode and PID update count unchanged")
	finish(healthy)
	failing.probe.detach()
	failing.recorder.stop()
	cleanup()


# ---------------------------------------------------------------- 6.6 consumed state


## Overwrites the LIVE steering state after apply_forces() consumed it and before the probe records the step, and restores it before the next
## step. The production scene never does this; it separates "consumed by the step" from "live when the record is written".
class AfterApplyMutator extends RefCounted:
	var probe
	var controls
	var joint
	var saved_mode: int = 0
	var saved_setpoint: float = 0.0

	func on_step_begin(w) -> void:
		controls.mode = saved_mode  # direct writes: no mode_changed signal, no PID reset
		controls.pid.setpoint = saved_setpoint
		probe.on_step_begin(w)

	func on_step_end(w, completed: bool) -> void:
		controls.mode = Controls.Mode.DISABLED
		controls.pid.setpoint = 9.0
		controls.pid.output = -9.0
		controls.pid.valid_last = false
		joint.motor_enabled = false
		joint.motor_target_speed = 123.0
		joint.motor_max_torque = 77.0
		probe.on_step_end(w, completed)


## A deliberately faulty probe that reads the LIVE steering state (the mistake the consumed-state design avoids).
class LiveReadingProbe extends "res://Simulation/Debug/motorcycle_telemetry_probe.gd":
	func _steering_block(controls) -> Dictionary:
		var joint = assembly.steering_joint
		var mode: int = controls.mode
		return {"mode": mode_name(mode), "motor": {"enabled": joint.motor_enabled, "target_speed": joint.motor_target_speed if joint.motor_enabled else null,
			"max_torque": joint.motor_max_torque if joint.motor_enabled else null}, "pid": null}


func run_consumed_scenario(probe_class) -> Array:
	var rig: Dictionary = make_rig()
	rig["probe"] = probe_class.new()
	var c = rig.assembly.controls
	c.set_mode(Controls.Mode.STEERING_ANGLE)
	c.set_pid_setpoint(0.1)
	start(rig)
	var mutator: AfterApplyMutator = AfterApplyMutator.new()
	mutator.probe = rig.probe
	mutator.controls = c
	mutator.joint = rig.assembly.steering_joint
	mutator.saved_mode = Controls.Mode.STEERING_ANGLE
	mutator.saved_setpoint = 0.1
	rig.world.step_observer = mutator
	step_n(rig, 4)
	return of_type(finish(rig), "step")


func test_recorded_steering_state_is_what_the_step_consumed_not_the_live_state() -> void:
	var steps: Array = run_consumed_scenario(Probe)
	check(steps.size() == 4, "4 step records")
	for i in steps.size():
		var s: Dictionary = steps[i].steering
		check(s.mode == "steering_angle", "step %d: the CONSUMED mode, although the live mode was overwritten with disabled afterwards" % i)
		check(s.pid != null and absf(s.pid.setpoint - 0.1) < TOL and s.pid.valid == true and s.pid.output != -9.0, "step %d: the consumed PID update (setpoint 0.1), not the overwritten live values" % i)
		check(s.motor.enabled == true and s.motor.target_speed != 123.0 and s.motor.max_torque != 77.0 and s.motor.target_speed == s.pid.output, "step %d: the motor command of the step, not the live joint values" % i)


func test_the_consumed_state_test_fails_for_a_probe_that_reads_live_steering_state() -> void:
	# negative control: the same scenario with a probe that reads controls.mode and the joint's motor fields instead of last_applied_*
	var steps: Array = run_consumed_scenario(LiveReadingProbe)
	check(steps.size() == 4, "4 step records")
	var wrong: int = 0
	for s in steps:
		if s.steering.mode != "steering_angle" or s.steering.motor.target_speed == 123.0 or s.steering.motor.enabled == false:
			wrong += 1
	check(wrong == 4, "the live-reading probe records the overwritten state in all 4 steps, so the consumed-state assertions above would fail for it (%d of 4 differ)" % wrong)
	cleanup()
