extends RefCounted
## Connects a RuntimeRecorder to the motorcycle simulation (M2.5.4.2). It is the step observer of a SimWorld (on_step_begin / on_step_end,
## attached through `world.step_observer`) and the frame-side adapter for the scene (frame_begin / frame_end). It only READS: it never applies a
## force, never writes a body, a joint or an input, and it is attached only while a recording is active (a world without an observer is
## unchanged and calls nothing here).
##
## Per fixed step it records, from the step actually executed: the world's step index and simulation time at the START of the step, dt, the
## wall duration of the step (monotonic ticks taken at the very end of on_step_begin and the very start of on_step_end, so the probe's own
## serialization is outside the measured interval), the inputs MotorcycleControls.apply_forces() consumed IN THAT STEP (its last_applied_*
## fields, valid only if apply_forces ran exactly once during the step, which `inputs_applied` states), the control torques of that step, and
## the state at the END of the step (the published state of a completed step; the rolled-back state of an aborted one).
##
## Conventions (world frame: +Y up, right-handed; SI units): positions m, velocities m/s, angular velocities rad/s, quaternions (x, y, z, w) of the
## body-to-world rotation. Chassis forward is the body-local -Z axis, chassis right is +X (PHYSICS_CONVENTIONS.md).
##  - roll_angle (rad): atan2(-right_y, up_y) with right / up the chassis local +X / +Y in the world frame: positive = leaning to the right
##    (right side down), 0 = upright. Derived from the orientation; well defined while the chassis is not near a pitch of +-90 degrees.
##  - roll_rate (rad/s): the chassis angular velocity component along its forward axis (-Z), positive in the sense of positive roll.
##  - steering_angle (rad) = wrapped hinge angle in (-pi, pi] and steering_rate (rad/s) = HingeJointConstraint.angle_rate(). The angle is computed
##    here from the joint's public data (the same formula as the joint) instead of calling angle(), which advances the joint's unwrap state.
##  - wheel spin (rad/s): the wheel's world angular velocity component along its own axle (+X of the wheel body).
##
## Steering-control state (M2.5.4.5, schema version 2; full field list and units: TESTING.md, "Runtime performance recorder"). Each step record carries
## `steering` = {mode, motor, pid}, built from the last_applied_* snapshots that MotorcycleControls.apply_forces() wrote IN THAT STEP (the consumed
## mode, the hinge motor command it left in the joint and the PID update it made), never from live fields that may have changed afterwards. It is
## null, never a default Disabled sample, when apply_forces() did not run exactly once in the step (`inputs_applied` false).
##  - mode: "disabled" | "manual" | "steering_angle" (or "invalid" for an out-of-range value). Never inferred from inputs, motor or motion.
##  - motor: {enabled, target_speed (rad/s), max_torque (N m)}; a released motor is {enabled: false, target_speed: null, max_torque: null}, which is
##    distinct from an enabled motor with target_speed 0.0.
##  - pid: only in steering_angle: {setpoint (rad), measurement (rad, hinge angle at the START of the step), error (rad), output (rad/s, the motor
##    target when valid), unsaturated_output (rad/s), saturation (-1, 0, +1), valid}; null in disabled and manual.
## Two events keep the configuration and the transitions: `steering_mode_change` {previous_mode, new_mode, next_step, sim_step, sim_time, epoch} is
## written when MotorcycleControls emits mode_changed (between steps; it precedes the record of the first step in the new mode, `next_step` is that
## record's step index), and `steering_pid_config` {kp 1/s, ki 1/s^2, kd -, output_min / output_max rad/s, next_step, ...} is written at the start of
## the first step after attach and whenever the gains or limits differ from the last written values. Everything goes through the recorder's buffer.
##
## Phase profiling (M2.5.4 Stage D1, optional; field list, timing semantics and accounting: TESTING.md, "Phase profiling"). When `profiling_enabled` is true at
## attach() the probe creates a StepProfiler, hands it to the world (and to the two tyre patches with their wheel labels) and writes a `profile` object in every
## COMPLETED step record (`null` for an aborted step, whose accumulators are partial). The session record states whether profiling is on (`profiling.enabled`) and,
## when it is, the vocabulary of the profile objects; with profiling off no step record carries a `profile` key and nothing is measured. The setting is fixed for
## a recording (the scene refuses to change it while recording): it is never switched inside a session. The probe's own step duration then uses the profiler's
## clock, so the step interval and the phases come from the same readings. Detaching removes the profiler from the world and the patches.
const RuntimeRecorder = preload("res://Simulation/Debug/runtime_recorder.gd")
const MotorcycleControls = preload("res://Simulation/Motorcycle/motorcycle_controls.gd")
const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const BuildInfo = preload("res://Simulation/Debug/build_info.gd")

const EVENT_MODE_CHANGE: String = "steering_mode_change"
const EVENT_PID_CONFIG: String = "steering_pid_config"
const MODE_NAMES: Array = ["disabled", "manual", "steering_angle"]
const MODE_INVALID: String = "invalid"

var recorder: RuntimeRecorder = null
var assembly = null
var world = null
## Phase profiling for the NEXT attach() (see the header). Off by default: a recording made without it is exactly the M2.5.4.5 recording plus the
## `profiling` / `git_commit` session fields.
var profiling_enabled: bool = false
## The active profiler (null unless profiling_enabled was true at attach()). Tests read the last step's accumulators from it.
var profiler = null
## Project root searched by BuildInfo for the commit (a test seam; the project directory by default).
var build_root: String = "res://"
## Incremented by the scene at every reset; lets the analysis separate simulated worlds inside one recording.
var epoch: int = 0

var _controls = null  # the MotorcycleControls whose mode_changed signal is connected (null when detached)
var _pid_config_known: bool = false  # a steering_pid_config (or the session snapshot) holds the values below
var _cfg_kp: float = 0.0
var _cfg_ki: float = 0.0
var _cfg_kd: float = 0.0
var _cfg_min: float = 0.0
var _cfg_max: float = 0.0
var _begin_usec: int = 0
var _begin_apply_count: int = 0
var _begin_step_count: int = 0
var _begin_sim_time: float = 0.0
var _frame_open: bool = false
var _frame_steps: int = 0
var _frame_start_usec: int = 0
var _frame_dropped_before: float = 0.0


func attach(p_world, p_assembly, p_recorder: RuntimeRecorder) -> void:
	detach()
	world = p_world
	assembly = p_assembly
	recorder = p_recorder
	_pid_config_known = false  # the first step after an attach writes the PID configuration it is going to consume
	if assembly != null and assembly.controls != null:
		_controls = assembly.controls
		_controls.mode_changed.connect(_on_mode_changed)
	if world != null:
		world.step_observer = self
		if profiling_enabled:
			profiler = StepProfiler.new()
			world.profiler = profiler
			_label_patches(profiler)


## Removes the observer (and the profiler) from the world (only if it is this probe's).
func detach() -> void:
	if _controls != null and _controls.mode_changed.is_connected(_on_mode_changed):
		_controls.mode_changed.disconnect(_on_mode_changed)
	_controls = null
	if world != null and world.step_observer == self:
		world.step_observer = null
	if profiler != null:
		if world != null and world.profiler == profiler:
			world.profiler = null
		_label_patches(null)
		profiler = null
	world = null
	assembly = null


## Gives each tyre patch the profiler and its wheel slot (front 0, rear 1), or removes both (null). Only the labelled patches are timed per wheel.
func _label_patches(p) -> void:
	if assembly == null:
		return
	var patches: Array = [assembly.front_tire_patch, assembly.rear_tire_patch]
	for i in patches.size():
		if patches[i] != null:
			patches[i].profiler = p
			patches[i].profile_wheel = i if p != null else -1


## Clock of the step interval: the profiler's when profiling (the same readings as the phases), the engine's monotonic clock otherwise.
func _clock_usec() -> int:
	return profiler.now() if profiler != null else Time.get_ticks_usec()


## Metadata of the simulation for the session record (motorcycle specific, built here so the recorder stays generic).
func session_metadata(scene_path: String, prototype_id: String) -> Dictionary:
	var unavailable: Dictionary = {}
	var meta: Dictionary = {"scene": scene_path, "motorcycle_prototype": prototype_id}
	if world != null and world.config != null:
		var c = world.config
		meta["simulation"] = {"fixed_timestep": c.fixed_timestep, "physics_rate_hz": 1.0 / c.fixed_timestep, "max_frame_time": c.max_frame_time,
			"max_steps_per_frame": c.max_steps_per_frame, "solver_iterations": c.solver_iterations, "baumgarte_factor": c.baumgarte_factor,
			"gravity": RuntimeRecorder.vec3(c.gravity)}
	else:
		meta["simulation"] = null
		unavailable["simulation"] = "no world attached"
	var controls = assembly.controls if assembly != null else null
	if controls != null:
		meta["controller"] = {"steering": _steering_metadata(controls)}
		_remember_pid_config(controls.pid)  # the session snapshot is the first known configuration: no duplicate event at the first step
	else:
		meta["controller"] = null
		unavailable["controller"] = "no motorcycle controls are attached: the steering mode and PID configuration are not recorded"
	var build: Dictionary = BuildInfo.read(build_root)
	meta["git_commit"] = build["commit"]  # the exact HEAD commit of the running source, or null with the reason (never invented; uncommitted changes are not detected)
	if build["commit"] != null:
		meta["git_commit_source"] = build["source"]
	else:
		unavailable["git_commit"] = build["reason"]
	meta["profiling"] = StepProfiler.session_description(profiling_enabled)
	meta["input_semantics"] = "inputs are set once per rendered frame by the scene and consumed at every fixed step of that frame; each step record holds the values apply_forces() consumed in that step; inputs.steering is always the MANUAL steering input (the steering mode of the step, in steering.mode, says whether it was used: it is ignored in disabled and steering_angle)"
	meta["unavailable"] = unavailable
	return meta


# --- step observer interface ---

func on_step_begin(w) -> void:
	_begin_step_count = w.step_count
	_begin_sim_time = w.simulation_time
	var controls = assembly.controls if assembly != null else null
	_begin_apply_count = controls.apply_count if controls != null else 0
	_emit_pid_config_if_changed()  # a rare event, written before the step record it belongs to and outside the measured interval
	_begin_usec = _clock_usec()  # last statement: the probe's own work above is tiny and precedes the measured interval


func on_step_end(w, completed: bool) -> void:
	var duration_usec: int = _clock_usec() - _begin_usec  # first statement
	if recorder == null or not recorder.is_recording():
		return
	var record: Dictionary = {"epoch": epoch, "sim_step": _begin_step_count, "sim_time": _begin_sim_time, "dt": w.config.fixed_timestep,
		"duration_ms": float(duration_usec) * 1.0e-3, "completed": completed, "fault": null if completed else str(w.numerical_fault),
		"in_frame": _frame_open}
	if _frame_open:
		_frame_steps += 1
	if profiler != null:
		# the profile of THIS step: the profiler holds exactly the last step's accumulators (it is reset by every begin_step()); an aborted step has none
		record["profile"] = profiler.build_record(duration_usec) if completed and profiler.step_complete else null
	if assembly != null:
		_add_controls(record)
		_add_state(record)
	recorder.record_step(record)


func _add_controls(record: Dictionary) -> void:
	var controls = assembly.controls
	if controls == null:
		record["inputs"] = null
		record["inputs_applied"] = false
		record["steering"] = null
		return
	var applied: bool = controls.apply_count == _begin_apply_count + 1
	record["inputs_applied"] = applied
	record["steering"] = _steering_block(controls) if applied else null  # unknown, never a default Disabled sample
	if applied:
		# brake is ONE input that loads both wheels; the front / rear torques are the per-wheel result of that step.
		record["inputs"] = {"throttle": controls.last_applied_throttle, "brake": controls.last_applied_brake, "steering": controls.last_applied_steering}
		record["control_torques"] = {"drive": controls.last_drive_torque, "front_brake": controls.last_front_brake_torque, "rear_brake": controls.last_rear_brake_torque}
	else:
		record["inputs"] = null


## Stable serialized name of a steering mode (the recording's vocabulary; independent of the enum's integer values).
static func mode_name(mode: int) -> String:
	match mode:
		MotorcycleControls.Mode.DISABLED:
			return "disabled"
		MotorcycleControls.Mode.MANUAL:
			return "manual"
		MotorcycleControls.Mode.STEERING_ANGLE:
			return "steering_angle"
	return MODE_INVALID


## The steering state the step's apply_forces() consumed (see the header). Reads only the last_applied_* snapshots.
func _steering_block(controls) -> Dictionary:
	var mode: int = controls.last_applied_mode
	var motor: Dictionary
	if controls.last_applied_motor_enabled:
		motor = {"enabled": true, "target_speed": RuntimeRecorder.num(controls.last_applied_motor_target_speed), "max_torque": RuntimeRecorder.num(controls.last_applied_motor_max_torque)}
	else:
		motor = {"enabled": false, "target_speed": null, "max_torque": null}  # released: the stored 0.0 values are not a command
	var pid: Variant = null
	if mode == MotorcycleControls.Mode.STEERING_ANGLE:
		pid = {"setpoint": RuntimeRecorder.num(controls.last_applied_pid_setpoint), "measurement": RuntimeRecorder.num(controls.last_applied_pid_measurement),
			"error": RuntimeRecorder.num(controls.last_applied_pid_error), "output": RuntimeRecorder.num(controls.last_applied_pid_output),
			"unsaturated_output": RuntimeRecorder.num(controls.last_applied_pid_unsaturated_output), "saturation": controls.last_applied_pid_saturation,
			"valid": controls.last_applied_pid_valid}
	return {"mode": mode_name(mode), "motor": motor, "pid": pid}


## Session metadata of the steering controller: the vocabulary, the mode at the start and the limits / PID configuration that interpret the steps.
func _steering_metadata(controls) -> Dictionary:
	var spec = controls.spec
	return {"modes": MODE_NAMES.duplicate(), "initial_mode": mode_name(controls.mode), "max_steering_rate": RuntimeRecorder.num(spec.max_steering_rate),
		"max_steering_torque": RuntimeRecorder.num(spec.max_steering_torque),
		"steering_limit": RuntimeRecorder.num(spec.steering_limit) if spec.steering_limit > 0.0 else null,  # null: no limit configured (0 in the spec)
		"pid": _pid_config_fields(controls.pid)}


static func _pid_config_fields(pid) -> Dictionary:
	return {"kp": RuntimeRecorder.num(pid.kp), "ki": RuntimeRecorder.num(pid.ki), "kd": RuntimeRecorder.num(pid.kd),
		"output_min": RuntimeRecorder.num(pid.output_min), "output_max": RuntimeRecorder.num(pid.output_max)}


func _remember_pid_config(pid) -> void:
	_cfg_kp = pid.kp
	_cfg_ki = pid.ki
	_cfg_kd = pid.kd
	_cfg_min = pid.output_min
	_cfg_max = pid.output_max
	_pid_config_known = true


static func _same_float(a: float, b: float) -> bool:
	return a == b or (is_nan(a) and is_nan(b))


## Writes a steering_pid_config event when the PID gains or output limits differ from the last written ones (or none were written yet). The
## configuration only matters through the steps that consume it, and it cannot change inside a step, so sampling here at the start of every step
## captures every change that has an effect, without a per-step record of constant data.
func _emit_pid_config_if_changed() -> void:
	if _controls == null or recorder == null or not recorder.is_recording():
		return
	var pid = _controls.pid
	if _pid_config_known and _same_float(pid.kp, _cfg_kp) and _same_float(pid.ki, _cfg_ki) and _same_float(pid.kd, _cfg_kd) \
			and _same_float(pid.output_min, _cfg_min) and _same_float(pid.output_max, _cfg_max):
		return
	_remember_pid_config(pid)
	var data: Dictionary = _event_position()
	data.merge(_pid_config_fields(pid))
	recorder.record_event(EVENT_PID_CONFIG, data)


## Where an event sits relative to the step records: `next_step` is the recorder step index of the next step record (the first record that can
## reflect the event), `sim_step` / `sim_time` the world's counters at that moment.
func _event_position() -> Dictionary:
	return {"epoch": epoch, "next_step": recorder.step_count, "sim_step": world.step_count if world != null else null,
		"sim_time": world.simulation_time if world != null else null}


## mode_changed handler (an actual change only; it fires between steps, or at the start of one when a test drives it from the observer).
func _on_mode_changed(previous_mode: int, new_mode: int) -> void:
	if recorder == null or not recorder.is_recording():
		return
	var data: Dictionary = _event_position()
	data["previous_mode"] = mode_name(previous_mode)
	data["new_mode"] = mode_name(new_mode)
	recorder.record_event(EVENT_MODE_CHANGE, data)


func _add_state(record: Dictionary) -> void:
	var chassis = assembly.chassis
	var q: Quaternion = chassis.orientation
	var right: Vector3 = q * Vector3.RIGHT
	var up: Vector3 = q * Vector3.UP
	var forward: Vector3 = q * Vector3.FORWARD
	var joint = assembly.steering_joint
	var a: Vector3 = joint.body_a.orientation * joint.local_axis_a
	var p: Vector3 = joint.body_a.orientation * joint.local_reference_a
	var w: Vector3 = joint.body_b.orientation * joint.local_reference_b
	var steering_angle: float = atan2(w.dot(a.cross(p)), w.dot(p))
	record["chassis"] = {"position": RuntimeRecorder.vec3(chassis.position), "orientation": RuntimeRecorder.quat(q),
		"linear_velocity": RuntimeRecorder.vec3(chassis.linear_velocity), "angular_velocity": RuntimeRecorder.vec3(chassis.angular_velocity)}
	record["roll_angle"] = RuntimeRecorder.num(atan2(-right.y, up.y))
	record["roll_rate"] = RuntimeRecorder.num(chassis.angular_velocity.dot(forward))
	record["steering_angle"] = RuntimeRecorder.num(steering_angle)
	record["steering_rate"] = RuntimeRecorder.num(joint.angle_rate())
	record["wheel_spin"] = {"front": RuntimeRecorder.num(assembly.front_wheel.angular_velocity.dot(assembly.front_wheel.orientation * Vector3.RIGHT)),
		"rear": RuntimeRecorder.num(assembly.rear_wheel.angular_velocity.dot(assembly.rear_wheel.orientation * Vector3.RIGHT))}


# --- frame side (called by the scene around world.advance) ---

## Opens a frame: steps observed from now until frame_end() belong to this rendered frame.
func frame_begin() -> void:
	_frame_open = true
	_frame_steps = 0
	_frame_start_usec = Time.get_ticks_usec()
	_frame_dropped_before = world.dropped_time if world != null else 0.0


## Closes the frame and writes its record. `delta` is the render delta of this frame, `paused` the scene's pause state, `advance_result` the
## value returned by world.advance() (null when the world was not advanced, e.g. paused).
func frame_end(delta: float, paused: bool, advance_result: Variant) -> void:
	_frame_open = false
	if recorder == null or not recorder.is_recording():
		return
	var valid: bool = is_finite(delta) and delta > 0.0
	var record: Dictionary = {"epoch": epoch, "delta_s": RuntimeRecorder.num(delta), "frame_ms": RuntimeRecorder.num(delta * 1000.0),
		"fps": 1.0 / delta if valid else null, "steps": _frame_steps, "advance_steps": advance_result, "paused": paused,
		"script_ms": float(Time.get_ticks_usec() - _frame_start_usec) * 1.0e-3}
	if world != null:
		record["accumulator_s"] = world.accumulator
		record["dropped_s"] = world.dropped_time - _frame_dropped_before
		record["dropped_total_s"] = world.dropped_time
		record["sim_time"] = world.simulation_time
		record["sim_steps_total"] = world.step_count
		record["numerical_fault"] = world.numerical_fault != ""
	recorder.record_frame(record)
