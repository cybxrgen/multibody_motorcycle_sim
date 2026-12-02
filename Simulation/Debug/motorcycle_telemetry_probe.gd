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
const RuntimeRecorder = preload("res://Simulation/Debug/runtime_recorder.gd")

var recorder: RuntimeRecorder = null
var assembly = null
var world = null
## Incremented by the scene at every reset; lets the analysis separate simulated worlds inside one recording.
var epoch: int = 0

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
	if world != null:
		world.step_observer = self


## Removes the observer from the world (only if it is this probe).
func detach() -> void:
	if world != null and world.step_observer == self:
		world.step_observer = null
	world = null
	assembly = null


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
	# The recorder schema has no controller block (M2.5.4.4 added an optional steering-angle PID test mode that it does not record).
	meta["controller"] = null
	unavailable["controller"] = "controller state is not recorded: the M2.5.4.4 steering-angle PID test mode is not part of schema version 1, and steps[].inputs.steering is always the MANUAL steering input, also while the PID owns the steering hinge motor"
	meta["git_commit"] = null
	unavailable["git_commit"] = "not supplied: no build information file exists and the repository is not reliably readable at run time"
	meta["input_semantics"] = "inputs are set once per rendered frame by the scene and consumed at every fixed step of that frame; each step record holds the values apply_forces() consumed in that step"
	meta["unavailable"] = unavailable
	return meta


# --- step observer interface ---

func on_step_begin(w) -> void:
	_begin_step_count = w.step_count
	_begin_sim_time = w.simulation_time
	var controls = assembly.controls if assembly != null else null
	_begin_apply_count = controls.apply_count if controls != null else 0
	_begin_usec = Time.get_ticks_usec()  # last statement: the probe's own work above is tiny and precedes the measured interval


func on_step_end(w, completed: bool) -> void:
	var duration_usec: int = Time.get_ticks_usec() - _begin_usec  # first statement
	if recorder == null or not recorder.is_recording():
		return
	var record: Dictionary = {"epoch": epoch, "sim_step": _begin_step_count, "sim_time": _begin_sim_time, "dt": w.config.fixed_timestep,
		"duration_ms": float(duration_usec) * 1.0e-3, "completed": completed, "fault": null if completed else str(w.numerical_fault),
		"in_frame": _frame_open}
	if _frame_open:
		_frame_steps += 1
	if assembly != null:
		_add_controls(record)
		_add_state(record)
	recorder.record_step(record)


func _add_controls(record: Dictionary) -> void:
	var controls = assembly.controls
	if controls == null:
		record["inputs"] = null
		record["inputs_applied"] = false
		return
	var applied: bool = controls.apply_count == _begin_apply_count + 1
	record["inputs_applied"] = applied
	if applied:
		# brake is ONE input that loads both wheels; the front / rear torques are the per-wheel result of that step.
		record["inputs"] = {"throttle": controls.last_applied_throttle, "brake": controls.last_applied_brake, "steering": controls.last_applied_steering}
		record["control_torques"] = {"drive": controls.last_drive_torque, "front_brake": controls.last_front_brake_torque, "rear_brake": controls.last_rear_brake_torque}
	else:
		record["inputs"] = null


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
