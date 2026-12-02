extends "res://Simulation/Core/sim_force_provider.gd"
## Basic direct controls of the motorcycle (M2.5.2): normalized throttle, brake and steering inputs turned into physics every FIXED
## step. A direct input-to-physics interface, NOT a powertrain, engine, brake system or rider (the manual path has no controller, no countersteering, no
## balancing; the TEMPORARY steering operating modes of M2.5.4.4 (Disabled, Manual, Steering angle) are described further below; Manual is the default and is the behaviour described here). It is a generic SimForceProvider: the world calls apply_forces() once per fixed step (never once per render frame), it only
## uses the torque API for the wheel / carrier pairs of drive and brake and the existing steering hinge motor for steering (never a chassis or steering-body force or torque), it never writes poses or velocities, and the physics code never
## reads the keyboard (the scene translates keys into set_inputs()).
##
## Inputs (validated, never clamped): throttle in [0, 1], brake in [0, 1], steering in [-1, 1] (+1 = steer LEFT: positive steering-hinge
## angle, see PHYSICS_CONVENTIONS.md). set_inputs() refuses an invalid set (finite and in range) and keeps the old values; validate()
## reports invalid values written directly, which makes SimWorld refuse to step.
##
## ---- Throttle: axle torque on the rear wheel ----
## tau = throttle * max_drive_torque about the rear axle u (the wheel's own +X): torque -tau u on the wheel (forward rolling is a NEGATIVE
## rate about +X), and the equal and opposite +tau u on the swingarm that carries the axle (an internal pair, no net external torque).
## No force is ever applied to the chassis or the wheel: the forward force on the motorcycle exists only because the tyre model turns the
## resulting slip into traction. Zero throttle applies exactly zero torque.
##
## ---- Brake: torque opposing the wheel's rotation, both wheels ----
## For each wheel, w_rel = (w_wheel - w_carrier) . u is the rate of the axle hinge (carrier = fork slider / swingarm). The brake torque
## magnitude is  T = min(brake * max_brake_torque_wheel, STOP_FRACTION I_red |w_rel| / dt)  with I_red = 1 / (1 / I_wheel_axle + 1 / I_carrier_axle) the
## reduced inertia about the axle; the torque is  -sign(w_rel) T u  on the wheel and the opposite on the carrier. Hence the brake
##  * opposes the actual spin (sign of w_rel), is zero at w_rel = 0 (cannot reverse a stationary wheel),
##  * can at most remove STOP_FRACTION (1/2) of the relative rotation per step (the cap), so it decays to rest and never past it,
##  * has power  -T |w_rel| <= 0: it never injects energy.
## The friction limit of the braked wheel is the tyre model's (combined slip ellipse); the brake never applies a chassis force.
##
## ---- Throttle and brake together ----
## Both torques are applied (their sum acts on the rear wheel). There is no priority and no interlock: the brake caps at the spin that
## exists at the start of the step, the drive adds its own torque.
##
## ---- Steering: the steering hinge motor ----
## Active command (steering != 0): the existing steering HingeJoint's motor is enabled every fixed step with target rate
## steering * max_steering_rate (rad/s) and torque cap max_steering_torque (N m). Neutral input (steering == 0.0, exactly: the inputs are
## validated, never dead-zoned or filtered, and the keyboard mapping yields exactly 0.0 for no key or two opposing keys, so there is no
## threshold to chatter around) releases the motor with release_motor(): disabled, target 0, cap 0. A velocity servo with target 0 would
## actively hold the steering rotation at rest (a rate lock up to the torque cap) and suppress the response to caster / trail and
## gyroscopic torques; the released hinge is a free hinge again. There is no holding torque, no return spring and no angle controller.
## The hinge's own angle limits always apply (an active motor target is clamped into the rate the limit rows admit, the motor never
## pushes through a stop) and the motor is part of the hinge constraint, so the hinge itself is never bypassed.
## Disabling the provider (enabled = false) or removing it leaves the last motor command in the hinge: use release_motor().

## ---- Steering operating modes (M2.5.4.4): TEMPORARY interactive steering-test facility, NOT the rider-control architecture ----
## Three explicit modes select who may command the steering hinge motor. All three use the SAME actuator: the existing steering HingeJoint motor
## (a velocity servo row of the constraint solver with a torque cap and the hinge's angle limits). No mode applies a force or a torque to the
## chassis or to the steering body, writes a velocity, an angular velocity or an orientation, or has any other actuator path.
## mode DISABLED:  the facility is switched off and NOBODY commands the steering actuator: the PID is off (state cleared), the manual steering
##                 input is NOT used, and the motor is released every fixed step (release_motor(): disabled, target 0, cap 0), so the hinge is a
##                 free hinge. Throttle and brake are not steering and stay as above.
## mode MANUAL:    explicit manual steering authority (the default; the behaviour of M2.5.2 / M2.5.4.1, unchanged). The manual steering input
##                 s in [-1, 1] commands the hinge motor as described under "Steering" above (s != 0: target rate s * max_steering_rate, cap
##                 max_steering_torque; s == 0: released). The PID is idle (off, state cleared).
## mode STEERING_ANGLE: closed loop on the existing steering hinge motor and nothing else.
##   setpoint     steering-hinge angle, rad (+ = steer LEFT, same sign as the manual input; |setpoint| <= steering_limit when a limit is configured)
##   measurement  steering_joint.angle(), rad, sampled at the START of each fixed step (continuous hinge angle)
##   PID output   hinge motor target rate, rad/s, clamped to [-max_steering_rate, +max_steering_rate]
##   actuator     the SAME hinge motor the manual steering uses: motor_enabled = true, motor_target_speed = output, motor_max_torque =
##                max_steering_torque (an unchanged torque cap) and the hinge's angle limits still apply. Nothing else is commanded.
## Gains: Kp rad/s per rad (1/s), Ki 1/s^2, Kd rad/s per (rad/s) (dimensionless; on the measurement).
## While STEERING_ANGLE is active the manual STEERING input is ignored (the PID owns the hinge motor); manual throttle and brake are unchanged.
## One PID update per fixed step (apply_forces), none while the world does not step (pause) and none per render frame. An invalid PID update
## (non-finite measurement, invalid gains) releases the motor instead of holding an unintended target. Every mode change (and leaving a mode in
## any way) releases the motor and clears the PID state, so no command of the previous mode survives; the new mode commands the motor at its
## first fixed step. The facility NEVER touches a body: no force, torque, impulse, velocity or pose; the only effect on the machine is through the
## hinge motor row of the existing solver. There is NO target-lean mode, no chassis-lean measurement and no automatic balancing: the machine keeps
## its natural roll response and nothing drives it back toward upright. This is not a rider model, not countersteering behaviour and not self-balancing.
enum Mode { DISABLED, MANUAL, STEERING_ANGLE }

## Fraction of the one-step stopping torque the brake may use. The two-body reduced inertia is only a prediction (the hinge and suspension
## couple the carrier to the rest of the machine; measured overshoot with the full cap: ~1 % of the initial spin), so the cap leaves a factor 2
## of margin: the relative rotation decays geometrically and never changes sign.
const STOP_FRACTION: float = 0.5

var throttle: float = 0.0
var brake: float = 0.0
var steering: float = 0.0

var spec = null
var chassis = null
var steering_body = null
var fork_slider = null
var swingarm = null
var front_wheel = null
var rear_wheel = null
var steering_joint = null

## M2.5.4.4 steering test facility (see the header). `pid` is a generic PidController; it is only enabled in STEERING_ANGLE mode.
const PidController = preload("res://Simulation/Control/pid_controller.gd")
var pid = PidController.new()
var mode: int = Mode.MANUAL
## Number of PID updates made in apply_forces() (one per fixed step while in STEERING_ANGLE mode).
var pid_step_count: int = 0

## Torque / command applied in the last evaluated step (read-only diagnostics).
var last_drive_torque: float = 0.0
var last_front_brake_torque: float = 0.0
var last_rear_brake_torque: float = 0.0

## Diagnostics for observers (M2.5.4.2): the input values apply_forces() consumed in its last evaluation and how many evaluations have
## happened. Written only by apply_forces(); nothing reads them back into the physics.
var apply_count: int = 0
var last_applied_throttle: float = 0.0
var last_applied_brake: float = 0.0
var last_applied_steering: float = 0.0

## M2.5.4.5 steering-state diagnostics for observers, same contract as the last_applied_* inputs above: written ONLY at the end of apply_forces()
## (the mode that step consumed, the hinge motor command it left in the joint, and, only in STEERING_ANGLE, the PID update it made), never read
## back into the physics, and not changed by anything that happens after apply_forces() (a later set_mode(), set_pid_*() or a direct write to the
## joint). The PID snapshot is meaningful only when last_applied_mode == Mode.STEERING_ANGLE; in the other modes it is left as it was.
## Units: rad (setpoint, measurement, error), rad/s (output, unsaturated output, motor target speed), N m (motor torque cap).
var last_applied_mode: int = Mode.MANUAL
var last_applied_motor_enabled: bool = false
var last_applied_motor_target_speed: float = 0.0
var last_applied_motor_max_torque: float = 0.0
var last_applied_pid_setpoint: float = 0.0
var last_applied_pid_measurement: float = 0.0
var last_applied_pid_error: float = 0.0
var last_applied_pid_output: float = 0.0
var last_applied_pid_unsaturated_output: float = 0.0
var last_applied_pid_saturation: int = 0
var last_applied_pid_valid: bool = false

## Emitted by set_mode() after an ACTUAL change of the mode (never for a repeated selection and never for a refused one). Connected only by
## observers (the telemetry probe); nothing in the physics depends on it.
signal mode_changed(previous_mode: int, new_mode: int)


## Builds the controls for an assembly (a MotorcycleAssembly) and a control spec. Returns null (with an error) for invalid input.
static func create(assembly, p_spec):
	if assembly == null or p_spec == null:
		push_error("MotorcycleControls.create: assembly and spec must not be null.")
		return null
	var errors: PackedStringArray = p_spec.validate()
	if not errors.is_empty():
		push_error("MotorcycleControls.create: %s" % "; ".join(errors))
		return null
	var controls = (load("res://Simulation/Motorcycle/motorcycle_controls.gd")).new()
	controls.spec = p_spec.duplicate_spec()
	controls.chassis = assembly.chassis
	controls.steering_body = assembly.steering
	controls.fork_slider = assembly.fork_slider
	controls.swingarm = assembly.swingarm
	controls.front_wheel = assembly.front_wheel
	controls.rear_wheel = assembly.rear_wheel
	controls.steering_joint = assembly.steering_joint
	controls._configure_pid()
	return controls


func involved_bodies() -> Array:
	return [chassis, steering_body, fork_slider, swingarm, front_wheel, rear_wheel]


## Validated assignment of all three inputs; false (nothing changed) when any value is not finite or out of range.
func set_inputs(p_throttle: float, p_brake: float, p_steering: float) -> bool:
	if not input_errors(p_throttle, p_brake, p_steering).is_empty():
		return false
	throttle = p_throttle
	brake = p_brake
	steering = p_steering
	return true


static func input_errors(p_throttle: float, p_brake: float, p_steering: float) -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	if not (is_finite(p_throttle) and p_throttle >= 0.0 and p_throttle <= 1.0):
		errors.append("throttle must be finite and in [0, 1] (got %s)" % p_throttle)
	if not (is_finite(p_brake) and p_brake >= 0.0 and p_brake <= 1.0):
		errors.append("brake must be finite and in [0, 1] (got %s)" % p_brake)
	if not (is_finite(p_steering) and p_steering >= -1.0 and p_steering <= 1.0):
		errors.append("steering must be finite and in [-1, 1] (got %s)" % p_steering)
	return errors


func validate() -> PackedStringArray:
	var errors: PackedStringArray = input_errors(throttle, brake, steering)
	if spec == null:
		errors.append("controls: spec is null")
	else:
		errors.append_array(spec.validate())
	if mode == Mode.STEERING_ANGLE:
		errors.append_array(pid.validate())
	return errors


## Zero inputs (the neutral command).
func release_inputs() -> void:
	throttle = 0.0
	brake = 0.0
	steering = 0.0


## Disables the steering motor again (target 0, torque 0, motor off). The steering then moves freely under the physics.
func release_motor() -> void:
	if steering_joint != null:
		steering_joint.motor_enabled = false
		steering_joint.motor_target_speed = 0.0
		steering_joint.motor_max_torque = 0.0


## Default PID configuration. Steering angle: output limits = the spec's steering rate, Kp 8 1/s, Ki 0, Kd 0, setpoint 0 rad.
func _configure_pid() -> void:
	pid.set_output_limits(-spec.max_steering_rate, spec.max_steering_rate)
	pid.set_gains(8.0, 0.0, 0.0)
	pid.set_setpoint(0.0)
	pid.set_enabled(false)


func is_pid_active() -> bool:
	return mode == Mode.STEERING_ANGLE


## Selects the mode. Every actual change clears the PID state, switches the PID off (STEERING_ANGLE switches it on) and releases the steering
## motor, so no command or held target of the previous mode survives; the new mode commands the motor at the next fixed step. Returns false
## (nothing changed) for an unknown mode. Selecting the current mode changes nothing.
func set_mode(p_mode: int) -> bool:
	if p_mode != Mode.DISABLED and p_mode != Mode.MANUAL and p_mode != Mode.STEERING_ANGLE:
		return false
	if p_mode == mode:
		return true
	var previous_mode: int = mode
	mode = p_mode
	pid.set_enabled(false)
	pid.reset()
	release_motor()
	if mode == Mode.STEERING_ANGLE:
		pid.set_output_limits(-spec.max_steering_rate, spec.max_steering_rate)
		pid.set_enabled(true)
	mode_changed.emit(previous_mode, mode)
	return true


## Validated setpoint (rad): finite and inside the configured steering limit (never clamped); false (nothing changed) otherwise.
func set_pid_setpoint(p_setpoint: float) -> bool:
	if not is_finite(p_setpoint) or (spec.steering_limit > 0.0 and absf(p_setpoint) > spec.steering_limit):
		return false
	return pid.set_setpoint(p_setpoint)


## Gains of the steering-angle PID (validated, never clamped; false = nothing changed).
func set_pid_gains(p_kp: float, p_ki: float, p_kd: float) -> bool:
	return pid.set_gains(p_kp, p_ki, p_kd)


## Clears the PID state (integral, derivative memory, diagnostics); the mode and the configuration stay. In STEERING_ANGLE the motor command
## that was computed from the cleared state is released too (the next fixed step commands it again from a clean state); in the other modes
## the motor is not owned by the PID and is left alone.
func reset_pid() -> void:
	pid.reset()
	if mode == Mode.STEERING_ANGLE:
		release_motor()


## Rolls back the PID update of a step the world aborted (SimForceProvider.step_aborted).
func step_aborted() -> void:
	pid.rollback()


func apply_forces(dt: float, _config) -> void:
	apply_count += 1
	last_applied_throttle = throttle
	last_applied_brake = brake
	last_applied_steering = steering
	last_drive_torque = 0.0
	last_front_brake_torque = 0.0
	last_rear_brake_torque = 0.0
	# Drive: axle torque on the rear wheel, reaction on the swingarm.
	var axle: Vector3 = rear_wheel.orientation * Vector3.RIGHT
	last_drive_torque = throttle * spec.max_drive_torque
	if last_drive_torque > 0.0:
		rear_wheel.apply_torque(-axle * last_drive_torque)
		swingarm.apply_torque(axle * last_drive_torque)
	# Brakes (both wheels).
	last_front_brake_torque = _apply_brake(front_wheel, fork_slider, brake * spec.max_front_brake_torque, dt)
	last_rear_brake_torque = _apply_brake(rear_wheel, swingarm, brake * spec.max_rear_brake_torque, dt)
	# Steering: the hinge motor is the only steering actuator in every mode (fixed-step cadence: set here once per step).
	match mode:
		Mode.DISABLED:
			release_motor()  # nobody commands the steering actuator: a free hinge
		Mode.MANUAL:
			if steering != 0.0:
				steering_joint.motor_enabled = true
				steering_joint.motor_target_speed = steering * spec.max_steering_rate
				steering_joint.motor_max_torque = spec.max_steering_torque
			else:
				release_motor()  # neutral input: a free hinge, not a zero-target servo
		Mode.STEERING_ANGLE:
			# Closed loop (M2.5.4.4): measure, update the PID with the FIXED dt, command the existing hinge motor. One update per fixed step.
			pid.checkpoint()
			pid.update(steering_joint.angle(), dt)
			pid_step_count += 1
			if pid.valid_last:
				steering_joint.motor_enabled = true
				steering_joint.motor_target_speed = pid.output
				steering_joint.motor_max_torque = spec.max_steering_torque
			else:
				release_motor()  # invalid measurement or configuration: never hold an unintended target
	_snapshot_applied_steering()


## Copies what this step consumed (mode, hinge motor command, PID update) into the last_applied_* diagnostics. Reads the joint and the PID, writes
## only those diagnostics.
func _snapshot_applied_steering() -> void:
	last_applied_mode = mode
	last_applied_motor_enabled = steering_joint.motor_enabled
	last_applied_motor_target_speed = steering_joint.motor_target_speed
	last_applied_motor_max_torque = steering_joint.motor_max_torque
	if mode == Mode.STEERING_ANGLE:
		last_applied_pid_setpoint = pid.setpoint
		last_applied_pid_measurement = pid.measurement
		last_applied_pid_error = pid.error
		last_applied_pid_output = pid.output
		last_applied_pid_unsaturated_output = pid.unsaturated_output
		last_applied_pid_saturation = pid.saturation
		last_applied_pid_valid = pid.valid_last


## Applies the opposing brake torque (see header); returns its magnitude.
func _apply_brake(wheel, carrier, commanded: float, dt: float) -> float:
	if commanded <= 0.0 or dt <= 0.0:
		return 0.0
	var u: Vector3 = wheel.orientation * Vector3.RIGHT
	var rate: float = (wheel.angular_velocity - carrier.angular_velocity).dot(u)
	if rate == 0.0 or not is_finite(rate):
		return 0.0
	var i_wheel: float = u.dot(wheel.inertia_world * u)
	var i_carrier: float = u.dot(carrier.inertia_world * u)
	var i_reduced: float = 1.0 / (1.0 / i_wheel + 1.0 / i_carrier)
	var magnitude: float = minf(commanded, STOP_FRACTION * i_reduced * absf(rate) / dt)
	var direction: float = -signf(rate)
	wheel.apply_torque(u * direction * magnitude)
	carrier.apply_torque(-u * direction * magnitude)
	return magnitude
