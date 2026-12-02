extends "res://Simulation/Core/sim_force_provider.gd"
## Basic direct controls of the motorcycle (M2.5.2): normalized throttle, brake and steering inputs turned into physics every FIXED
## step. A direct input-to-physics interface, NOT a powertrain, engine, brake system or rider (the manual path has no controller, no countersteering, no
## balancing; the optional TEMPORARY steering-angle PID test mode of M2.5.4.4 is described further below and is off by default). It is a generic SimForceProvider: the world calls apply_forces() once per fixed step (never once per render frame), it only
## uses the bodies' torque API and the existing steering hinge motor, it never writes poses or velocities, and the physics code never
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

## ---- Test controller modes (M2.5.4.4 / M2.5.4.5): TEMPORARY interactive PID experiments, NOT the rider-control architecture ----
## mode DISABLED: no PID command exists; the manual path above is the only steering authority (the PIDs are off and their state is cleared).
##                (The former MANUAL mode was identical to DISABLED and has been removed.)
## mode STEERING_ANGLE: closed loop on the existing steering hinge motor and nothing else.
##   setpoint     steering-hinge angle, rad (+ = steer LEFT, same sign as the manual input; |setpoint| <= steering_limit when a limit is configured)
##   measurement  steering_joint.angle(), rad, sampled at the START of each fixed step (continuous hinge angle)
##   PID output   hinge motor target rate, rad/s, clamped to [-max_steering_rate, +max_steering_rate]
##   actuator     the SAME hinge motor the manual steering uses: motor_enabled = true, motor_target_speed = output, motor_max_torque =
##                max_steering_torque (an unchanged torque cap) and the hinge's angle limits still apply. Nothing else is commanded.
## mode TARGET_LEAN (M2.5.4.5): the keys A/D (manual steering input s in [-1, 1], +1 = LEFT) select a TARGET LEAN ANGLE and a PID steers the
##   front end by TORQUE on the existing steering hinge to reach it. The turn is made by countersteering; nothing balances the chassis from outside.
##   lean         roll angle of the chassis about its own heading, rad, + = leaning LEFT: lean = atan2(up . left_h, up . Y) with up = R_chassis Y and
##                left_h = Y x h, h the horizontal projection of the chassis forward axis (-Z). Pitch does not enter. Sampled at the START of the step.
##   target       s * lean_max_angle, approached with a rate limit lean_rate (rad/s) per fixed step (a slew of the SETPOINT only: no filter on any
##                force). Released keys (s = 0) command target lean 0, i.e. wings level.
##   PID          lean_pid: error e = target - lean, output u in N m, limited to +-lean_torque_limit (<= max_steering_torque). u > 0 asks for MORE
##                left lean.
##   actuator     steering torque  tau = -u  (positive tau = steer LEFT) applied as an equal and opposite pair about the hinge axis a:
##                +tau a on the steering assembly and -tau a on the chassis (the same internal-pair pattern as the drive torque; zero net external
##                torque, zero force). The velocity motor is OFF (released) and the hinge's angle limits still apply (they are solver rows).
##                The minus sign IS the countersteer: wanting more left lean pushes the front end to the RIGHT, which makes the machine fall into
##                the left turn; leaning further than the target steers INTO the lean, which is also what keeps the machine up. Both effects come from
##                the one law and the physics (gyroscopic and caster / trail torques and the tyre lateral force), nothing else.
##   NOT done      no force, torque, impulse, velocity or pose is ever written on the chassis other than the hinge reaction -tau a; no lean clamp, no
##                virtual wheels, no roll lock. At low speed the steering cannot stabilize the machine (physics, documented limitation).
## One PID update per fixed step (apply_forces), none while the world does not step (pause) and none per render frame. An invalid PID update
## (non-finite measurement, invalid gains) applies ZERO torque (and releases the motor in STEERING_ANGLE). Leaving a mode releases the motor and
## clears the PID states. While a PID mode is active the manual STEERING input is not a hinge command (angle mode ignores it; lean mode reads it
## as the target lean); manual throttle and brake are unchanged.
enum Mode { DISABLED, STEERING_ANGLE, TARGET_LEAN }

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

## M2.5.4.4 test controller (see the header). `pid` is a generic PidController; it is only enabled in STEERING_ANGLE mode.
const PidController = preload("res://Simulation/Control/pid_controller.gd")
var pid = PidController.new()
var mode: int = Mode.DISABLED

## M2.5.4.5 target-lean mode. `lean_pid` is a second generic PidController (units: E = rad of lean, U = N m of steering torque).
var lean_pid = PidController.new()
const DEFAULT_LEAN_MAX_ANGLE: float = 0.35  # rad (~20 deg)
const DEFAULT_LEAN_RATE: float = 0.6  # rad/s of setpoint slew
var lean_max_angle: float = DEFAULT_LEAN_MAX_ANGLE
var lean_rate: float = DEFAULT_LEAN_RATE
var lean_torque_limit: float = 0.0  # N m, set from the spec in _configure_pid()
var lean_target: float = 0.0  # slewed target lean, rad (diagnostic + state)
var lean_measured: float = 0.0
var last_steering_torque: float = 0.0  # N m applied about the hinge in the last step (+ = steer left)
var _cp_lean_target: float = 0.0
## Number of PID updates made in apply_forces() (one per fixed step while in a PID mode).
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
	elif mode == Mode.TARGET_LEAN:
		errors.append_array(lean_pid.validate())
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


## Default PID configuration. Steering angle: output limits = the spec's steering rate, Kp 8 1/s, Ki 0, Kd 0, setpoint 0 rad. Target lean:
## torque limit = the spec's steering torque cap, Kp 120 N m/rad, Ki 40 N m/(rad s), Kd 15 N m s/rad.
func _configure_pid() -> void:
	pid.set_output_limits(-spec.max_steering_rate, spec.max_steering_rate)
	pid.set_gains(8.0, 0.0, 0.0)
	pid.set_setpoint(0.0)
	pid.set_enabled(false)
	lean_torque_limit = spec.max_steering_torque
	lean_pid.set_output_limits(-lean_torque_limit, lean_torque_limit)
	lean_pid.set_gains(120.0, 40.0, 15.0)
	lean_pid.set_setpoint(0.0)
	lean_pid.set_enabled(false)


## Lean angle of a chassis body (see the header): rad, + = leaning LEFT, 0 when upright, independent of pitch and heading.
static func lean_angle_of(body) -> float:
	var up: Vector3 = body.orientation * Vector3.UP
	var fwd: Vector3 = body.orientation * Vector3.FORWARD
	var h: Vector3 = fwd - Vector3.UP * fwd.dot(Vector3.UP)
	if h.length_squared() < 1.0e-12:
		return 0.0  # chassis pointing straight up / down: heading undefined
	h = h.normalized()
	var left_h: Vector3 = Vector3.UP.cross(h)
	return atan2(up.dot(left_h), up.dot(Vector3.UP))


func is_pid_active() -> bool:
	return mode == Mode.STEERING_ANGLE or mode == Mode.TARGET_LEAN


func is_lean_active() -> bool:
	return mode == Mode.TARGET_LEAN


## The PID the panel and the setpoint / gain setters address in the current mode (the angle PID when no PID mode is selected).
func active_pid():
	return lean_pid if mode == Mode.TARGET_LEAN else pid


## Selects the mode. Every change clears the PID states; leaving a PID mode releases the steering motor (no held target) and the torque is simply
## not applied any more. Returns false (nothing changed) for an unknown mode. Selecting the current mode changes nothing.
func set_mode(p_mode: int) -> bool:
	if p_mode != Mode.DISABLED and p_mode != Mode.STEERING_ANGLE and p_mode != Mode.TARGET_LEAN:
		return false
	if p_mode == mode:
		return true
	var was_pid: bool = is_pid_active()
	mode = p_mode
	pid.set_enabled(false)
	pid.reset()
	lean_pid.set_enabled(false)
	lean_pid.reset()
	lean_target = 0.0
	lean_measured = 0.0
	last_steering_torque = 0.0
	if was_pid:
		release_motor()
	if mode == Mode.STEERING_ANGLE:
		pid.set_output_limits(-spec.max_steering_rate, spec.max_steering_rate)
		pid.set_enabled(true)
	elif mode == Mode.TARGET_LEAN:
		lean_pid.set_output_limits(-lean_torque_limit, lean_torque_limit)
		lean_pid.set_enabled(true)
	return true


## Validated setpoint (rad): finite and inside the configured steering limit (never clamped); false (nothing changed) otherwise.
func set_pid_setpoint(p_setpoint: float) -> bool:
	if not is_finite(p_setpoint) or (spec.steering_limit > 0.0 and absf(p_setpoint) > spec.steering_limit):
		return false
	return pid.set_setpoint(p_setpoint)


## Gains of the ACTIVE PID (angle PID unless TARGET_LEAN is selected).
func set_pid_gains(p_kp: float, p_ki: float, p_kd: float) -> bool:
	return active_pid().set_gains(p_kp, p_ki, p_kd)


## Target-lean parameters (validated, never clamped; false = nothing changed): maximum lean at full A/D input (0 < angle <= 1.2 rad), setpoint
## slew rate (rad/s, > 0) and the torque limit (N m, 0 < limit <= the spec's max_steering_torque).
func set_lean_max_angle(p_angle: float) -> bool:
	if not (is_finite(p_angle) and p_angle > 0.0 and p_angle <= 1.2):
		return false
	lean_max_angle = p_angle
	return true


func set_lean_rate(p_rate: float) -> bool:
	if not (is_finite(p_rate) and p_rate > 0.0):
		return false
	lean_rate = p_rate
	return true


func set_lean_torque_limit(p_limit: float) -> bool:
	if not (is_finite(p_limit) and p_limit > 0.0 and p_limit <= spec.max_steering_torque):
		return false
	if not lean_pid.set_output_limits(-p_limit, p_limit):
		return false
	lean_torque_limit = p_limit
	return true


## Clears the PID states (integral, derivative memory, diagnostics, lean target slew); the mode and the configuration stay. Releases nothing.
func reset_pid() -> void:
	pid.reset()
	lean_pid.reset()
	lean_target = 0.0
	lean_measured = 0.0
	last_steering_torque = 0.0


## Rolls back the PID update of a step the world aborted (SimForceProvider.step_aborted).
func step_aborted() -> void:
	pid.rollback()
	if lean_pid.rollback():
		lean_target = _cp_lean_target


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
	# Steering: hinge motor command (fixed-step cadence: set here once per step). Neutral input releases the motor (free hinge).
	last_steering_torque = 0.0
	if mode == Mode.TARGET_LEAN:
		_apply_target_lean(dt)
	elif mode == Mode.STEERING_ANGLE:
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
	elif steering != 0.0:
		steering_joint.motor_enabled = true
		steering_joint.motor_target_speed = steering * spec.max_steering_rate
		steering_joint.motor_max_torque = spec.max_steering_torque
	else:
		release_motor()


## Target-lean step (see header): slew the target, update the PID once with the FIXED dt, apply the countersteering torque pair on the hinge.
func _apply_target_lean(dt: float) -> void:
	release_motor()  # the velocity motor never acts in this mode: the hinge is driven by torque only
	_cp_lean_target = lean_target
	lean_pid.checkpoint()
	var raw: float = steering * lean_max_angle
	var max_step: float = lean_rate * dt
	lean_target += clampf(raw - lean_target, -max_step, max_step)
	lean_pid.set_setpoint(lean_target)
	lean_measured = lean_angle_of(chassis)
	lean_pid.update(lean_measured, dt)
	pid_step_count += 1
	if not lean_pid.valid_last:
		return  # invalid measurement or configuration: no torque
	var tau: float = -lean_pid.output  # countersteer: more left lean wanted -> steer RIGHT
	var axis: Vector3 = chassis.orientation * steering_joint.local_axis_a
	steering_body.apply_torque(axis * tau)
	chassis.apply_torque(-axis * tau)
	last_steering_torque = tau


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
