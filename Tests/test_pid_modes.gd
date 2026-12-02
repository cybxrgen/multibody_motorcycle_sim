extends "res://Tests/sim_test_case.gd"
## M2.5.4.4 steering operating modes of the motorcycle (`MotorcycleControls.Mode`: Disabled, Manual, Steering angle), the physical-actuator
## boundary, the fixed-step lifecycle and the scene's interactive controls (F3 panel). The facility is a TEMPORARY steering test: these tests
## also pin what it must NOT do (no chassis or steering-body force or torque, no impulse, velocity or pose written, no target-lean or other
## stabilization, no change of limits or physical parameters). Every mode acts only through the existing steering hinge motor.

const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const Scene = preload("res://Scenes/motorcycle_test.gd")

const DT: float = 1.0 / 120.0


## Assembly without ground and tyres in zero gravity: only the controls act (free-space fixture).
func free_space():
	var c = MotorcyclePrototype.config_with_collision()
	c.ground = null
	c.front_tire = null
	c.rear_tire = null
	var world = SimWorld.new()
	world.config.gravity = Vector3.ZERO
	return MotorcycleBuilder.build(c, world)


func pid_on(a, setpoint: float = 0.2, kp: float = 8.0, ki: float = 0.0, kd: float = 0.0) -> void:
	a.controls.set_pid_gains(kp, ki, kd)
	check(a.controls.set_pid_setpoint(setpoint), "setpoint %s accepted" % setpoint)
	check(a.controls.set_mode(a.controls.Mode.STEERING_ANGLE), "mode selected")


func fingerprint(world) -> PackedByteArray:
	var out: PackedByteArray = PackedByteArray()
	for b in world.bodies:
		out.append_array(var_to_bytes([b.position, b.orientation, b.linear_velocity, b.angular_velocity]))
	return out


func clear_all(world) -> void:
	for body in world.bodies:
		body.clear_accumulators()


# ---------------------------------------------------------------- modes

func test_default_mode_is_manual_and_the_three_modes_are_distinct() -> void:
	var a = free_space()
	var c = a.controls
	check(c.mode == c.Mode.MANUAL and not c.pid.enabled and not c.is_pid_active(), "a new machine is in MANUAL with the PID off (the M2.5.2 steering behaviour)")
	check(c.Mode.size() == 3 and c.Mode.has("DISABLED") and c.Mode.has("MANUAL") and c.Mode.has("STEERING_ANGLE"), "exactly three modes: DISABLED, MANUAL, STEERING_ANGLE")
	check(c.Mode.DISABLED != c.Mode.MANUAL and c.Mode.MANUAL != c.Mode.STEERING_ANGLE and c.Mode.DISABLED != c.Mode.STEERING_ANGLE, "three distinct values")
	for m in [c.Mode.DISABLED, c.Mode.MANUAL, c.Mode.STEERING_ANGLE, c.Mode.MANUAL]:
		check(c.set_mode(m) and c.mode == m, "mode %d is selectable and reported as such" % m)
	var before: int = c.mode
	check(not c.set_mode(3) and not c.set_mode(7) and not c.set_mode(-1) and c.mode == before, "an unknown mode (including the index of the removed Target lean) is refused, nothing changes")


func test_disabled_issues_no_steering_command_and_manual_drives_the_hinge_motor() -> void:
	var a = free_space()
	var c = a.controls
	var j = a.steering_joint
	var rate: float = c.spec.max_steering_rate
	# MANUAL: the keys' input is the hinge motor command (the M2.5.2 path).
	c.set_mode(c.Mode.MANUAL)
	c.set_inputs(0.0, 0.0, 0.5)
	c.apply_forces(DT, a.world.config)
	check(j.motor_enabled and absf(j.motor_target_speed - 0.5 * rate) < 1.0e-12 and j.motor_max_torque == c.spec.max_steering_torque, "MANUAL: steering 0.5 commands target rate 0.5 * max rate with the unchanged torque cap")
	c.set_inputs(0.0, 0.0, -1.0)
	c.apply_forces(DT, a.world.config)
	check(j.motor_enabled and absf(j.motor_target_speed + rate) < 1.0e-12, "MANUAL: steering -1 commands -max rate")
	c.set_inputs(0.0, 0.0, 0.0)
	c.apply_forces(DT, a.world.config)
	check(not j.motor_enabled and j.motor_target_speed == 0.0 and j.motor_max_torque == 0.0, "MANUAL: neutral input releases the motor (no zero-target servo)")
	check(c.pid.update_count == 0 and c.pid_step_count == 0 and not c.pid.enabled, "MANUAL: the PID is idle")
	# DISABLED: the same inputs command nothing, a motor command that was active is released, and the PID is idle.
	c.set_inputs(0.0, 0.0, 1.0)
	c.set_mode(c.Mode.MANUAL)
	c.apply_forces(DT, a.world.config)
	check(j.motor_enabled, "a manual command is active before disabling")
	check(c.set_mode(c.Mode.DISABLED), "DISABLED selected")
	check(not j.motor_enabled and j.motor_target_speed == 0.0 and j.motor_max_torque == 0.0, "selecting DISABLED releases the motor at once")
	for s in [0.0, 0.5, 1.0, -1.0]:
		c.set_inputs(0.0, 0.0, s)
		c.apply_forces(DT, a.world.config)
		check(not j.motor_enabled and j.motor_target_speed == 0.0 and j.motor_max_torque == 0.0, "DISABLED: steering input %s issues no steering command (motor released)" % s)
	check(c.pid.update_count == 0 and c.pid_step_count == 0 and c.pid.output == 0.0 and not c.pid.enabled, "DISABLED: the PID never updates")


func test_disabled_and_manual_differ_in_physical_behaviour_and_manual_equals_the_default() -> void:
	var dis = free_space()
	var man = free_space()
	var base = free_space()  # never had a mode selected: the default must be the manual path
	dis.controls.set_mode(dis.controls.Mode.DISABLED)
	man.controls.set_mode(man.controls.Mode.MANUAL)
	for k in 60:
		var s: float = 0.0 if k < 20 else (0.5 if k < 40 else -1.0)
		for m in [dis, man, base]:
			m.controls.set_inputs(0.4, 0.2, s)
			m.world.step()
	check(fingerprint(man.world) == fingerprint(base.world), "MANUAL is bit-identical to the default machine over 60 steps of throttle, brake and steering")
	check(fingerprint(dis.world) != fingerprint(man.world), "DISABLED differs physically from MANUAL for the same steering input (the hinge is free, not driven)")
	check(absf(dis.steering_joint.angle()) < absf(man.steering_joint.angle()), "the driven hinge moved farther than the free one (%s vs %s rad)" % [man.steering_joint.angle(), dis.steering_joint.angle()])
	# Throttle and brake are not steering: DISABLED does not remove them.
	var th = free_space()
	th.controls.set_mode(th.controls.Mode.DISABLED)
	th.controls.set_inputs(1.0, 0.0, 0.0)
	th.controls.apply_forces(DT, th.world.config)
	check(th.controls.last_drive_torque == th.controls.spec.max_drive_torque, "DISABLED leaves the throttle path alone (only steering is switched off)")


func test_pid_mode_commands_only_the_steering_hinge_motor() -> void:
	var a = free_space()
	pid_on(a, 0.25, 2.0)
	var twin = free_space()  # same manual throttle / brake, no PID
	for m in [a, twin]:
		m.controls.set_inputs(0.5, 0.3, 0.0)
		clear_all(m.world)
	a.controls.apply_forces(DT, a.world.config)
	twin.controls.apply_forces(DT, twin.world.config)
	for k in a.world.bodies.size():
		check(a.world.bodies[k].force_accumulator == twin.world.bodies[k].force_accumulator and a.world.bodies[k].torque_accumulator == twin.world.bodies[k].torque_accumulator,
			"%s: body force and torque identical to the machine without PID (the PID adds none)" % a.world.bodies[k].body_name)
	var j = a.steering_joint
	var expected: float = 2.0 * (0.25 - j.angle())  # 0.5 rad/s, inside the +-1 rad/s limit
	check(j.motor_enabled and absf(j.motor_target_speed - expected) < 1.0e-12, "the motor target rate is the PID output Kp (setpoint - angle) = %s (got %s)" % [expected, j.motor_target_speed])
	check(j.motor_max_torque == a.controls.spec.max_steering_torque, "the torque cap is the unchanged spec cap")
	# Manual steering input is ignored while the PID owns the hinge.
	a.controls.set_inputs(0.0, 0.0, -1.0)
	a.controls.apply_forces(DT, a.world.config)
	check(j.motor_target_speed > 0.0, "manual steering -1 does not override the PID command (target %s)" % j.motor_target_speed)


func test_output_is_bounded_by_the_steering_rate_and_the_torque_cap_is_never_exceeded() -> void:
	var a = free_space()
	pid_on(a, 0.4, 1.0e4, 50.0, 0.0)
	var rate: float = a.controls.spec.max_steering_rate
	var cap: float = a.controls.spec.max_steering_torque
	for k in 120:
		a.world.step()
		check(absf(a.steering_joint.motor_target_speed) <= rate + 1.0e-12, "step %d: target rate %s within +-%s" % [k, a.steering_joint.motor_target_speed, rate])
		if absf(a.steering_joint.motor_impulse()) > cap * DT * (1.0 + 1.0e-6) + 1.0e-9:
			check(false, "step %d: motor impulse %s above cap * dt = %s" % [k, a.steering_joint.motor_impulse(), cap * DT])
			break
	check(a.controls.pid.saturation != 0 or absf(a.steering_joint.motor_target_speed) <= rate, "saturation is reported while limited")
	check(a.controls.pid.output_max == rate and a.controls.pid.output_min == -rate, "PID output limits equal the spec's steering rate")


func test_setpoint_validation_and_units() -> void:
	var a = free_space()
	var limit: float = a.controls.spec.steering_limit
	check(a.controls.set_pid_setpoint(0.1) and a.controls.pid.setpoint == 0.1, "valid setpoint (rad)")
	check(not a.controls.set_pid_setpoint(limit + 0.01) and not a.controls.set_pid_setpoint(-limit - 0.01) and a.controls.pid.setpoint == 0.1, "a setpoint beyond the steering limit is refused, never clamped")
	check(not a.controls.set_pid_setpoint(NAN) and not a.controls.set_pid_setpoint(INF) and a.controls.pid.setpoint == 0.1, "non-finite refused")
	check(a.controls.set_pid_setpoint(limit) and a.controls.set_pid_setpoint(-limit), "the limit itself is valid")


# ---------------------------------------------------------------- mode switching

func test_switching_modes_clears_state_and_releases_the_motor() -> void:
	var a = free_space()
	pid_on(a, 0.3, 8.0, 4.0, 0.2)
	for k in 30:
		a.world.step()
	check(a.controls.pid.integral > 0.0 and a.controls.pid.update_count == 30 and a.steering_joint.motor_enabled, "state accumulated, motor commanded")
	for target in [a.controls.Mode.MANUAL, a.controls.Mode.DISABLED]:
		pid_on(a, 0.3, 8.0, 4.0, 0.2) if a.controls.mode != a.controls.Mode.STEERING_ANGLE else null
		for k in 10:
			a.world.step()
		check(a.controls.set_mode(target), "switch")
		var j = a.steering_joint
		check(not j.motor_enabled and j.motor_target_speed == 0.0 and j.motor_max_torque == 0.0, "leaving the PID mode releases the motor at once (no held target), mode %d" % target)
		check(a.controls.pid.integral == 0.0 and a.controls.pid.update_count == 0 and not a.controls.pid.has_previous_measurement() and not a.controls.pid.enabled, "PID state cleared and disabled, mode %d" % target)
	# Re-entering starts clean: no stale integral, no derivative kick although the hinge has moved.
	check(absf(a.steering_joint.angle()) > 0.05, "the hinge moved during the PID run (%s rad)" % a.steering_joint.angle())
	pid_on(a, 0.0, 1.0, 4.0, 3.0)  # Kp 1 keeps the output unsaturated, so the conditional integration does not skip the sample
	var angle_at_step_start: float = a.steering_joint.angle()
	a.world.step()
	check(a.controls.pid.d_term == 0.0 and a.controls.pid.update_count == 1, "first update after entering the mode: no derivative kick")
	check(absf(a.controls.pid.integral - (0.0 - angle_at_step_start) * DT) < 1.0e-9, "the integral holds exactly one step (measured at the start of the step), not the old run's")


func test_returning_to_manual_restores_manual_authority() -> void:
	var a = free_space()
	pid_on(a, 0.2)
	a.world.step()
	a.controls.set_mode(a.controls.Mode.MANUAL)
	a.controls.set_inputs(0.0, 0.0, 0.5)
	a.world.step()
	var j = a.steering_joint
	check(j.motor_enabled and absf(j.motor_target_speed - 0.5 * a.controls.spec.max_steering_rate) < 1.0e-12, "manual steering 0.5 drives the motor again (%s)" % j.motor_target_speed)
	a.controls.set_inputs(0.0, 0.0, 0.0)
	a.world.step()
	check(not j.motor_enabled and j.motor_max_torque == 0.0, "neutral manual input releases the motor (M2.5.4.1 semantics unchanged)")
	check(a.controls.pid.update_count == 0, "no PID update in manual mode")


func test_every_mode_transition_leaves_no_stale_motor_command_and_no_pid_state() -> void:
	var modes: Array = [0, 1, 2]  # DISABLED, MANUAL, STEERING_ANGLE
	for from_mode in modes:
		for to_mode in modes:
			var a = free_space()
			var c = a.controls
			c.set_pid_gains(8.0, 3.0, 0.2)
			c.set_pid_setpoint(0.3)
			c.set_mode(from_mode)
			c.set_inputs(0.0, 0.0, 1.0)
			for k in 12:
				a.world.step()
			c.set_mode(to_mode)
			var j = a.steering_joint
			var label: String = "%d -> %d" % [from_mode, to_mode]
			if from_mode != to_mode:
				check(not j.motor_enabled and j.motor_target_speed == 0.0 and j.motor_max_torque == 0.0, "%s: the motor is released at the transition (no held command)" % label)
				check(c.pid.integral == 0.0 and c.pid.update_count == 0 and not c.pid.has_previous_measurement(), "%s: the PID state is cleared" % label)
			check(c.pid.enabled == (to_mode == 2) and c.is_pid_active() == (to_mode == 2), "%s: the PID is enabled only in STEERING_ANGLE" % label)
			a.world.step()
			var expect_motor: bool = to_mode == 2 or to_mode == 1  # manual input 1.0 is still set
			check(j.motor_enabled == expect_motor, "%s: one step later the motor state belongs to the new mode only (enabled %s)" % [label, j.motor_enabled])
			if to_mode == 1:
				check(absf(j.motor_target_speed - c.spec.max_steering_rate) < 1.0e-12, "%s: manual target rate" % label)
			if to_mode == 2:
				check(c.pid.update_count >= 1 and absf(j.motor_target_speed - c.pid.output) < 1.0e-12, "%s: the motor target is the PID output" % label)
				if from_mode != to_mode:
					check(c.pid.update_count == 1, "%s: exactly one update since entering the mode" % label)


func test_pid_reset_releases_the_motor_and_the_next_step_commands_from_a_clean_state() -> void:
	var a = free_space()
	pid_on(a, 0.3, 8.0, 4.0, 0.2)
	for k in 20:
		a.world.step()
	var c = a.controls
	check(c.pid.integral != 0.0 and a.steering_joint.motor_enabled, "state accumulated and the motor commanded")
	c.reset_pid()
	check(c.mode == c.Mode.STEERING_ANGLE and c.pid.enabled and c.pid.integral == 0.0 and c.pid.update_count == 0, "reset clears the state, the mode and the gains stay")
	check(not a.steering_joint.motor_enabled and a.steering_joint.motor_target_speed == 0.0 and a.steering_joint.motor_max_torque == 0.0, "reset leaves no stale motor command")
	a.world.step()
	check(a.steering_joint.motor_enabled and c.pid.update_count == 1 and c.pid.d_term == 0.0, "the next step commands again, from a clean state (no derivative kick)")
	# In the other modes the reset does not touch a manual command.
	c.set_mode(c.Mode.MANUAL)
	c.set_inputs(0.0, 0.0, 1.0)
	a.world.step()
	c.reset_pid()
	check(a.steering_joint.motor_enabled, "reset_pid() in MANUAL does not release the manual command")


func test_toggle_to_disabled_never_leaves_a_motor_holding_a_target() -> void:
	var a = free_space()
	pid_on(a, 0.4)
	for k in 5:
		a.world.step()
	a.controls.set_mode(a.controls.Mode.DISABLED)
	for k in 10:
		a.world.step()
		check(not a.steering_joint.motor_enabled and a.steering_joint.motor_impulse() == 0.0, "step %d after disabling: no motor row active" % k)


func test_invalid_measurement_or_configuration_releases_the_motor() -> void:
	var a = free_space()
	pid_on(a, 0.2)
	a.world.step()
	check(a.steering_joint.motor_enabled, "closed loop commanded")
	a.controls.pid.kp = NAN  # written directly: validate() makes the world refuse to step
	check(not a.controls.validate().is_empty(), "the controls report the invalid PID configuration")
	check(not a.world.step() and a.world.rejected_step_count > 0, "the world refuses to step with an invalid PID configuration")
	a.controls.pid.kp = 8.0
	clear_all(a.world)
	a.controls.pid.setpoint = INF
	a.controls.apply_forces(DT, a.world.config)  # called directly: the controller reports invalid input and the motor is released
	check(not a.controls.pid.valid_last and not a.steering_joint.motor_enabled and a.steering_joint.motor_target_speed == 0.0, "invalid PID input releases the motor instead of holding the last target")


# ---------------------------------------------------------------- closed-loop behaviour (physical)

func test_closed_loop_steering_tracks_the_setpoint_through_the_hinge() -> void:
	for sp in [0.2, -0.3]:
		var a = free_space()
		pid_on(a, sp, 8.0)
		for k in 360:
			a.world.step()
		check(absf(a.steering_joint.angle() - sp) < 2.0e-3, "setpoint %s rad: angle %s after 3 s (error < 2 mrad; first-order lag time constant 1/Kp = 0.125 s)" % [sp, a.steering_joint.angle()])
		check(absf(a.controls.pid.measurement - a.steering_joint.angle()) < 0.02, "the reported measurement is the hinge angle")


func test_hinge_angle_limits_still_hold_against_an_out_of_range_setpoint() -> void:
	var a = free_space()
	var limit: float = a.controls.spec.steering_limit
	pid_on(a, 0.1, 20.0, 5.0)
	a.controls.pid.setpoint = 3.0 * limit  # written directly past the validated setter: the hinge must still stop at its limit
	for k in 360:
		a.world.step()
	check(a.steering_joint.angle() <= limit + 1.0e-3, "the angle limit holds (%s rad <= %s)" % [a.steering_joint.angle(), limit])
	check(a.steering_joint.angle() > limit - 0.02, "the hinge did reach the limit (the command was real)")
	check(a.controls.pid.integral <= a.controls.pid.output_max / 5.0 + 1.0e-9, "the integral stayed bounded while the limit blocked the hinge (anti-windup)")


# ---------------------------------------------------------------- physical boundary

func test_pid_never_actuates_the_chassis_or_any_body_directly() -> void:
	var a = free_space()
	pid_on(a, 0.25, 12.0, 3.0, 0.5)
	for k in 200:
		clear_all(a.world)
		var before: PackedByteArray = fingerprint(a.world)
		a.controls.apply_forces(DT, a.world.config)  # the provider alone (no integration)
		check(fingerprint(a.world) == before, "step %d: apply_forces changed no pose or velocity" % k)
		for body in a.world.bodies:
			if body.force_accumulator != Vector3.ZERO or body.torque_accumulator != Vector3.ZERO:
				check(false, "step %d: %s got a force %s / torque %s from the PID mode" % [k, body.body_name, body.force_accumulator, body.torque_accumulator])
				return
		clear_all(a.world)
		a.world.step()
	check(true, "200 steps: no body ever received a force or torque from the controls (zero throttle and brake), no pose or velocity was written")


func test_pid_closed_loop_adds_no_external_momentum_and_no_chassis_motion_beyond_the_hinge_reaction() -> void:
	var a = free_space()
	pid_on(a, 0.3, 15.0, 2.0, 0.3)
	var p_max: float = 0.0
	for k in 360:
		a.world.step()
		p_max = maxf(p_max, a.world.total_linear_momentum().length())
	# The motor is an internal pair: total linear momentum stays at the float32 noise floor (measured 1.5e-6 kg m/s at rest for this machine).
	check(p_max < 1.0e-3, "total linear momentum stays ~0 (%s kg m/s): an external chassis force would add momentum" % p_max)
	check(absf(a.steering_joint.angle() - 0.3) < 5.0e-3, "and the loop did work (angle %s)" % a.steering_joint.angle())


func test_no_mode_actuates_a_body_directly() -> void:
	# Behavioural: in every mode, with the steering input at full deflection and throttle / brake at zero, the provider writes NO force or torque
	# on ANY body (the steering motor is a solver row, not an accumulator) and no pose or velocity. Manual throttle / brake are separate paths
	# and act only on the wheels and their carriers, never on the chassis or the steering body (checked in the last block).
	for mode in [0, 1, 2]:
		for steer in [1.0, -1.0, 0.0]:
			var a = free_space()
			var c = a.controls
			c.set_pid_setpoint(0.25)
			c.set_mode(mode)
			c.set_inputs(0.0, 0.0, steer)
			for k in 20:
				clear_all(a.world)
				var before: PackedByteArray = fingerprint(a.world)
				c.apply_forces(DT, a.world.config)
				check(fingerprint(a.world) == before, "mode %d steer %s step %d: no pose or velocity written" % [mode, steer, k])
				for body in a.world.bodies:
					if body.force_accumulator != Vector3.ZERO or body.torque_accumulator != Vector3.ZERO:
						check(false, "mode %d steer %s: %s got force %s / torque %s" % [mode, steer, body.body_name, body.force_accumulator, body.torque_accumulator])
						return
				clear_all(a.world)
				a.world.step()
	var a = free_space()
	a.controls.set_inputs(1.0, 1.0, 1.0)
	a.world.step()  # spin the wheels a little so the brake has something to oppose
	clear_all(a.world)
	a.controls.set_inputs(1.0, 1.0, 1.0)
	a.controls.apply_forces(DT, a.world.config)
	check(a.chassis.force_accumulator == Vector3.ZERO and a.chassis.torque_accumulator == Vector3.ZERO and a.steering.force_accumulator == Vector3.ZERO and a.steering.torque_accumulator == Vector3.ZERO,
		"manual throttle and brake never load the chassis or the steering body")
	check(true, "all modes checked")


func test_the_controller_source_has_no_direct_body_actuation() -> void:
	# Structural: the force-provider source contains no force / torque / impulse call on the chassis or the steering body, no force or impulse
	# call at all, and no write of a pose or velocity. (Drive and brake use apply_torque on the WHEELS and their carriers only.)
	var src: String = FileAccess.get_file_as_string("res://Simulation/Motorcycle/motorcycle_controls.gd")
	check(src != "", "the controls source could be read")
	var code: PackedStringArray = PackedStringArray()
	for line in src.split("\n"):
		var l: String = line
		var hash_at: int = l.find("#")
		if l.strip_edges().begins_with("##"):
			continue
		if hash_at >= 0:
			l = l.substr(0, hash_at)
		code.append(l)
	var body: String = "\n".join(code)
	for body_name in ["chassis", "steering_body"]:
		for call in ["apply_torque", "apply_force", "apply_force_at_point", "apply_impulse", "apply_torque_impulse"]:
			check(body.find("%s.%s(" % [body_name, call]) < 0, "no %s.%s(...)" % [body_name, call])
	check(RegEx.create_from_string("\\.apply_(force|force_at_point|impulse|angular_impulse|impulse_at_point)\\(").search(body) == null, "no force or impulse application of any kind (apply_forces() is the provider's own entry point, not a body call)")
	var writes: RegEx = RegEx.create_from_string("\\.(linear_velocity|angular_velocity|orientation|position|force_accumulator|torque_accumulator)\\s*(=|\\+=|-=)[^=]")
	check(writes.search(body) == null, "no pose, velocity or accumulator written by the controller")
	var torque_targets: PackedStringArray = PackedStringArray()
	for m in RegEx.create_from_string("(\\w+)\\.apply_torque\\(").search_all(body):
		torque_targets.append(m.get_string(1))
	torque_targets.sort()
	check(torque_targets == PackedStringArray(["carrier", "rear_wheel", "swingarm", "wheel"]), "apply_torque is only called on the drive / brake wheels and carriers (%s)" % [torque_targets])
	check(body.find("motor_target_speed") >= 0 and body.find("motor_max_torque") >= 0, "the steering actuator is the hinge motor")


func test_no_chassis_lean_feedback_and_releasing_steering_does_not_balance() -> void:
	# A rolled chassis must produce the SAME command as an upright one (there is no lean measurement), in every mode.
	for mode in [0, 1, 2]:
		var results: Array = []
		for roll in [0.0, 0.3, -0.3]:
			var a = free_space()
			var q: Quaternion = Quaternion(Vector3.BACK, roll)  # roll the WHOLE machine rigidly: the hinge angle (relative pose) is unchanged
			for body in a.world.bodies:
				body.position = q * body.position
				body.orientation = q * body.orientation
			a.controls.set_mode(mode)
			a.controls.set_inputs(0.0, 0.0, 0.0)
			clear_all(a.world)
			a.controls.apply_forces(DT, a.world.config)
			var j = a.steering_joint
			var forces: Array = []
			for body in a.world.bodies:
				forces.append([body.force_accumulator, body.torque_accumulator])
			results.append([j.motor_enabled, j.motor_target_speed, j.motor_max_torque, forces])
		for k in [1, 2]:
			check(results[k][0] == results[0][0] and results[k][2] == results[0][2] and absf(results[k][1] - results[0][1]) < 1.0e-5, "mode %d: the motor command is the same for roll 0 and roll index %d (rigid roll: the hinge angle is unchanged)" % [mode, k])
			check(var_to_bytes(results[k][3]) == var_to_bytes(results[0][3]), "mode %d: every body load (all zero) is the same for roll 0 and roll index %d" % [mode, k])
	# Releasing the steering input (Manual): the motor is released, nothing steers back toward upright, and the machine falls as the physics dictates.
	var world = SimWorld.new()
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	check(a.controls.mode == a.controls.Mode.MANUAL, "Manual (default)")
	var tilt: float = 0.0
	var max_target: float = 0.0
	for k in 600:
		a.controls.set_inputs(0.0, 0.0, 1.0 if k < 30 else 0.0)  # a brief steering input, then released
		world.step()
		var up: Vector3 = a.chassis.orientation * Vector3.UP
		tilt = maxf(tilt, acos(clampf(up.y, -1.0, 1.0)))
		if k >= 30:
			max_target = maxf(max_target, absf(a.steering_joint.motor_target_speed))
			if a.steering_joint.motor_enabled or a.controls.pid_step_count != 0:
				check(false, "step %d: something commanded the steering after the input was released" % k)
				break
	check(tilt > 1.2, "after the input is released the chassis falls over (max tilt %s rad > 1.2): no upright-balancing controller exists" % tilt)
	check(max_target == 0.0 and a.controls.pid_step_count == 0 and a.controls.pid.update_count == 0, "no motor target and no PID update after the release")
	# Disabled: the same fall, with no steering command at all.
	var world2 = SimWorld.new()
	var b = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world2)
	b.controls.set_mode(b.controls.Mode.DISABLED)
	var tilt2: float = 0.0
	for k in 600:
		world2.step()
		var up2: Vector3 = b.chassis.orientation * Vector3.UP
		tilt2 = maxf(tilt2, acos(clampf(up2.y, -1.0, 1.0)))
	check(tilt2 > 1.2 and not b.steering_joint.motor_enabled, "Disabled: the machine falls too and the motor stays released (max tilt %s)" % tilt2)


func test_pid_does_not_change_physical_parameters_limits_or_tyre_state() -> void:
	var world = SimWorld.new()
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var cfg = world.config
	var snapshot: Array = [cfg.gravity, cfg.fixed_timestep, cfg.solver_iterations, cfg.baumgarte_factor]
	var masses: Array = []
	var inertias: Array = []
	for b in world.bodies:
		masses.append(b.mass)
		inertias.append(b.local_inertia)
	var j = a.steering_joint
	var limits: Array = [j.limit_enabled, j.lower_limit, j.upper_limit]
	var spec_before: Array = [a.controls.spec.max_steering_torque, a.controls.spec.max_steering_rate, a.controls.spec.steering_limit]
	var patch_before: Array = [var_to_bytes(a.front_tire_patch.surface_friction), var_to_bytes(a.rear_tire_patch.surface_friction), a.front_tire_patch.tire.rolling_radius, a.rear_tire_patch.tire.rolling_radius]
	pid_on(a, 0.15, 8.0, 1.0, 0.1)
	for k in 240:
		world.step()
	check([cfg.gravity, cfg.fixed_timestep, cfg.solver_iterations, cfg.baumgarte_factor] == snapshot, "gravity, timestep, solver iterations and Baumgarte factor untouched")
	var same: bool = true
	for k in world.bodies.size():
		same = same and world.bodies[k].mass == masses[k] and world.bodies[k].local_inertia == inertias[k]
	check(same, "masses and inertias untouched")
	check([j.limit_enabled, j.lower_limit, j.upper_limit] == limits, "hinge limits untouched")
	check([a.controls.spec.max_steering_torque, a.controls.spec.max_steering_rate, a.controls.spec.steering_limit] == spec_before, "actuator limits untouched")
	check([var_to_bytes(a.front_tire_patch.surface_friction), var_to_bytes(a.rear_tire_patch.surface_friction), a.front_tire_patch.tire.rolling_radius, a.rear_tire_patch.tire.rolling_radius] == patch_before, "tyre and contact-patch parameters untouched")


func test_the_motorcycle_stays_free_to_lean_and_fall_under_pid_steering() -> void:
	# The riderless machine with the steering-angle PID at setpoint 0 must topple exactly as the physics dictates: a steering servo is not
	# a balancing controller. Measured: tilt 1.60 rad (manual) and 1.64 rad (PID) at 4 s, ~1.5 rad at rest on its boxes.
	var world = SimWorld.new()
	var a = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	pid_on(a, 0.0, 10.0, 2.0, 0.5)
	var tilt: float = 0.0
	for k in 600:
		world.step()
		var up: Vector3 = a.chassis.orientation * Vector3.UP
		tilt = maxf(tilt, acos(clampf(up.y, -1.0, 1.0)))
	check(tilt > 1.2, "the chassis fell over (max tilt %s rad > 1.2): nothing stabilizes it" % tilt)


# ---------------------------------------------------------------- fixed-step lifecycle

func test_one_pid_update_per_fixed_step_not_per_frame() -> void:
	var a = free_space()
	pid_on(a)
	var steps: int = a.world.advance(0.05)  # 0.05 s at 120 Hz: 6 fixed steps in one rendered frame
	check(steps == 6 and a.controls.pid.update_count == 6 and a.controls.pid_step_count == 6 and a.controls.apply_count == 6, "6 steps in one frame: 6 PID updates (%d steps, %d updates)" % [steps, a.controls.pid.update_count])
	var more: int = a.world.advance(DT * 0.4)  # less than one step: nothing runs
	check(more == 0 and a.controls.pid.update_count == 6, "a frame shorter than a step makes no update")
	check(a.world.advance(0.0) == 0 and a.controls.pid.update_count == 6, "a zero-length frame makes no update")


func test_multi_step_frame_equals_single_step_frames_bit_for_bit() -> void:
	var a = free_space()
	var b = free_space()
	pid_on(a, 0.25, 8.0, 2.0, 0.4)
	pid_on(b, 0.25, 8.0, 2.0, 0.4)
	a.world.advance(DT * 6.0 + 1.0e-9)
	for k in 6:
		b.world.advance(DT + 1.0e-9)
	check(a.controls.pid.update_count == 6 and b.controls.pid.update_count == 6, "6 updates each")
	check(var_to_bytes(a.controls.pid.integral) == var_to_bytes(b.controls.pid.integral) and fingerprint(a.world) == fingerprint(b.world), "PID state and machine state identical however the steps are grouped into frames")


func test_manual_stepping_updates_once_per_actual_step_and_a_refused_step_not_at_all() -> void:
	var a = free_space()
	pid_on(a)
	for k in 3:
		check(a.world.step(), "manual step %d" % k)
	check(a.controls.pid.update_count == 3, "three manual steps, three updates")
	a.world.numerical_fault = "injected"  # preflight refuses: the step does not run
	check(not a.world.step() and a.controls.pid.update_count == 3, "a refused step does not update the PID")


func test_an_aborted_step_leaves_the_pid_state_consistent_with_the_world() -> void:
	var a = free_space()
	var twin = free_space()
	for m in [a, twin]:
		pid_on(m, 0.3, 8.0, 5.0, 0.2)
		for k in 20:
			m.world.step()
	check(fingerprint(a.world) == fingerprint(twin.world), "identical before the fault")
	var count: int = a.controls.pid.update_count
	var integral: float = a.controls.pid.integral
	var saved: Vector3 = a.chassis.linear_velocity
	a.chassis.linear_velocity = Vector3(NAN, 0.0, 0.0)  # the step aborts after velocity integration; the world restores the start-of-step state
	check(not a.world.step(), "the step is aborted by the numerical fault")
	check(a.controls.pid.update_count == count and var_to_bytes(a.controls.pid.integral) == var_to_bytes(integral), "the PID update of the aborted step was rolled back (count %d, integral unchanged)" % a.controls.pid.update_count)
	a.chassis.linear_velocity = saved
	a.world.clear_numerical_fault()
	a.world.step()
	twin.world.step()
	check(a.controls.pid.update_count == twin.controls.pid.update_count and var_to_bytes(a.controls.pid.integral) == var_to_bytes(twin.controls.pid.integral), "after recovery the controller equals a twin that never saw the aborted step")
	# The machine is NOT compared bit for bit: an abort invalidates the solver's warm-start impulses (documented in SimWorld._abort_step), so the
	# first step after recovery is cold-started and differs from the twin's by solver noise. The angle the PID measures is the restored one.
	check(absf(a.steering_joint.angle() - twin.steering_joint.angle()) < 1.0e-4, "the hinge angles agree within solver noise (%s)" % absf(a.steering_joint.angle() - twin.steering_joint.angle()))


func test_force_provider_step_aborted_hook_reaches_every_provider() -> void:
	var a = free_space()
	var probe = (load("res://Simulation/Core/sim_force_provider.gd")).new()
	var script: GDScript = GDScript.new()
	script.source_code = "extends \"res://Simulation/Core/sim_force_provider.gd\"\nvar aborted: int = 0\nfunc step_aborted() -> void:\n\taborted += 1\n"
	script.reload()
	probe = script.new()
	probe.enabled = false  # even a disabled provider is told (it may keep state)
	a.world.add_force_provider(probe)
	a.chassis.linear_velocity = Vector3(NAN, 0.0, 0.0)
	a.world.step()
	check(probe.aborted == 1, "the aborted step called step_aborted() once (%d)" % probe.aborted)
	a.chassis.linear_velocity = Vector3.ZERO
	a.world.clear_numerical_fault()
	a.world.step()
	check(probe.aborted == 1, "a completed step does not")


# ---------------------------------------------------------------- scene: keys, HUD, reset

func make_scene():
	var scene = Scene.new()
	scene.wireframe.log_diagnostics = false
	scene.patch_view.log_diagnostics = false
	scene._ready()
	return scene


func free_scene(scene) -> void:
	var overlay = scene.debug_overlay
	if overlay.draw.get_parent() == null:
		overlay.draw.free()
	if overlay.get_parent() == null:
		overlay.free()
	scene.free()


func key(scene, keycode: int) -> void:
	var e: InputEventKey = InputEventKey.new()
	e.keycode = keycode
	e.pressed = true
	scene._unhandled_input(e)


func test_f3_opens_and_closes_the_panel_and_the_old_keys_are_gone() -> void:
	var scene = make_scene()
	scene._process(0.016)
	check(not scene.pid_panel.is_open() and not scene.pid_panel.visible, "the panel starts closed")
	check("[F3] PID panel: closed" in scene._label.text and scene._label.text.count("\n") <= 3, "the help line mentions F3 and stays within 4 lines")
	var c = scene.assembly.controls
	var before: PackedByteArray = fingerprint(scene.world)
	key(scene, KEY_F3)
	check(scene.pid_panel.is_open() and scene.pid_panel.visible, "F3 opens it")
	scene._process(0.016)
	check("open" in scene._label.text, "the help line shows it open")
	key(scene, KEY_F3)
	check(not scene.pid_panel.is_open(), "F3 closes it")
	# The former keyboard tuning keys do nothing any more.
	for k in [KEY_F4, KEY_F5, KEY_F6, KEY_EQUAL, KEY_MINUS, KEY_KP_ADD, KEY_KP_SUBTRACT]:
		key(scene, k)
	check(c.mode == c.Mode.MANUAL and c.pid.kp == 8.0 and c.pid.setpoint == 0.0 and not scene.pid_panel.is_open(), "F4/F5/F6/= / - no longer change mode, gains or setpoint")
	check(not ("PID mode" in scene._label.text) and not ("PID test controller" in scene._diag_label.text), "no PID text in the help line or the telemetry")
	free_scene(scene)


func test_panel_widgets_drive_the_controller_through_its_validated_api() -> void:
	var scene = make_scene()
	var panel = scene.pid_panel
	var c = scene.assembly.controls
	key(scene, KEY_F3)
	check(panel.mode_option.item_count == 3 and panel.mode_option.selected == c.Mode.MANUAL, "three modes listed (Disabled, Manual, Steering angle), Manual selected")
	for w in [panel.setpoint_slider, panel.kp_slider, panel.ki_slider, panel.kd_slider]:
		check(w is HSlider, "every parameter widget is a slider")
	check(not (panel.get("setpoint_spin") is SpinBox) and not (panel.get("kp_spin") is SpinBox), "no number / text field is left")
	check(not panel._rows[panel.setpoint_slider].visible and not panel._rows[panel.kp_slider].visible, "the PID rows are hidden while Manual is selected")
	panel.mode_option.select(2)
	panel._on_mode_selected(2)
	check(c.mode == c.Mode.STEERING_ANGLE and c.pid.enabled, "choosing the angle mode in the panel selects it")
	check(panel._rows[panel.setpoint_slider].visible and panel._rows[panel.kp_slider].visible and panel._rows[panel.ki_slider].visible and panel._rows[panel.kd_slider].visible, "angle mode shows the setpoint and the gains")
	# Sliders do not emit value_changed outside the scene tree, so the handlers are invoked as the signal would.
	panel.setpoint_slider.value = 10.0  # on the slider's 0.5 deg grid
	panel.kp_slider.value = 5.0
	panel.ki_slider.value = 1.5
	panel.kd_slider.value = 0.25
	panel._on_setpoint_changed(panel.setpoint_slider.value)
	panel._on_gain_changed(0.0)
	check(absf(c.pid.setpoint - deg_to_rad(10.0)) < 1.0e-9 and c.pid.kp == 5.0 and c.pid.ki == 1.5 and c.pid.kd == 0.25, "setpoint and gain sliders reach the angle controller")
	check(panel.setpoint_slider.max_value <= rad_to_deg(c.spec.steering_limit) and panel.setpoint_slider.max_value > rad_to_deg(c.spec.steering_limit) - panel.setpoint_slider.step and panel.setpoint_slider.min_value == -panel.setpoint_slider.max_value, "the setpoint slider is bounded by the steering limit (on its step grid, symmetric)")
	panel.setpoint_slider.value = 0.0
	check(panel.setpoint_slider.value == 0.0, "0 deg is reachable")
	panel.setpoint_slider.value = 10.0
	panel._on_setpoint_changed(rad_to_deg(c.spec.steering_limit) + 10.0)  # a refused value is not applied and the widget shows the real one
	check(absf(c.pid.setpoint - deg_to_rad(10.0)) < 1.0e-9 and absf(panel.setpoint_slider.value - 10.0) < 1.0e-9, "an out-of-range setpoint is refused, the slider reverts")
	for k in 10:
		scene._process(0.05)
	check(c.pid.update_count > 0 and "Measured" in panel.readout_label.text and "rad/s" in panel.readout_label.text and "PID-CONTROLLED" in panel.authority_label.text, "readouts show measurement, output and units, and the steering authority")
	panel._on_reset_pressed()
	check(c.pid.update_count == 0 and c.pid.integral == 0.0 and c.mode == c.Mode.STEERING_ANGLE and c.pid.kp == 5.0, "the reset button clears the state only")
	panel.mode_option.select(0)
	panel._on_mode_selected(0)
	check(c.mode == c.Mode.DISABLED and not scene.assembly.steering_joint.motor_enabled and "DISABLED" in panel.authority_label.text, "Disabled releases the motor and the panel says steering is disabled")
	free_scene(scene)


func test_panel_mode_selection_updates_the_controller_and_the_status_reflects_mode_and_actuator() -> void:
	var scene = make_scene()
	var panel = scene.pid_panel
	var c = scene.assembly.controls
	var j = scene.assembly.steering_joint
	key(scene, KEY_F3)
	check(panel.MODE_NAMES == ["Disabled", "Manual", "Steering angle (PID)"], "the option names are Disabled, Manual, Steering angle (PID), in Mode order")
	for k in 3:
		check(panel.mode_option.get_item_text(k) == panel.MODE_NAMES[k], "item %d reads %s" % [k, panel.MODE_NAMES[k]])
	# Disabled.
	panel.mode_option.select(0)
	panel._on_mode_selected(0)
	c.set_inputs(0.0, 0.0, 1.0)
	for k in 3:
		scene.world.step()
	panel.refresh()
	check(c.mode == c.Mode.DISABLED and "DISABLED" in panel.authority_label.text and "RELEASED" in panel.readout_label.text and not j.motor_enabled, "Disabled: the controller, the authority text and the actuator readout agree (motor released)")
	# Manual with a steering input.
	panel.mode_option.select(1)
	panel._on_mode_selected(1)
	c.set_inputs(0.0, 0.0, 1.0)  # the scene's keyboard would overwrite the inputs every rendered frame: step the world directly
	for k in 3:
		scene.world.step()
	panel.refresh()
	check(c.mode == c.Mode.MANUAL and "MANUAL" in panel.authority_label.text and "ENABLED" in panel.readout_label.text and j.motor_enabled, "Manual with steering 1: the motor is commanded and the panel says so")
	c.set_inputs(0.0, 0.0, 0.0)
	for k in 3:
		scene.world.step()
	panel.refresh()
	check("RELEASED" in panel.readout_label.text and not j.motor_enabled, "Manual with neutral input: released")
	# Steering angle.
	panel.mode_option.select(2)
	panel._on_mode_selected(2)
	check(c.mode == c.Mode.STEERING_ANGLE and c.pid.enabled and not j.motor_enabled, "selecting the angle mode enables the PID and starts without a held command")
	for k in 3:
		scene.world.step()
	panel.refresh()
	check("PID-CONTROLLED" in panel.authority_label.text and "ENABLED" in panel.readout_label.text and "Setpoint" in panel.readout_label.text and j.motor_enabled, "Steering angle: PID readouts and the commanded motor")
	# Gains reach the controller in this mode; the target-lean controls do not exist.
	panel.kp_slider.value = 6.0
	panel.ki_slider.value = 0.5
	panel.kd_slider.value = 0.1
	panel._on_gain_changed(0.0)
	check(c.pid.kp == 6.0 and c.pid.ki == 0.5 and c.pid.kd == 0.1, "the PID sliders reach the steering-angle controller")
	free_scene(scene)


func test_no_target_lean_controls_labels_or_state_remain() -> void:
	var scene = make_scene()
	var panel = scene.pid_panel
	var c = scene.assembly.controls
	key(scene, KEY_F3)
	for name in ["lean_max_slider", "lean_rate_slider", "torque_slider", "lean_pid", "lean_target"]:
		check(panel.get(name) == null and c.get(name) == null, "no %s on the panel or the controller" % name)
	for method in ["set_lean_max_angle", "set_lean_rate", "set_lean_torque_limit", "lean_angle_of", "is_lean_active", "active_pid", "_apply_target_lean"]:
		check(not c.has_method(method), "no %s() on the controller" % method)
	check(not ("TARGET_LEAN" in c.Mode) and c.get("last_steering_torque") == null, "no TARGET_LEAN mode and no hinge-torque diagnostic")
	var texts: PackedStringArray = PackedStringArray()
	collect_text(panel.panel, texts)
	for m in [0, 1, 2]:
		panel.mode_option.select(m)
		panel._on_mode_selected(m)
		scene._process(0.02)
		texts.append(panel.authority_label.text)
		texts.append(panel.readout_label.text)
	texts.append(scene._label.text)
	texts.append(scene._diag_label.text)
	var wording: RegEx = RegEx.create_from_string("(?i)\\blean|countersteer|target lean")  # word start: "clean" is fine
	for t in texts:
		check(wording.search(t) == null, "no target-lean wording in: %s" % t.substr(0, 40).replace("\n", " "))
	free_scene(scene)


func collect_text(node: Node, out: PackedStringArray) -> void:
	if node is Label or node is Button:
		out.append(node.text)
	if node is OptionButton:
		for k in node.item_count:
			out.append(node.get_item_text(k))
	for child in node.get_children():
		collect_text(child, out)


func test_panel_shows_saturation_and_invalid_input() -> void:
	var scene = make_scene()
	var panel = scene.pid_panel
	var c = scene.assembly.controls
	key(scene, KEY_F3)
	c.set_pid_gains(1000.0, 0.0, 0.0)
	c.set_pid_setpoint(0.4)
	c.set_mode(c.Mode.STEERING_ANGLE)
	for k in 3:
		scene._process(0.02)
	check("LIMITED" in panel.readout_label.text, "output saturation is visible")
	c.pid.setpoint = INF  # written directly
	c.apply_forces(1.0 / 120.0, scene.world.config)
	panel.refresh()
	check("INVALID" in panel.readout_label.text, "an invalid input is shown")
	free_scene(scene)


func test_pause_does_not_update_the_pid_and_manual_step_updates_once() -> void:
	var scene = make_scene()
	var c = scene.assembly.controls
	c.set_mode(c.Mode.STEERING_ANGLE)
	scene._process(0.03)
	key(scene, KEY_SPACE)
	var n: int = c.pid.update_count
	for k in 30:
		scene._process(0.5)
	check(scene.paused and c.pid.update_count == n, "paused: wall-clock time makes no PID update (%d)" % n)
	key(scene, KEY_N)
	key(scene, KEY_N)
	check(c.pid.update_count == n + 2, "two N steps, two updates")
	free_scene(scene)


func test_scene_reset_rebinds_the_panel_keeps_the_configuration_and_clears_the_state() -> void:
	var scene = make_scene()
	var c = scene.assembly.controls
	c.set_pid_gains(5.0, 2.0, 0.3)
	c.set_pid_setpoint(0.2)
	c.set_mode(c.Mode.STEERING_ANGLE)
	key(scene, KEY_F3)
	for k in 10:
		scene._process(0.05)
	check(c.pid.update_count > 0, "ran")
	key(scene, KEY_R)
	var c2 = scene.assembly.controls
	check(c2 != c and scene.pid_panel.controls == c2 and scene.pid_panel.is_open(), "the panel is rebound to the new controls and stays open")
	check(c2.mode == c2.Mode.STEERING_ANGLE and c2.pid.kp == 5.0 and c2.pid.ki == 2.0 and c2.pid.kd == 0.3 and absf(c2.pid.setpoint - 0.2) < 1.0e-12, "configuration and mode survive R")
	check(scene.pid_panel.kp_slider.value == 5.0 and scene.pid_panel.mode_option.selected == c2.Mode.STEERING_ANGLE, "the widgets mirror it")
	check(c2.pid.update_count == 0 and c2.pid.integral == 0.0 and not c2.pid.has_previous_measurement(), "controller state is fresh after R")
	free_scene(scene)


func test_panel_actions_do_not_touch_the_simulation_and_f3_collides_with_nothing() -> void:
	var scene = make_scene()
	scene._process(0.016)
	scene.paused = true
	var before: PackedByteArray = fingerprint(scene.world)
	var steps: int = scene.world.step_count
	key(scene, KEY_F3)
	scene.pid_panel._on_gain_changed(0.0)
	scene.pid_panel._on_reset_pressed()
	scene.pid_panel.refresh()
	key(scene, KEY_F3)
	check(fingerprint(scene.world) == before and scene.world.step_count == steps, "opening, editing, resetting and closing the panel change no body state and make no step")
	var used: Array = [KEY_W, KEY_UP, KEY_S, KEY_DOWN, KEY_A, KEY_LEFT, KEY_D, KEY_RIGHT, KEY_SPACE, KEY_N, KEY_R, KEY_L, KEY_C, KEY_J, KEY_G, KEY_P, KEY_F1, KEY_F2, KEY_F9, KEY_F10, KEY_HOME]
	check(not (KEY_F3 in used), "F3 was unassigned")
	free_scene(scene)
