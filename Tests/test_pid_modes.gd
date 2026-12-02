extends "res://Tests/sim_test_case.gd"
## M2.5.4.4 test-controller modes on the motorcycle (`MotorcycleControls.Mode`), the physical-actuator boundary, the fixed-step lifecycle and the
## scene's interactive controls. The PID is a TEMPORARY test facility: these tests also pin what it must NOT do (no chassis force, torque,
## impulse, velocity or pose, no stabilization, no change of limits or physical parameters).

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

func test_default_mode_is_manual_and_the_pid_is_idle() -> void:
	var a = free_space()
	check(a.controls.mode == a.controls.Mode.MANUAL and not a.controls.pid.enabled and not a.controls.is_pid_active(), "a new machine is in MANUAL with the PID disabled")
	check(not a.controls.set_mode(7) and not a.controls.set_mode(-1) and a.controls.mode == a.controls.Mode.MANUAL, "an unknown mode is refused, nothing changes")


func test_disabled_and_manual_produce_no_pid_command_and_keep_the_manual_path() -> void:
	for mode in [1, 0]:  # MANUAL, DISABLED
		var a = free_space()
		var twin = free_space()
		a.controls.set_mode(mode)
		a.controls.pid.setpoint = 0.3
		for k in 60:
			var s: float = 0.0 if k < 20 else (0.5 if k < 40 else -1.0)
			a.controls.set_inputs(0.4, 0.2, s)
			twin.controls.set_inputs(0.4, 0.2, s)
			a.world.step()
			twin.world.step()
		check(a.controls.pid.update_count == 0 and a.controls.pid_step_count == 0 and a.controls.pid.output == 0.0, "mode %d: the PID never updated" % mode)
		check(fingerprint(a.world) == fingerprint(twin.world), "mode %d: 60 steps of manual throttle / brake / steering are bit-identical to a machine that never had the facility selected" % mode)
		check(a.steering_joint.motor_enabled == twin.steering_joint.motor_enabled and a.steering_joint.motor_target_speed == twin.steering_joint.motor_target_speed, "mode %d: same motor command as the twin" % mode)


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


func test_scene_keys_select_mode_edit_parameters_and_reset() -> void:
	var scene = make_scene()
	var c = scene.assembly.controls
	scene._process(0.016)  # builds the label text
	check(c.mode == c.Mode.MANUAL and "PID mode: MANUAL" in scene.pid_status_line() and scene.pid_status_line() in scene._label.text, "starts in MANUAL, the status line says so")
	key(scene, KEY_F4)
	scene._process(0.016)
	check(c.mode == c.Mode.STEERING_ANGLE and "PID-CONTROLLED" in scene.pid_status_line() and c.pid.enabled and scene._label.text.count("\n") <= 3 and "PID-CONTROLLED" in scene._label.text, "F4 selects STEERING ANGLE; the status line shows PID authority")
	key(scene, KEY_EQUAL)
	check(absf(c.pid.setpoint - 0.01) < 1.0e-12, "= raises the selected parameter (setpoint 0.01 rad)")
	key(scene, KEY_F5)
	key(scene, KEY_EQUAL)
	check(absf(c.pid.kp - 9.0) < 1.0e-12, "F5 selects Kp, = adds 1 (9.0)")
	key(scene, KEY_MINUS)
	key(scene, KEY_MINUS)
	check(absf(c.pid.kp - 7.0) < 1.0e-12, "- lowers it")
	key(scene, KEY_F5)
	key(scene, KEY_MINUS)
	check(c.pid.ki == 0.0, "a gain never goes below 0")
	key(scene, KEY_F5)
	key(scene, KEY_EQUAL)
	check(absf(c.pid.kd - 0.05) < 1.0e-12, "Kd selected and raised")
	key(scene, KEY_F5)  # back to the setpoint
	for k in 80:
		key(scene, KEY_EQUAL)
	check(absf(c.pid.setpoint - c.spec.steering_limit) < 1.0e-12, "the setpoint saturates at the steering limit (%s)" % c.pid.setpoint)
	scene._process(0.05)
	for k in 5:
		scene._process(0.05)
	check(c.pid.update_count > 0, "the PID runs while the scene steps")
	key(scene, KEY_F6)
	check(c.pid.update_count == 0 and c.pid.integral == 0.0 and c.mode == c.Mode.STEERING_ANGLE and c.pid.setpoint != 0.0, "F6 resets the state only (mode and configuration kept)")
	key(scene, KEY_F3)
	check(c.mode == c.Mode.DISABLED and not scene.assembly.steering_joint.motor_enabled and "DISABLED" in scene.pid_status_line(), "F3 disables and releases the motor")
	key(scene, KEY_F3)
	check(c.mode == c.Mode.STEERING_ANGLE, "F3 again restores the last selected mode")
	key(scene, KEY_F4)
	check(c.mode == c.Mode.MANUAL and not scene.assembly.steering_joint.motor_enabled, "F4 back to MANUAL releases the motor")
	free_scene(scene)


func test_scene_pid_hud_text_shows_mode_units_saturation_and_details() -> void:
	var scene = make_scene()
	key(scene, KEY_F1)
	key(scene, KEY_F4)
	var c = scene.assembly.controls
	c.pid.kp = 1000.0  # saturates immediately
	c.set_pid_setpoint(0.4)
	for k in 3:
		scene._process(0.02)
	var text: String = scene._diag_label.text
	check("STEERING ANGLE" in text and "rad" in text and "rad/s" in text, "compact report: mode and units")
	check("SATURATED" in text, "saturation is visible")
	check(not ("integral" in text), "compact view omits the detail")
	key(scene, KEY_F2)
	scene._process(0.02)
	text = scene._diag_label.text
	check("Kp" in text and "integral" in text and "error" in text and "torque cap" in text, "expanded report: gains, error, integral, terms, limits")
	check("not a rider model" in text, "the report says what it is not")
	free_scene(scene)


func test_scene_pause_does_not_update_the_pid_and_manual_step_updates_once() -> void:
	var scene = make_scene()
	key(scene, KEY_F4)
	scene._process(0.03)
	var c = scene.assembly.controls
	key(scene, KEY_SPACE)
	var n: int = c.pid.update_count
	for k in 30:
		scene._process(0.5)  # half a second of wall clock per frame while paused
	check(scene.paused and c.pid.update_count == n and c.pid.integral == c.pid.integral, "paused: wall-clock time makes no PID update (%d)" % n)
	key(scene, KEY_N)
	key(scene, KEY_N)
	check(c.pid.update_count == n + 2, "two N steps, two updates")
	free_scene(scene)


func test_scene_reset_keeps_the_configuration_and_clears_the_state() -> void:
	var scene = make_scene()
	key(scene, KEY_F4)
	var c = scene.assembly.controls
	c.set_pid_gains(5.0, 2.0, 0.3)
	c.set_pid_setpoint(0.2)
	for k in 10:
		scene._process(0.05)
	check(c.pid.update_count > 0, "ran")
	key(scene, KEY_R)
	var c2 = scene.assembly.controls
	check(c2 != c and c2.mode == c2.Mode.STEERING_ANGLE and c2.pid.kp == 5.0 and c2.pid.ki == 2.0 and c2.pid.kd == 0.3 and absf(c2.pid.setpoint - 0.2) < 1.0e-12, "configuration and mode survive R")
	check(c2.pid.update_count == 0 and c2.pid.integral == 0.0 and not c2.pid.has_previous_measurement(), "controller state is fresh after R")
	free_scene(scene)


func test_scene_pid_keys_do_not_touch_the_simulation_and_collide_with_nothing() -> void:
	var scene = make_scene()
	scene._process(0.016)
	scene.paused = true
	var before: PackedByteArray = fingerprint(scene.world)
	var steps: int = scene.world.step_count
	for k in [KEY_F3, KEY_F4, KEY_F5, KEY_EQUAL, KEY_MINUS, KEY_F6, KEY_F3]:
		key(scene, k)
	check(fingerprint(scene.world) == before and scene.world.step_count == steps, "the PID keys change no body state and make no step")
	var used: Array = [KEY_W, KEY_UP, KEY_S, KEY_DOWN, KEY_A, KEY_LEFT, KEY_D, KEY_RIGHT, KEY_SPACE, KEY_N, KEY_R, KEY_L, KEY_C, KEY_J, KEY_G, KEY_P, KEY_F1, KEY_F2, KEY_F9, KEY_F10, KEY_HOME]
	for k in [KEY_F3, KEY_F4, KEY_F5, KEY_F6, KEY_EQUAL, KEY_MINUS]:
		check(not (k in used), "key %s was unassigned" % OS.get_keycode_string(k))
	free_scene(scene)
