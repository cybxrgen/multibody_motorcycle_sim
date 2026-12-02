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

func test_default_mode_is_disabled_and_the_pids_are_idle() -> void:
	var a = free_space()
	var c = a.controls
	check(c.mode == c.Mode.DISABLED and not c.pid.enabled and not c.lean_pid.enabled and not c.is_pid_active(), "a new machine is DISABLED with both PIDs off")
	check(not c.set_mode(7) and not c.set_mode(-1) and not c.set_mode(3) and c.mode == c.Mode.DISABLED, "an unknown mode (the removed MANUAL index included beyond the enum) is refused, nothing changes")
	check(not c.Mode.has("MANUAL") and c.Mode.size() == 3, "the Manual mode no longer exists: Disabled is the manual path")


func test_disabled_produces_no_pid_command_and_keeps_the_manual_path() -> void:
	for mode in [0]:  # DISABLED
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
	for target in [a.controls.Mode.TARGET_LEAN, a.controls.Mode.DISABLED]:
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


func test_returning_to_disabled_restores_manual_authority() -> void:
	var a = free_space()
	pid_on(a, 0.2)
	a.world.step()
	a.controls.set_mode(a.controls.Mode.DISABLED)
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
	check(c.mode == c.Mode.DISABLED and c.pid.kp == 8.0 and c.pid.setpoint == 0.0 and not scene.pid_panel.is_open(), "F4/F5/F6/= / - no longer change mode, gains or setpoint")
	check(not ("PID mode" in scene._label.text) and not ("PID test controller" in scene._diag_label.text), "no PID text in the help line or the telemetry")
	free_scene(scene)


func test_panel_widgets_drive_the_controller_through_its_validated_api() -> void:
	var scene = make_scene()
	var panel = scene.pid_panel
	var c = scene.assembly.controls
	key(scene, KEY_F3)
	check(panel.mode_option.item_count == 3 and panel.mode_option.selected == c.Mode.DISABLED, "three modes listed (Disabled, Steering angle, Target lean), Disabled selected")
	for w in [panel.setpoint_slider, panel.kp_slider, panel.ki_slider, panel.kd_slider, panel.lean_max_slider, panel.lean_rate_slider, panel.torque_slider]:
		check(w is HSlider, "every parameter widget is a slider")
	check(not (panel.get("setpoint_spin") is SpinBox) and not (panel.get("kp_spin") is SpinBox), "no number / text field is left")
	panel.mode_option.select(1)
	panel._on_mode_selected(1)
	check(c.mode == c.Mode.STEERING_ANGLE and c.pid.enabled, "choosing the angle mode in the panel selects it")
	check(panel._rows[panel.setpoint_slider].visible and not panel._rows[panel.lean_max_slider].visible and not panel._rows[panel.torque_slider].visible, "angle mode shows the setpoint and hides the lean rows")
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
	check(c.mode == c.Mode.DISABLED and not scene.assembly.steering_joint.motor_enabled and "MANUAL" in panel.authority_label.text, "Disabled releases the motor and the panel says steering is manual")
	free_scene(scene)


func test_panel_lean_sliders_reach_the_lean_controller_and_modes_keep_their_own_gains() -> void:
	var scene = make_scene()
	var panel = scene.pid_panel
	var c = scene.assembly.controls
	key(scene, KEY_F3)
	c.set_pid_gains(7.0, 3.0, 0.4)  # angle gains
	panel.mode_option.select(2)
	panel._on_mode_selected(2)
	check(c.mode == c.Mode.TARGET_LEAN and c.lean_pid.enabled and not c.pid.enabled, "choosing Target lean selects it")
	check(panel._rows[panel.lean_max_slider].visible and panel._rows[panel.lean_rate_slider].visible and panel._rows[panel.torque_slider].visible and not panel._rows[panel.setpoint_slider].visible, "lean mode shows max lean, lean rate and torque limit, not the angle setpoint")
	check(panel.kp_slider.value == 120.0 and panel.ki_slider.value == 40.0 and panel.kd_slider.value == 15.0, "the gain sliders mirror the lean gains (%s %s %s)" % [panel.kp_slider.value, panel.ki_slider.value, panel.kd_slider.value])
	check(c.pid.kp == 7.0 and c.pid.ki == 3.0 and c.pid.kd == 0.4, "switching modes did not touch the angle gains (slider range changes emit nothing)")
	panel.lean_max_slider.value = 25.0
	panel.lean_rate_slider.value = 90.0
	panel.torque_slider.value = 20.0
	panel.kp_slider.value = 150.0
	panel.ki_slider.value = 10.0
	panel.kd_slider.value = 12.0
	panel._on_lean_max_changed(panel.lean_max_slider.value)
	panel._on_lean_rate_changed(panel.lean_rate_slider.value)
	panel._on_torque_limit_changed(panel.torque_slider.value)
	panel._on_gain_changed(0.0)
	check(absf(c.lean_max_angle - deg_to_rad(25.0)) < 1.0e-9 and absf(c.lean_rate - deg_to_rad(90.0)) < 1.0e-9 and c.lean_torque_limit == 20.0, "max lean, lean rate and torque limit reach the controller")
	check(c.lean_pid.kp == 150.0 and c.lean_pid.ki == 10.0 and c.lean_pid.kd == 12.0 and c.lean_pid.output_max == 20.0 and c.lean_pid.output_min == -20.0, "the gains reach the LEAN pid and the limit its output bounds")
	check(c.pid.kp == 7.0 and c.pid.ki == 3.0 and c.pid.kd == 0.4, "and not the angle pid")
	check(not c.set_lean_torque_limit(c.spec.max_steering_torque + 1.0) and not c.set_lean_max_angle(0.0) and not c.set_lean_max_angle(NAN) and not c.set_lean_rate(-1.0) and c.lean_torque_limit == 20.0, "invalid lean parameters are refused, nothing changes")
	for k in 5:
		scene._process(0.05)
	check("Target lean" in panel.readout_label.text and "TARGET LEAN" in panel.authority_label.text, "the lean readout and the authority text are shown")
	panel.mode_option.select(1)
	panel._on_mode_selected(1)
	check(panel.kp_slider.value == 7.0 and panel.ki_slider.value == 3.0 and absf(panel.kd_slider.value - 0.4) < 1.0e-9 and c.lean_pid.kp == 150.0, "going back to the angle mode shows the angle gains and keeps the lean ones")
	free_scene(scene)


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


# ---------------------------------------------------------------- target lean mode (M2.5.4.5)

func test_lean_angle_is_roll_about_the_heading_with_left_positive() -> void:
	var a = free_space()
	var c = a.controls
	var body = a.chassis
	var original: Quaternion = body.orientation
	body.orientation = Quaternion.IDENTITY
	check_near(c.lean_angle_of(body), 0.0, 1.0e-9, "upright = 0")
	body.orientation = Quaternion(Vector3.BACK, 0.3)  # +Z is backwards; the machine's up tilts toward -X = LEFT
	check_near(c.lean_angle_of(body), 0.3, 1.0e-6, "tilting the top to the left is +0.3")
	body.orientation = Quaternion(Vector3.BACK, -0.2)
	check_near(c.lean_angle_of(body), -0.2, 1.0e-6, "tilting to the right is negative")
	body.orientation = Quaternion(Vector3.UP, 1.1) * Quaternion(Vector3.BACK, 0.3)  # a different heading
	check_near(c.lean_angle_of(body), 0.3, 1.0e-6, "heading does not change the lean")
	body.orientation = Quaternion(Vector3.RIGHT, 0.25) * Quaternion(Vector3.BACK, 0.3)  # some pitch (rotation about the lateral axis, applied last)
	check(absf(c.lean_angle_of(body) - 0.3) < 0.08, "a pitch of 0.25 rad moves the lean by less than 0.08 rad (%s)" % c.lean_angle_of(body))
	body.orientation = original


func test_lean_mode_applies_only_a_torque_pair_on_the_hinge_with_the_countersteer_sign() -> void:
	var a = free_space()
	var c = a.controls
	c.set_mode(c.Mode.TARGET_LEAN)
	c.set_inputs(0.0, 0.0, 1.0)  # A: lean LEFT
	var axis: Vector3 = a.chassis.orientation * a.steering_joint.local_axis_a
	var saw_countersteer: bool = false
	for k in 30:
		clear_all(a.world)
		var before: PackedByteArray = fingerprint(a.world)
		c.apply_forces(DT, a.world.config)
		check(fingerprint(a.world) == before, "step %d: nothing written to a pose or velocity" % k)
		var net: Vector3 = Vector3.ZERO
		for body in a.world.bodies:
			check(body.force_accumulator == Vector3.ZERO, "step %d: no force on %s" % [k, body.body_name])
			net += body.torque_accumulator
			if body != a.chassis and body != a.steering and body.torque_accumulator != Vector3.ZERO:
				check(false, "step %d: %s got a torque" % [k, body.body_name])
		check(net.length() < 2.0e-5 * maxf(1.0, absf(c.last_steering_torque)), "step %d: the torques form an internal pair (net %s)" % [k, net])
		check(not a.steering_joint.motor_enabled, "step %d: the velocity motor stays off" % k)
		var on_steering: float = a.steering.torque_accumulator.dot(axis)
		check_near(on_steering, c.last_steering_torque, 2.0e-5 * maxf(1.0, absf(c.last_steering_torque)), "the torque on the steering assembly equals the commanded hinge torque")
		check_near(a.chassis.torque_accumulator.dot(axis), -c.last_steering_torque, 2.0e-5 * maxf(1.0, absf(c.last_steering_torque)), "the chassis gets exactly the reaction")
		if c.last_steering_torque < -0.01:
			saw_countersteer = true
		clear_all(a.world)
		a.world.step()
	check(saw_countersteer, "asking for LEFT lean first pushes the hinge torque to the RIGHT (countersteer)")
	check(c.lean_target > 0.0 and c.lean_target <= c.lean_max_angle, "the target moves toward +max lean with the rate limit (%s)" % c.lean_target)
	# Leaning further left than the target steers INTO the lean.
	var b = free_space()
	b.chassis.orientation = Quaternion(Vector3.BACK, 0.2)
	b.controls.set_mode(b.controls.Mode.TARGET_LEAN)
	clear_all(b.world)
	b.controls.apply_forces(DT, b.world.config)
	check(b.controls.last_steering_torque > 0.0, "leaning 0.2 rad left with target 0 produces a LEFT steering torque (%s)" % b.controls.last_steering_torque)


func test_lean_target_is_rate_limited_and_released_keys_return_to_zero() -> void:
	var a = free_space()
	var c = a.controls
	c.set_lean_rate(0.5)
	c.set_mode(c.Mode.TARGET_LEAN)
	c.set_inputs(0.0, 0.0, 1.0)
	for k in 60:
		clear_all(a.world)
		c.apply_forces(DT, a.world.config)
	check_near(c.lean_target, 0.5 * 60.0 * DT, 1.0e-9, "after 0.5 s the target moved exactly rate * time")
	c.set_inputs(0.0, 0.0, 0.0)
	for k in 600:
		clear_all(a.world)
		c.apply_forces(DT, a.world.config)
	check(c.lean_target == 0.0, "released keys bring the target back to exactly 0")


func test_lean_mode_invalid_input_applies_no_torque_and_abort_restores_the_slew() -> void:
	var a = free_space()
	var c = a.controls
	c.set_mode(c.Mode.TARGET_LEAN)
	c.set_inputs(0.0, 0.0, 1.0)
	for k in 5:
		a.world.step()
	var target_before: float = c.lean_target
	var updates: int = c.lean_pid.update_count
	a.chassis.linear_velocity = Vector3(NAN, 0.0, 0.0)
	a.world.step()  # numerical fault: the step is aborted and the providers told
	check(c.lean_target == target_before and c.lean_pid.update_count == updates, "an aborted step restores the target slew and the PID state")
	a.chassis.linear_velocity = Vector3.ZERO
	a.world.clear_numerical_fault()
	c.lean_pid.kp = -1.0  # invalid configuration written directly
	clear_all(a.world)
	c.apply_forces(DT, a.world.config)
	check(c.last_steering_torque == 0.0 and not c.lean_pid.valid_last and a.chassis.torque_accumulator == Vector3.ZERO, "an invalid PID update applies zero torque")


func test_lean_mode_leaves_the_machine_free_to_fall_without_speed() -> void:
	# No ground: only gravity and the hinge torque. The PID can only steer, so without the tyre forces nothing holds the chassis up.
	var c0 = MotorcyclePrototype.config_with_collision()
	c0.ground = null
	c0.front_tire = null
	c0.rear_tire = null
	var world = SimWorld.new()
	var a = MotorcycleBuilder.build(c0, world)
	a.chassis.orientation = Quaternion(Vector3.BACK, 0.05) * a.chassis.orientation
	a.controls.set_mode(a.controls.Mode.TARGET_LEAN)
	for k in 240:
		world.step()
	check(absf(a.controls.lean_angle_of(a.chassis)) > 0.2 or a.chassis.position.y < -1.0, "no tyres and no ground: a small lean grows or the machine falls; the PID adds no balancing (lean %s)" % a.controls.lean_angle_of(a.chassis))


func test_lean_mode_turns_a_rolling_motorcycle_by_countersteering_and_recovers() -> void:
	var scene = make_scene()
	var a = scene.assembly
	var c = a.controls
	var speed: float = 10.0
	for b in scene.world.bodies:
		b.linear_velocity = Vector3(0.0, 0.0, -speed)
	for w in [a.front_wheel, a.rear_wheel]:
		w.angular_velocity = w.orientation * Vector3(-speed / 0.3, 0.0, 0.0)
	c.set_mode(c.Mode.TARGET_LEAN)
	var first_torque_sign: float = 0.0
	for k in 240:  # hold wings level for 2 s
		c.set_inputs(0.0, 0.0, 0.0)
		scene.world.step()
	check(absf(c.lean_measured) < 0.05 and (a.chassis.orientation * Vector3.UP).y > 0.99, "rolling at 10 m/s with target 0 stays upright under the PID (lean %s)" % c.lean_measured)
	var fwd0: Vector3 = a.chassis.orientation * Vector3.FORWARD
	for k in 480:  # hold A for 4 s
		c.set_inputs(0.0, 0.0, 1.0)
		scene.world.step()
		if first_torque_sign == 0.0 and absf(c.last_steering_torque) > 0.5:
			first_torque_sign = signf(c.last_steering_torque)
	check(first_torque_sign < 0.0, "the first significant steering torque after pressing A is to the RIGHT (countersteer)")
	check(c.lean_measured > 0.15 and absf(c.lean_measured - c.lean_max_angle) < 0.15, "the machine leans LEFT near the target (lean %s, target %s)" % [c.lean_measured, c.lean_target])
	var fwd1: Vector3 = a.chassis.orientation * Vector3.FORWARD
	check(fwd0.cross(fwd1).y > 0.05, "and the heading turned LEFT (yaw component %s)" % fwd0.cross(fwd1).y)
	for k in 480:  # release for 4 s
		c.set_inputs(0.0, 0.0, 0.0)
		scene.world.step()
	check(absf(c.lean_measured) < 0.1 and (a.chassis.orientation * Vector3.UP).y > 0.97, "releasing the key brings it back to upright (lean %s)" % c.lean_measured)
	free_scene(scene)
