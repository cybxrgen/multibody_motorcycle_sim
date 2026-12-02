extends "res://Tests/sim_test_case.gd"
## M2.5.4.4 generic PID controller (`Simulation/Control/pid_controller.gd`). Every expectation is computed in the test from the documented
## formulas (error = setpoint - measurement; u = Kp e + Ki I - Kd dm/dt; derivative on the measurement; conditional integration plus clamping of
## Ki I), never from the controller's own diagnostics alone. The controller is float64 arithmetic: exact discrete values are compared at 1e-12.

const Pid = preload("res://Simulation/Control/pid_controller.gd")
const DT: float = 1.0 / 120.0
const EXACT: float = 1.0e-12


func make(kp: float, ki: float, kd: float, lo: float = -10.0, hi: float = 10.0, sp: float = 0.0):
	var p = Pid.new(kp, ki, kd, lo, hi)
	p.setpoint = sp
	p.set_enabled(true)
	return p


func test_proportional_response_and_sign_convention() -> void:
	var p = make(3.0, 0.0, 0.0, -100.0, 100.0, 2.0)
	check_near(p.update(0.5, DT), 3.0 * (2.0 - 0.5), EXACT, "u = Kp (setpoint - measurement): measurement below the setpoint gives a positive output")
	check_near(p.error, 1.5, EXACT, "error = setpoint - measurement")
	check_near(p.update(5.0, DT), 3.0 * (2.0 - 5.0), EXACT, "measurement above the setpoint gives a negative output")
	check(p.saturation == 0 and p.valid_last, "not saturated, valid")


func test_integral_accumulates_with_the_fixed_timestep() -> void:
	var p = make(0.0, 2.0, 0.0, -100.0, 100.0, 1.0)
	var expected: float = 0.0
	for k in 50:
		var u: float = p.update(0.25, DT)
		expected += (1.0 - 0.25) * DT
		check_near(u, 2.0 * expected, EXACT, "step %d: u = Ki sum(e dt)" % k)
	check_near(p.integral, expected, EXACT, "integral state = sum e dt (error units times seconds)")
	# The same error sequence with a different dt accumulates in proportion to dt: the controller uses the dt it is given, nothing else.
	var q = make(0.0, 2.0, 0.0, -100.0, 100.0, 1.0)
	for k in 50:
		q.update(0.25, 2.0 * DT)
	check_near(q.integral, 2.0 * p.integral, EXACT, "twice the dt, twice the integral")


func test_derivative_acts_on_the_measurement_with_the_documented_sign() -> void:
	var p = make(0.0, 0.0, 0.5, -100.0, 100.0, 0.0)
	p.update(1.0, DT)
	check_near(p.output, 0.0, EXACT, "first update: no previous measurement, derivative exactly 0")
	var u: float = p.update(1.2, DT)
	check_near(u, -0.5 * (1.2 - 1.0) / DT, 1.0e-9, "u = -Kd dm/dt: a rising measurement is opposed")
	u = p.update(0.7, DT)
	check_near(u, -0.5 * (0.7 - 1.2) / DT, 1.0e-9, "a falling measurement gives a positive output")


func test_first_update_after_construction_reset_enable_and_invalid_has_no_derivative_kick() -> void:
	var p = make(0.0, 0.0, 4.0, -1000.0, 1000.0, 0.0)
	p.update(50.0, DT)
	check(p.d_term == 0.0 and p.has_previous_measurement(), "construction: derivative 0 on the first update, memory stored")
	p.update(50.0, DT)
	p.reset()
	check(not p.has_previous_measurement(), "reset drops the derivative memory")
	p.update(-80.0, DT)
	check(p.d_term == 0.0, "after reset: no kick although the measurement jumped by 130")
	p.set_enabled(false)
	p.set_enabled(true)
	p.update(300.0, DT)
	check(p.d_term == 0.0, "after disable/enable: no kick")
	p.update(NAN, DT)
	p.update(-300.0, DT)
	check(p.d_term == 0.0, "after an invalid update: no kick")


func test_setpoint_changes_do_not_spike_the_derivative_and_stay_bounded() -> void:
	var p = make(2.0, 0.0, 3.0, -5.0, 5.0, 0.0)
	for k in 5:
		p.update(0.1, DT)
	var d_before: float = p.d_term
	p.set_setpoint(1.0e6)
	var u: float = p.update(0.1, DT)
	check(p.d_term == d_before and p.d_term == 0.0, "a setpoint step does not change the derivative term (measurement is constant)")
	check(u == 5.0 and p.saturation == 1, "a huge setpoint gives the bounded maximum, not an unbounded command (%s)" % u)
	check(not p.set_setpoint(INF) and not p.set_setpoint(NAN) and p.setpoint == 1.0e6, "a non-finite setpoint is refused and the old value kept")


func test_output_saturation_and_flag() -> void:
	var p = make(10.0, 0.0, 0.0, -2.0, 3.0, 1.0)
	check_near(p.update(0.0, DT), 3.0, EXACT, "clamped to the maximum")
	check(p.saturation == 1 and absf(p.unsaturated_output - 10.0) < EXACT, "saturation +1 and the unsaturated value is reported")
	check_near(p.update(5.0, DT), -2.0, EXACT, "clamped to the minimum (unsaturated -40)")
	check(p.saturation == -1, "saturation -1")
	p.update(0.95, DT)
	check(p.saturation == 0 and absf(p.output - 0.5) < EXACT, "inside the range: not saturated")


func test_anti_windup_conditional_integration_and_clamp() -> void:
	var p = make(1.0, 1.0, 0.0, -1.0, 1.0, 10.0)
	for k in 2000:  # error 10 for 16 s with a +-1 output range: an unprotected integral would be 160
		p.update(0.0, DT)
	check(p.output == 1.0 and p.saturation == 1, "saturated at the maximum")
	check(absf(p.i_term) <= 1.0 + EXACT, "the integral contribution Ki I never leaves the output range (%s)" % p.i_term)
	check(p.integral <= 1.0 + EXACT, "the integral state is bounded (%s), not 160" % p.integral)
	# Recovery: the measurement overshoots the setpoint; with a bounded integral the output leaves saturation immediately.
	p.update(11.0, DT)
	check(p.output < 1.0, "the controller leaves saturation as soon as the error changes sign (%s)" % p.output)
	# Same scenario without the protection would need ~160 s to unwind; here the state is O(1) so a few steps are enough.
	var steps: int = 0
	while p.output > -0.5 and steps < 3000:
		p.update(11.0, DT)
		steps += 1
	check(steps < 500, "recovery from windup takes %d steps (bounded integral)" % steps)
	# Conditional integration: while saturated high with a positive error the sample is skipped (integral unchanged).
	var q = make(10.0, 5.0, 0.0, -1.0, 1.0, 1.0)
	q.update(0.0, DT)
	var before: float = q.integral
	q.update(0.0, DT)
	check(q.integral == before, "no accumulation while saturated and the error pushes further into saturation")
	# Ki = 0 keeps the integral at exactly 0.
	var z = make(1.0, 0.0, 0.0, -1.0, 1.0, 5.0)
	for k in 100:
		z.update(0.0, DT)
	check(z.integral == 0.0, "with Ki = 0 the integral state stays 0")


func test_reset_clears_state_and_keeps_configuration() -> void:
	var p = make(2.0, 3.0, 0.5, -4.0, 4.0, 1.0)
	for k in 30:
		p.update(0.2 * k * DT, DT)
	p.reset()
	check(p.integral == 0.0 and p.output == 0.0 and p.error == 0.0 and p.update_count == 0 and p.saturation == 0 and not p.has_previous_measurement(), "state cleared")
	check(p.kp == 2.0 and p.ki == 3.0 and p.kd == 0.5 and p.output_min == -4.0 and p.output_max == 4.0 and p.setpoint == 1.0 and p.enabled, "configuration and enabled flag kept")
	var fresh = make(2.0, 3.0, 0.5, -4.0, 4.0, 1.0)
	check(p.update(0.3, DT) == fresh.update(0.3, DT), "the first update after reset equals a fresh controller's")


func test_enable_and_disable() -> void:
	var p = Pid.new(1.0, 1.0, 1.0, -5.0, 5.0)
	check(not p.enabled, "a new controller is disabled")
	check(p.update(1.0, DT) == 0.0 and p.update_count == 0 and p.integral == 0.0, "disabled: output 0, no state change")
	p.set_enabled(true)
	p.setpoint = 1.0
	p.update(0.0, DT)
	p.update(0.0, DT)
	check(p.integral > 0.0 and p.update_count == 2, "enabled: integrates")
	p.set_enabled(false)
	check(p.integral == 0.0 and p.output == 0.0 and not p.has_previous_measurement(), "disabling clears the integral and the output")
	check(p.update(0.0, DT) == 0.0 and p.integral == 0.0 and p.update_count == 0, "stays inert while disabled")
	p.set_enabled(true)
	p.set_enabled(true)  # idempotent: must not wipe a running state
	p.update(0.0, DT)
	p.set_enabled(true)
	check(p.update_count == 1, "re-enabling an enabled controller changes nothing")


func test_invalid_measurement_setpoint_and_configuration_are_safe() -> void:
	var p = make(1.0, 1.0, 1.0, -5.0, 5.0, 1.0)
	p.update(0.0, DT)
	var integral: float = p.integral
	for bad in [NAN, INF, -INF]:
		var u: float = p.update(bad, DT)
		check(u == 0.0 and not p.valid_last and p.last_reason != "", "measurement %s: output 0, invalid flagged with a reason" % bad)
		check(p.integral == integral, "the integral is never poisoned by %s" % bad)
	check(p.invalid_count == 3, "invalid updates are counted (%d)" % p.invalid_count)
	p.update(0.2, DT)
	check(p.valid_last, "a valid update recovers")
	p.setpoint = NAN  # written directly: caught by validate()
	check(p.update(0.0, DT) == 0.0 and not p.valid_last and not p.validate().is_empty(), "a non-finite setpoint written directly is reported invalid, not used")
	p.setpoint = 1.0
	p.kp = -1.0
	check(p.update(0.0, DT) == 0.0 and not p.valid_last, "a negative gain is invalid")
	p.kp = 1.0
	p.output_min = 3.0
	p.output_max = -3.0
	check(p.update(0.0, DT) == 0.0 and not p.valid_last, "inverted limits are invalid")
	check(not p.set_gains(NAN, 0.0, 0.0) and not p.set_gains(-1.0, 0.0, 0.0) and not p.set_output_limits(1.0, 1.0) and not p.set_output_limits(NAN, 1.0), "validated setters refuse bad values")
	var q = make(1.0, 0.0, 0.0, -1.0, 1.0, 1.0e308)
	q.kp = 1.0e308
	check(q.update(-1.0e308, DT) == 0.0 and not q.valid_last, "an overflowing intermediate result is detected (never a non-finite output)")


func test_invalid_timestep_is_safe() -> void:
	var p = make(1.0, 1.0, 1.0, -5.0, 5.0, 1.0)
	p.update(0.0, DT)
	for bad in [0.0, -DT, NAN, INF]:
		var u: float = p.update(0.0, bad)
		check(u == 0.0 and not p.valid_last, "dt = %s is refused (no division, no integration)" % bad)
		check(is_finite(p.integral) and is_finite(p.output), "state stays finite for dt = %s" % bad)
	check(p.integral == 1.0 * DT, "the integral is the one valid step's")
	check(p.update(0.0, DT) != 0.0 and p.valid_last, "valid again afterwards")


func test_deterministic_for_identical_sequences() -> void:
	var a = make(2.5, 1.5, 0.3, -3.0, 3.0, 0.7)
	var b = make(2.5, 1.5, 0.3, -3.0, 3.0, 0.7)
	var m: float = 0.0
	for k in 500:
		m = 0.5 * sin(0.05 * k) + 0.01 * k
		var ua: float = a.update(m, DT)
		var ub: float = b.update(m, DT)
		if var_to_bytes(ua) != var_to_bytes(ub) or var_to_bytes(a.integral) != var_to_bytes(b.integral):
			check(false, "diverged at step %d" % k)
			return
	check(true, "500 steps bit-identical")


func test_checkpoint_and_rollback_undo_exactly_one_update() -> void:
	var p = make(2.0, 1.0, 0.5, -3.0, 3.0, 1.0)
	for k in 10:
		p.update(0.1 * k, DT)
	var reference = make(2.0, 1.0, 0.5, -3.0, 3.0, 1.0)
	for k in 10:
		reference.update(0.1 * k, DT)
	p.checkpoint()
	p.update(0.77, DT)
	check(p.rollback(), "rollback succeeds after a checkpoint")
	check(not p.rollback(), "a checkpoint is single-use")
	check(var_to_bytes(p.integral) == var_to_bytes(reference.integral) and p.update_count == reference.update_count and p.output == reference.output, "state restored bit for bit")
	check(p.update(0.33, DT) == reference.update(0.33, DT), "the next update equals one that never saw the rolled-back step")
