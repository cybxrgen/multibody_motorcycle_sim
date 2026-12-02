extends RefCounted
## Generic PID controller (M2.5.4.4). A TEMPORARY interactive-testing tool, NOT the final rider-control architecture. Scene-tree independent,
## free of any motorcycle knowledge: it maps a scalar setpoint and a scalar measurement to a bounded scalar output in whatever units the caller
## chooses (the caller documents them).
##
## ---- Sign convention ----
##   error  e = setpoint - measurement           (positive when the measurement is BELOW the setpoint)
##   output u = Kp e + Ki I - Kd dm/dt, clamped to [output_min, output_max]
## A positive output is meant to push the measurement UP; the caller maps it onto its actuator with that sign.
##
## ---- Units (all in the caller's units; E = unit of the error, U = unit of the output, s = seconds) ----
##   Kp  U/E       Ki  U/(E s)       Kd  U s/E       integral I  E s       derivative term  U
##
## ---- Update timing ----
## update(measurement, dt) must be called ONCE per FIXED physics step with that step's dt, never per render frame (the caller owns the
## cadence; the controller never reads a clock). dt must be finite and > 0. Nothing here allocates.
##
## ---- Derivative: on the MEASUREMENT ----
## D = -Kd (m_k - m_{k-1}) / dt. Differentiating the measurement instead of the error means a setpoint change cannot produce a derivative
## spike (the measurement is continuous). FIRST UPDATE after construction, reset(), enabling, or after an invalid input: there is no previous
## measurement, so the derivative term is exactly 0 and the measurement is stored (no derivative kick).
##
## ---- Integral, saturation and anti-windup ----
## Integral state I (E s) is accumulated with rectangular integration I += e dt. Two measures keep it bounded:
##  (1) CONDITIONAL INTEGRATION: the new sample is NOT accumulated while the output is saturated and the error would push further into
##      the saturated limit (u_unsat > output_max and e > 0, or u_unsat < output_min and e < 0); an error that drives the output back
##      inside the range is still integrated, so the controller leaves saturation without overshooting the wind-up.
##  (2) CLAMPING: the integral contribution Ki I is always limited to [output_min, output_max] (i.e. I is limited to those bounds / Ki).
## With Ki = 0 the integral state stays exactly 0. The output itself is always clamped to [output_min, output_max]; `saturation` reports
## -1 (at the minimum), +1 (at the maximum) or 0.
##
## ---- Enable / disable / reset ----
## A disabled controller does nothing: update() returns 0.0 and changes no state (no integration, no update count). set_enabled() in either
## direction and reset() clear the integral, the previous-measurement memory and every diagnostic (the configuration, i.e. gains, limits and
## setpoint, is kept). Changing the setpoint does not reset anything (the output stays bounded by the clamp and the derivative is on the
## measurement); changing a gain keeps the state, the clamp (2) re-bounds the integral at the next update.
##
## ---- Invalid input ----
## A non-finite setpoint/measurement, a dt that is not finite or <= 0, an invalid configuration (validate()) or a non-finite intermediate
## result makes update() return 0.0 with `valid_last = false`, `invalid_count` incremented, `last_reason` set, the integral kept (never
## poisoned) and the previous-measurement memory dropped (the next valid update starts without a derivative kick). Nothing is clamped
## silently into a plausible command: callers read `valid_last` and decide (the motorcycle steering mode releases its motor).
##
## ---- Determinism ----
## Pure function of the configuration and of the sequence of (measurement, dt) pairs; no hidden state, no randomness, no clock.

var kp: float = 0.0
var ki: float = 0.0
var kd: float = 0.0
var setpoint: float = 0.0
var output_min: float = -1.0
var output_max: float = 1.0

var enabled: bool = false

## Diagnostics (read-only for callers).
var measurement: float = 0.0
var error: float = 0.0
var integral: float = 0.0
var p_term: float = 0.0
var i_term: float = 0.0
var d_term: float = 0.0
var unsaturated_output: float = 0.0
var output: float = 0.0
var saturation: int = 0
var valid_last: bool = true
var last_reason: String = ""
var update_count: int = 0
var invalid_count: int = 0

var _has_previous: bool = false
var _previous_measurement: float = 0.0

# Checkpoint (rollback of one update, for a step that the world aborted). Scalars only: no allocation.
var _cp_valid: bool = false
var _cp_integral: float = 0.0
var _cp_has_previous: bool = false
var _cp_previous_measurement: float = 0.0
var _cp_measurement: float = 0.0
var _cp_error: float = 0.0
var _cp_p: float = 0.0
var _cp_i: float = 0.0
var _cp_d: float = 0.0
var _cp_unsat: float = 0.0
var _cp_output: float = 0.0
var _cp_saturation: int = 0
var _cp_valid_last: bool = true
var _cp_reason: String = ""
var _cp_updates: int = 0
var _cp_invalid: int = 0


func _init(p_kp: float = 0.0, p_ki: float = 0.0, p_kd: float = 0.0, p_min: float = -1.0, p_max: float = 1.0) -> void:
	kp = p_kp
	ki = p_ki
	kd = p_kd
	output_min = p_min
	output_max = p_max


## One message per violated rule; empty = valid. Gains must be finite and >= 0, the limits finite with output_min < output_max, the
## setpoint finite.
func validate() -> PackedStringArray:
	var errors: PackedStringArray = PackedStringArray()
	for pair in [["kp", kp], ["ki", ki], ["kd", kd]]:
		if not (is_finite(pair[1]) and pair[1] >= 0.0):
			errors.append("pid: %s must be finite and >= 0 (got %s)" % [pair[0], pair[1]])
	if not (is_finite(output_min) and is_finite(output_max) and output_min < output_max):
		errors.append("pid: output limits must be finite with output_min < output_max (got %s, %s)" % [output_min, output_max])
	if not is_finite(setpoint):
		errors.append("pid: setpoint must be finite (got %s)" % setpoint)
	return errors


## Validated setters: false (nothing changed) for an invalid value.
func set_gains(p_kp: float, p_ki: float, p_kd: float) -> bool:
	for g in [p_kp, p_ki, p_kd]:
		if not (is_finite(g) and g >= 0.0):
			return false
	kp = p_kp
	ki = p_ki
	kd = p_kd
	return true


func set_output_limits(p_min: float, p_max: float) -> bool:
	if not (is_finite(p_min) and is_finite(p_max) and p_min < p_max):
		return false
	output_min = p_min
	output_max = p_max
	return true


func set_setpoint(p_setpoint: float) -> bool:
	if not is_finite(p_setpoint):
		return false
	setpoint = p_setpoint
	return true


## Enabling or disabling clears the state (see header). Setting the state it already has changes nothing.
func set_enabled(p_enabled: bool) -> void:
	if p_enabled == enabled:
		return
	enabled = p_enabled
	reset()


## Clears the integral, the previous-measurement memory and the diagnostics; keeps the configuration and the enabled flag.
func reset() -> void:
	integral = 0.0
	_has_previous = false
	_previous_measurement = 0.0
	measurement = 0.0
	error = 0.0
	p_term = 0.0
	i_term = 0.0
	d_term = 0.0
	unsaturated_output = 0.0
	output = 0.0
	saturation = 0
	valid_last = true
	last_reason = ""
	update_count = 0
	invalid_count = 0
	_cp_valid = false


## True when the derivative of the next update is initialised without a previous measurement.
func has_previous_measurement() -> bool:
	return _has_previous


## Saves the state that update() changes, so rollback() can undo exactly one following update.
func checkpoint() -> void:
	_cp_valid = true
	_cp_integral = integral
	_cp_has_previous = _has_previous
	_cp_previous_measurement = _previous_measurement
	_cp_measurement = measurement
	_cp_error = error
	_cp_p = p_term
	_cp_i = i_term
	_cp_d = d_term
	_cp_unsat = unsaturated_output
	_cp_output = output
	_cp_saturation = saturation
	_cp_valid_last = valid_last
	_cp_reason = last_reason
	_cp_updates = update_count
	_cp_invalid = invalid_count


## Restores the state of the last checkpoint() (false when none is held). A checkpoint can be used once.
func rollback() -> bool:
	if not _cp_valid:
		return false
	_cp_valid = false
	integral = _cp_integral
	_has_previous = _cp_has_previous
	_previous_measurement = _cp_previous_measurement
	measurement = _cp_measurement
	error = _cp_error
	p_term = _cp_p
	i_term = _cp_i
	d_term = _cp_d
	unsaturated_output = _cp_unsat
	output = _cp_output
	saturation = _cp_saturation
	valid_last = _cp_valid_last
	last_reason = _cp_reason
	update_count = _cp_updates
	invalid_count = _cp_invalid
	return true


## One fixed-step update (see header). Returns the output (0.0 when disabled or when the input was invalid).
func update(p_measurement: float, dt: float) -> float:
	if not enabled:
		return 0.0
	var reason: String = ""
	if not (is_finite(dt) and dt > 0.0):
		reason = "dt must be finite and > 0 (got %s)" % dt
	elif not is_finite(p_measurement):
		reason = "measurement is not finite (got %s)" % p_measurement
	else:
		var errors: PackedStringArray = validate()
		if not errors.is_empty():
			reason = errors[0]
	if reason != "":
		return _invalid(reason)
	var e: float = setpoint - p_measurement
	var derivative: float = 0.0
	if _has_previous:
		derivative = (p_measurement - _previous_measurement) / dt
	var p: float = kp * e
	var d: float = -kd * derivative
	# Candidate integral with conditional integration (header, measure 1) evaluated against the output the OLD integral gives.
	var i_old: float = ki * integral
	var u_old: float = p + i_old + d
	var new_integral: float = integral
	if ki > 0.0:
		var pushing_up: bool = u_old > output_max and e > 0.0
		var pushing_down: bool = u_old < output_min and e < 0.0
		if not (pushing_up or pushing_down):
			new_integral = integral + e * dt
		# Clamp (measure 2): the contribution Ki I stays inside the output range.
		new_integral = clampf(new_integral, output_min / ki, output_max / ki)
	var i: float = ki * new_integral
	var u: float = p + i + d
	if not (is_finite(e) and is_finite(derivative) and is_finite(p) and is_finite(d) and is_finite(new_integral) and is_finite(i) and is_finite(u)):
		return _invalid("intermediate result is not finite (overflow)")
	integral = new_integral
	_previous_measurement = p_measurement
	_has_previous = true
	measurement = p_measurement
	error = e
	p_term = p
	i_term = i
	d_term = d
	unsaturated_output = u
	output = clampf(u, output_min, output_max)
	saturation = 1 if u >= output_max else (-1 if u <= output_min else 0)
	valid_last = true
	last_reason = ""
	update_count += 1
	return output


func _invalid(reason: String) -> float:
	valid_last = false
	last_reason = reason
	invalid_count += 1
	_has_previous = false
	output = 0.0
	unsaturated_output = 0.0
	p_term = 0.0
	i_term = 0.0
	d_term = 0.0
	saturation = 0
	return 0.0
