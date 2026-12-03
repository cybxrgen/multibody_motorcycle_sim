extends RefCounted
## Validator for the steering-control state of a runtime recording (M2.5.4.5). It reads the JSON Lines file written by RuntimeRecorder (schema
## version 2, content built by MotorcycleTelemetryProbe; field list: TESTING.md, "Runtime performance recorder") and reports whether every telemetry
## sample can be associated with the steering mode that produced it, and whether the recorded steering state is structurally and semantically
## consistent. It is a diagnostics tool: it never touches the simulation, uses only Godot's built-in JSON (no dependency) and has no scene tree
## requirement, so tests call it directly and Tools/validate_steering_jsonl.gd wraps it for the command line.
##
## WHAT IT CHECKS (error codes in brackets; every error carries the 1-based line number of the offending line)
##  1. each line is one valid JSON object [MALFORMED_JSON, NOT_AN_OBJECT, MISSING_TYPE]; the first record is the session record [SESSION_NOT_FIRST]
##     and there is only one [DUPLICATE_SESSION]; nothing follows the end record [RECORD_AFTER_END]; time `t` never decreases [TIME_DECREASES]
##  2. the schema version is the supported one [UNSUPPORTED_SCHEMA]: version 1 recordings carry no steering state, so no sample can be attributed
##  3. the session record describes the steering controller (initial mode, PID configuration) [SESSION_CONTROLLER_MISSING, SESSION_FIELD_INVALID]
##  4. step records are numbered consecutively from 0 [STEP_INDEX]
##  5. every step record has a `steering` key; its value is null only when the step's controls were not evaluated (`inputs_applied` false), never as a
##     substitute for a Disabled sample [STEERING_KEY_MISSING, STEERING_STATE_MISSING, STEERING_STATE_UNEXPECTED]
##  6. the mode is one of disabled / manual / steering_angle [MODE_INVALID]
##  7. the motor representation is consistent: a released motor has null target speed and torque cap, an enabled motor finite numbers, Disabled never
##     enables the motor, Manual enables it exactly when the manual steering input is not 0 with target = input * max rate, Steering angle enables it
##     exactly when the PID update was valid with target = PID output [MOTOR_INCONSISTENT]
##     and an enabled motor's `max_torque` equals the session's configured `controller.steering.max_steering_torque` (the one authority MotorcycleControls
##     sets in Manual and in Steering angle) [TORQUE_CAP_MISMATCH]; that configured value must itself be a finite number > 0 [SESSION_FIELD_INVALID]
##  8. Steering angle records carry the full PID object with finite numbers (when valid), error = setpoint - measurement, and a PID configuration
##     (session snapshot or steering_pid_config event) is known [PID_MISSING, PID_FIELD_INVALID, PID_INCONSISTENT, PID_CONFIG_MISSING]
##  9. Disabled and Manual records carry no PID values (a non-null `pid` there would present stale or inactive PID state as current) [PID_STALE]
## 10. steering_mode_change events: valid, different modes, `previous_mode` equal to the last known mode, `next_step` equal to the index of the next
##     step record in the file, and every step's mode equal to the mode the preceding events and steps imply [TRANSITION_INVALID, TRANSITION_NOOP,
##     TRANSITION_PREVIOUS_MISMATCH, TRANSITION_ORDER, MODE_CHANGE_UNRECORDED]; steering_pid_config events: finite values, min < max, ordered the same way
##     [PID_CONFIG_INVALID, TRANSITION_ORDER]
## 11. a summary states whether the recording contains enough information to associate each telemetry sample with its mode (`attribution_complete`).
## 12. PHASE PROFILING (M2.5.4 Stage D1; ADDITIVE over schema version 2, nothing above changes). The session record's `profiling` object says whether the
##     step records carry a `profile`: absent = a recording made before D1 ("legacy": no profile keys are expected, every earlier check applies unchanged),
##     {enabled: false} = profiling was off, {enabled: true, schema: 1, unit: "us", ...} = every COMPLETED step has a `profile` object and every aborted step
##     has `profile: null` [PROFILING_SESSION_INVALID, PROFILING_CLOCK_INVALID, PROFILING_RESOLUTION_INVALID, PROFILE_MISSING, PROFILE_UNEXPECTED]. A profile must have finite non-negative integer microsecond
##     fields, exactly the nine phases of the session vocabulary, and consistent accounting: the phases add up to `core_us`, `total_us >= core_us` with
##     `unclassified_us = total_us - core_us`, `total_us` equal to the step's `duration_ms` (x 1000), the solver iteration counters equal the session's
##     `simulation.solver_iterations`, class constraint / row counts add up to the solver's, the class times of each solver stage add up to that stage's phase,
##     and the nested tyre sub-phases do not exceed the class time of their wheel's patch [PROFILE_FIELD_INVALID, PROFILE_ACCOUNTING, PROFILE_COUNTER_MISMATCH].
##
## WHAT IT CANNOT ESTABLISH: that the file is a real interactive recording rather than an equally consistent fabricated one; that the recorded numbers
## are physically right (it checks representation, ordering and internal consistency, not the dynamics); that the hinge motor really did what the
## record says (the record is the only evidence); anything about records lost before writing except what the end record's counters state; or that the
## simulation behaved well (no performance or playability judgement).

const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")

const SUPPORTED_SCHEMA: int = 2
const MODES: Array = ["disabled", "manual", "steering_angle"]
const MAX_REPORTED: int = 200  # errors and warnings kept in the report (the counts are exact)
const TOLERANCE: float = 1.0e-9  # relative, for values that went through the JSON text round trip
const TORQUE_TOLERANCE: float = 1.0e-12  # relative, for the torque cap: a constant that the round trip changes by at most ~1e-16, so any real difference is far above this

var _report: Dictionary = {}
var _line: int = 0
var _session_seen: bool = false
var _end_seen: bool = false
var _semantic: bool = true  # false when the schema cannot carry steering state (no per-step checks)
var _expected_mode: String = ""  # the mode implied by the session record, the events and the steps so far ("" = unknown)
var _max_rate: Variant = null
var _max_torque: Variant = null  # the configured steering torque cap (N m) from the session record
var _config_known: bool = false
var _pid_limits: Variant = null
var _last_step: int = -1
var _last_t: float = -1.0
var _profiling: String = "legacy"  # "legacy" (no profiling object), "off", "on", or "invalid" (the profiling object is unusable: no step is judged)
var _solver_iterations: Variant = null  # the session's simulation.solver_iterations


## Validates a recording file, reading it line by line. A file that cannot be opened is reported as one FILE_UNREADABLE error.
func validate_file(path: String) -> Dictionary:
	_begin()
	var file: FileAccess = FileAccess.open(path, FileAccess.READ)
	if file == null:
		_error(0, "FILE_UNREADABLE", "cannot open %s (error %d)" % [path, FileAccess.get_open_error()])
		return _finish()
	var number: int = 0
	while not file.eof_reached():
		var text: String = file.get_line()
		if file.eof_reached() and text == "":
			break  # the empty remainder after the final newline is not a line
		number += 1
		_line_text(number, text)
	file.close()
	return _finish()


## Validates the lines of a recording (without line terminators).
func validate_lines(lines: PackedStringArray) -> Dictionary:
	_begin()
	for i in lines.size():
		_line_text(i + 1, lines[i])
	return _finish()


## Human-readable summary of a report (the CLI's default output).
static func format_report(report: Dictionary) -> String:
	var out: PackedStringArray = PackedStringArray()
	out.append("RESULT: %s" % ("PASS" if report.ok else "FAIL"))
	out.append("lines: %d   schema_version: %s" % [report.lines, str(report.schema_version) if report.schema_version != null else "unknown"])
	out.append("record types: %s" % JSON.stringify(report.record_types))
	out.append("telemetry samples (step records): %d" % report.telemetry_samples)
	out.append("steering mode transitions: %d   pid config events: %d" % [report.mode_transitions, report.pid_config_events])
	out.append("steering modes seen (samples per mode): %s" % JSON.stringify(report.modes_seen))
	out.append("samples without steering state (controls not evaluated): %d" % report.samples_without_steering_state)
	out.append("attribution complete (every sample has a recorded mode): %s" % ("yes" if report.attribution_complete else "no"))
	out.append("git commit: %s" % (str(report.git_commit) if report.git_commit != null else "not recorded"))
	out.append("phase profiling: %s   profiled steps: %d   aborted steps without a profile: %d" % [report.profiling, report.profiled_steps, report.unprofiled_aborted_steps])
	out.append("errors: %d   warnings: %d" % [report.error_count, report.warning_count])
	for e in report.errors:
		out.append("  ERROR line %d [%s] %s" % [e.line, e.code, e.message])
	for w in report.warnings:
		out.append("  WARNING line %d [%s] %s" % [w.line, w.code, w.message])
	if report.error_count > report.errors.size():
		out.append("  ... %d more errors not listed" % (report.error_count - report.errors.size()))
	return "\n".join(out)


func _begin() -> void:
	_report = {"ok": false, "lines": 0, "schema_version": null, "record_types": {}, "event_kinds": {}, "telemetry_samples": 0, "mode_transitions": 0,
		"pid_config_events": 0, "modes_seen": {}, "samples_with_mode": 0, "samples_without_steering_state": 0, "attribution_complete": false,
		"profiling": "legacy", "profiled_steps": 0, "unprofiled_aborted_steps": 0, "git_commit": null,
		"error_count": 0, "warning_count": 0, "errors": [], "warnings": []}
	_line = 0
	_session_seen = false
	_end_seen = false
	_semantic = true
	_expected_mode = ""
	_max_rate = null
	_max_torque = null
	_config_known = false
	_pid_limits = null
	_last_step = -1
	_last_t = -1.0
	_profiling = "legacy"
	_solver_iterations = null


func _finish() -> Dictionary:
	if _report.lines > 0 and _session_seen and not _end_seen:
		_warning(_report.lines, "NO_END_RECORD", "the recording has no end record (not stopped cleanly, or truncated); samples after the last flush may be missing")
	if _report.lines == 0 and _report.error_count == 0:
		_error(0, "EMPTY_FILE", "the file has no lines")
	var steps: int = _report.telemetry_samples
	_report["attribution_complete"] = _report.error_count == 0 and _semantic and steps > 0 and _report.samples_with_mode == steps
	_report["ok"] = _report.error_count == 0
	return _report


func _error(line: int, code: String, message: String) -> void:
	_report.error_count += 1
	if _report.errors.size() < MAX_REPORTED:
		_report.errors.append({"line": line, "code": code, "message": message})


func _warning(line: int, code: String, message: String) -> void:
	_report.warning_count += 1
	if _report.warnings.size() < MAX_REPORTED:
		_report.warnings.append({"line": line, "code": code, "message": message})


static func _is_number(v: Variant) -> bool:
	return (typeof(v) == TYPE_FLOAT or typeof(v) == TYPE_INT) and is_finite(float(v))


static func _is_index(v: Variant) -> bool:
	return _is_number(v) and floorf(float(v)) == float(v) and float(v) >= 0.0


static func _close(a: float, b: float) -> bool:
	return absf(a - b) <= TOLERANCE * maxf(1.0, maxf(absf(a), absf(b)))


func _line_text(number: int, text: String) -> void:
	_line = number
	_report.lines = number
	var json: JSON = JSON.new()
	if json.parse(text) != OK:
		_error(number, "MALFORMED_JSON", "not valid JSON (%s)" % json.get_error_message())
		return
	if not (json.data is Dictionary):
		_error(number, "NOT_AN_OBJECT", "the line is valid JSON but not an object")
		return
	var rec: Dictionary = json.data
	if not (rec.get("type") is String):
		_error(number, "MISSING_TYPE", "the record has no string `type`")
		return
	var type: String = rec.type
	_report.record_types[type] = int(_report.record_types.get(type, 0)) + 1
	if _end_seen:
		_error(number, "RECORD_AFTER_END", "a %s record follows the end record" % type)
	if number == 1 and type != "session":
		_error(number, "SESSION_NOT_FIRST", "the first record is `%s`, not the session record" % type)
	if rec.has("t") and _is_number(rec.t):
		if float(rec.t) < _last_t:
			_error(number, "TIME_DECREASES", "t=%s is earlier than the previous record's %s" % [rec.t, _last_t])
		_last_t = maxf(_last_t, float(rec.t))
	match type:
		"session":
			_session(number, rec)
		"step":
			_step(number, rec)
		"event":
			_event(number, rec)
		"end":
			_end_seen = true


func _session(number: int, rec: Dictionary) -> void:
	if _session_seen:
		_error(number, "DUPLICATE_SESSION", "a second session record")
		return
	_session_seen = true
	var version: Variant = rec.get("schema_version")
	if _is_index(version):
		_report.schema_version = int(version)
	if _report.schema_version != SUPPORTED_SCHEMA:
		_semantic = false
		_error(number, "UNSUPPORTED_SCHEMA", "schema_version is %s; only version %d recordings carry the steering state, so no sample can be attributed to a steering mode" % [str(version), SUPPORTED_SCHEMA])
		return
	_session_profiling(number, rec)
	var commit: Variant = rec.get("git_commit")
	if commit is String and commit != "":
		_report.git_commit = commit
	var simulation: Variant = rec.get("simulation")
	if simulation is Dictionary and _is_index(simulation.get("solver_iterations")):
		_solver_iterations = int(simulation.solver_iterations)
	var controller: Variant = rec.get("controller")
	var steering: Variant = controller.get("steering") if controller is Dictionary else null
	if not (steering is Dictionary):
		_error(number, "SESSION_CONTROLLER_MISSING", "the session record has no controller.steering description (the initial mode is unknown)")
		return
	var initial: Variant = steering.get("initial_mode")
	if initial is String and MODES.has(initial):
		_expected_mode = initial
	else:
		_error(number, "SESSION_FIELD_INVALID", "controller.steering.initial_mode is %s, not one of %s" % [JSON.stringify(initial), MODES])
	if _is_number(steering.get("max_steering_rate")) and float(steering.max_steering_rate) > 0.0:
		_max_rate = float(steering.max_steering_rate)
	else:
		_error(number, "SESSION_FIELD_INVALID", "controller.steering.max_steering_rate must be a finite number > 0")
	if _is_number(steering.get("max_steering_torque")) and float(steering.max_steering_torque) > 0.0:
		_max_torque = float(steering.max_steering_torque)
	else:
		_error(number, "SESSION_FIELD_INVALID", "controller.steering.max_steering_torque must be a finite number > 0 (it is the reference for every motor torque cap)")
	var pid: Variant = steering.get("pid")
	if pid is Dictionary:
		if _pid_config_valid(pid):
			_config_known = true
			_pid_limits = [float(pid.output_min), float(pid.output_max)]
		else:
			_error(number, "SESSION_FIELD_INVALID", "controller.steering.pid is not a valid PID configuration (kp, ki, kd, output_min < output_max)")
	else:
		_error(number, "SESSION_FIELD_INVALID", "controller.steering.pid is missing")


static func _pid_config_valid(pid: Dictionary) -> bool:
	for key in ["kp", "ki", "kd", "output_min", "output_max"]:
		if not _is_number(pid.get(key)):
			return false
	return float(pid.output_min) < float(pid.output_max)


func _step(number: int, rec: Dictionary) -> void:
	_report.telemetry_samples += 1
	var index: Variant = rec.get("step")
	if not _is_index(index) or int(index) != _last_step + 1:
		_error(number, "STEP_INDEX", "step index is %s, expected %d" % [JSON.stringify(index), _last_step + 1])
	if _is_index(index):
		_last_step = int(index)
	else:
		_last_step += 1
	if not _semantic:
		return
	_check_profile(number, rec)
	if not rec.has("steering"):
		_error(number, "STEERING_KEY_MISSING", "the step record has no `steering` key (schema %d writes it in every step record)" % SUPPORTED_SCHEMA)
		return
	var applied: bool = rec.get("inputs_applied") == true
	var steering: Variant = rec.steering
	if steering == null:
		if applied:
			_error(number, "STEERING_STATE_MISSING", "inputs_applied is true but the steering state is null: this sample has no recorded mode")
		else:
			_report.samples_without_steering_state += 1
		return
	if not (steering is Dictionary):
		_error(number, "STEERING_STATE_MISSING", "`steering` is neither null nor an object")
		return
	if not applied:
		_error(number, "STEERING_STATE_UNEXPECTED", "a steering state is recorded although inputs_applied is not true")
	var mode: Variant = steering.get("mode")
	if not (mode is String) or not MODES.has(mode):
		_error(number, "MODE_INVALID", "steering.mode is %s, not one of %s" % [JSON.stringify(mode), MODES])
		return
	_report.samples_with_mode += 1
	_report.modes_seen[mode] = int(_report.modes_seen.get(mode, 0)) + 1
	if _expected_mode != "" and mode != _expected_mode:
		_error(number, "MODE_CHANGE_UNRECORDED", "the step records mode %s but the last known mode is %s and no steering_mode_change event lies between" % [mode, _expected_mode])
	_expected_mode = mode
	var motor_ok: bool = _check_motor(number, steering.get("motor"), int(index) if _is_index(index) else _last_step)
	_check_pid(number, mode, steering, rec, motor_ok)


## Returns true when the motor object is structurally valid (the mode-specific checks need it).
func _check_motor(number: int, motor: Variant, step_index: int) -> bool:
	if not (motor is Dictionary) or typeof(motor.get("enabled")) != TYPE_BOOL:
		_error(number, "MOTOR_INCONSISTENT", "steering.motor must be an object with a boolean `enabled`")
		return false
	if motor.enabled:
		if not _is_number(motor.get("target_speed")) or not _is_number(motor.get("max_torque")) or float(motor.max_torque) <= 0.0:
			_error(number, "MOTOR_INCONSISTENT", "the motor is enabled but target_speed / max_torque are not finite numbers with max_torque > 0")
			return false
		# an enabled motor must carry the configured authority; a positive but wrong cap would otherwise pass (a released motor has no cap to compare)
		if _max_torque != null and absf(float(motor.max_torque) - float(_max_torque)) > TORQUE_TOLERANCE * maxf(1.0, absf(float(_max_torque))):
			_error(number, "TORQUE_CAP_MISMATCH", "step %d: the enabled motor's max_torque is %s N m but the session configures max_steering_torque %s N m" % [step_index, motor.max_torque, _max_torque])
			# no early return: the motor object is structurally valid, so the mode-specific checks below still run on this step
	elif motor.get("target_speed") != null or motor.get("max_torque") != null:
		_error(number, "MOTOR_INCONSISTENT", "the motor is released but target_speed / max_torque are not null (a released motor has no command)")
		return false
	return true


func _check_pid(number: int, mode: String, steering: Dictionary, rec: Dictionary, motor_ok: bool) -> void:
	if not steering.has("pid"):
		_error(number, "PID_MISSING", "steering.pid is absent (it must be null outside steering_angle mode and an object inside it)")
		return
	var pid: Variant = steering.pid
	var motor: Variant = steering.get("motor")
	var enabled: bool = motor_ok and motor.enabled
	match mode:
		"disabled":
			if pid != null:
				_error(number, "PID_STALE", "disabled mode records PID values (the PID is off in this mode)")
			if enabled:
				_error(number, "MOTOR_INCONSISTENT", "disabled mode with an enabled steering motor (nobody commands it in this mode)")
		"manual":
			if pid != null:
				_error(number, "PID_STALE", "manual mode records PID values (the PID is idle in this mode)")
			var inputs: Variant = rec.get("inputs")
			if motor_ok and inputs is Dictionary and _is_number(inputs.get("steering")):
				var s: float = float(inputs.steering)
				if enabled != (s != 0.0):
					_error(number, "MOTOR_INCONSISTENT", "manual mode: motor enabled=%s but the manual steering input is %s (enabled exactly when the input is not 0)" % [enabled, s])
				elif enabled and _max_rate != null and not _close(float(motor.target_speed), s * float(_max_rate)):
					_error(number, "MOTOR_INCONSISTENT", "manual mode: motor target %s differs from steering input * max steering rate (%s)" % [motor.target_speed, s * float(_max_rate)])
		"steering_angle":
			if not _config_known:
				_error(number, "PID_CONFIG_MISSING", "steering_angle sample but no PID configuration (session snapshot or steering_pid_config event) precedes it")
			if not (pid is Dictionary):
				_error(number, "PID_MISSING", "steering_angle mode without a PID object")
				return
			# JSON numbers parse as floats and `0.0 in [-1, 0, 1]` is false in GDScript, so the saturation is compared as a float
			if typeof(pid.get("valid")) != TYPE_BOOL or not _is_number(pid.get("saturation")) or not [-1.0, 0.0, 1.0].has(float(pid.saturation)):
				_error(number, "PID_FIELD_INVALID", "pid.valid must be boolean and pid.saturation -1, 0 or 1")
				return
			if pid.valid:
				for key in ["setpoint", "measurement", "error", "output", "unsaturated_output"]:
					if not _is_number(pid.get(key)):
						_error(number, "PID_FIELD_INVALID", "pid.%s is %s although the PID update was valid (finite number required)" % [key, JSON.stringify(pid.get(key))])
						return
				if not _close(float(pid.error), float(pid.setpoint) - float(pid.measurement)):
					_error(number, "PID_INCONSISTENT", "pid.error %s != setpoint - measurement (%s)" % [pid.error, float(pid.setpoint) - float(pid.measurement)])
				if _pid_limits != null and (float(pid.output) < _pid_limits[0] - TOLERANCE or float(pid.output) > _pid_limits[1] + TOLERANCE):
					_error(number, "PID_INCONSISTENT", "pid.output %s lies outside the configured output limits %s" % [pid.output, _pid_limits])
			if motor_ok:
				if enabled != pid.valid:
					_error(number, "MOTOR_INCONSISTENT", "steering_angle mode: motor enabled=%s but the PID update valid=%s (the motor is commanded exactly when the update is valid)" % [enabled, pid.valid])
				elif enabled and pid.valid and not _close(float(motor.target_speed), float(pid.output)):
					_error(number, "MOTOR_INCONSISTENT", "steering_angle mode: motor target %s differs from the PID output %s" % [motor.target_speed, pid.output])


func _event(number: int, rec: Dictionary) -> void:
	var kind: Variant = rec.get("event")
	if not (kind is String):
		_error(number, "MISSING_TYPE", "an event record without a string `event`")
		return
	_report.event_kinds[kind] = int(_report.event_kinds.get(kind, 0)) + 1
	if not _semantic:
		return
	match kind:
		"steering_mode_change":
			_mode_change(number, rec)
		"steering_pid_config":
			_pid_config(number, rec)


func _next_step_ok(number: int, rec: Dictionary, kind: String) -> void:
	var next_step: Variant = rec.get("next_step")
	if not _is_index(next_step) or int(next_step) != _last_step + 1:
		_error(number, "TRANSITION_ORDER", "%s has next_step=%s but %d step records precede it, so the next step record has index %d" % [kind, JSON.stringify(next_step), _last_step + 1, _last_step + 1])


func _mode_change(number: int, rec: Dictionary) -> void:
	var previous: Variant = rec.get("previous_mode")
	var new_mode: Variant = rec.get("new_mode")
	if not (previous is String and MODES.has(previous)) or not (new_mode is String and MODES.has(new_mode)):
		_error(number, "TRANSITION_INVALID", "previous_mode / new_mode must each be one of %s (got %s -> %s)" % [MODES, JSON.stringify(previous), JSON.stringify(new_mode)])
		return
	_report.mode_transitions += 1
	_next_step_ok(number, rec, "steering_mode_change")
	if previous == new_mode:
		_error(number, "TRANSITION_NOOP", "a transition from %s to the same mode (repeated selection must not create a transition)" % previous)
	if _expected_mode != "" and previous != _expected_mode:
		_error(number, "TRANSITION_PREVIOUS_MISMATCH", "previous_mode is %s but the last known mode is %s" % [previous, _expected_mode])
	_expected_mode = new_mode


func _pid_config(number: int, rec: Dictionary) -> void:
	_report.pid_config_events += 1
	_next_step_ok(number, rec, "steering_pid_config")
	if not _pid_config_valid(rec):
		_error(number, "PID_CONFIG_INVALID", "steering_pid_config needs finite kp, ki, kd and output_min < output_max")
		return
	_config_known = true
	_pid_limits = [float(rec.output_min), float(rec.output_max)]


# --- phase profiling (M2.5.4 Stage D1) ---

func _session_profiling(number: int, rec: Dictionary) -> void:
	if not rec.has("profiling"):
		_profiling = "legacy"
		return
	var profiling: Variant = rec.profiling
	if not (profiling is Dictionary) or not (profiling.get("enabled") is bool):
		_error(number, "PROFILING_SESSION_INVALID", "`profiling` must be an object with a boolean `enabled`")
		_profiling = "invalid"
		_report.profiling = "invalid"
		return
	if not profiling.enabled:
		_profiling = "off"
		_report.profiling = "disabled"
		return
	var problems: PackedStringArray = PackedStringArray()
	var schema: Variant = profiling.get("schema")  # type-guarded comparisons: a malformed value must produce a diagnostic, never a type error
	if not (_is_number(schema) and float(schema) == float(StepProfiler.PROFILE_SCHEMA)):
		problems.append("schema is %s, only %d is supported" % [JSON.stringify(profiling.get("schema")), StepProfiler.PROFILE_SCHEMA])
	if not (profiling.get("unit") is String and profiling.get("unit") == "us"):
		problems.append("unit is %s, expected \"us\"" % JSON.stringify(profiling.get("unit")))
	var clock_ok: bool = true
	if not profiling.has("clock"):
		_error(number, "PROFILING_CLOCK_INVALID", "profiling is enabled but `clock` is missing (expected %s)" % JSON.stringify(StepProfiler.CLOCK_ID))
		clock_ok = false
	elif not (profiling.clock is String and profiling.clock == StepProfiler.CLOCK_ID):
		_error(number, "PROFILING_CLOCK_INVALID", "profiling.clock is %s, expected %s (the only supported timing source)" % [JSON.stringify(profiling.clock), JSON.stringify(StepProfiler.CLOCK_ID)])
		clock_ok = false
	var resolution_ok: bool = true
	if not profiling.has("resolution_us"):
		_error(number, "PROFILING_RESOLUTION_INVALID", "profiling is enabled but `resolution_us` is missing (expected a positive integer number of microseconds, %d for the documented clock)" % StepProfiler.RESOLUTION_US)
		resolution_ok = false
	elif not _is_index(profiling.resolution_us) or int(profiling.resolution_us) < 1:
		_error(number, "PROFILING_RESOLUTION_INVALID", "profiling.resolution_us is %s, expected a finite positive integer number of microseconds" % JSON.stringify(profiling.resolution_us))
		resolution_ok = false
	elif int(profiling.resolution_us) != StepProfiler.RESOLUTION_US:
		_error(number, "PROFILING_RESOLUTION_INVALID", "profiling.resolution_us is %s, but the documented clock resolves %d us" % [JSON.stringify(profiling.resolution_us), StepProfiler.RESOLUTION_US])
		resolution_ok = false
	for key in ["phases", "classes", "stages", "tire_fields", "wheels"]:
		var expected: Array = {"phases": StepProfiler.PHASE_NAMES, "classes": StepProfiler.CLASS_NAMES, "stages": StepProfiler.STAGE_NAMES,
				"tire_fields": StepProfiler.TIRE_FIELD_NAMES, "wheels": StepProfiler.WHEEL_NAMES}[key]
		if JSON.stringify(profiling.get(key)) != JSON.stringify(expected):
			problems.append("%s is %s, expected %s" % [key, JSON.stringify(profiling.get(key)), JSON.stringify(expected)])
	if not problems.is_empty() or not clock_ok or not resolution_ok:
		if not problems.is_empty():
			_error(number, "PROFILING_SESSION_INVALID", "profiling is enabled but its description is unusable: " + "; ".join(problems))
		_profiling = "invalid"
		_report.profiling = "invalid"
		return
	_profiling = "on"
	_report.profiling = "enabled"


func _check_profile(number: int, rec: Dictionary) -> void:
	if _profiling == "invalid":
		return
	if _profiling != "on":
		if rec.has("profile"):
			_error(number, "PROFILE_UNEXPECTED", "the step has a `profile` although the session record %s phase profiling (it would present timing that was never measured)" % ("does not describe" if _profiling == "legacy" else "says it is off for"))
		return
	var completed: bool = rec.get("completed") == true
	if not rec.has("profile"):
		_error(number, "PROFILE_MISSING", "profiling is enabled but the step record has no `profile` key")
		return
	var profile: Variant = rec.profile
	if profile == null:
		if completed:
			_error(number, "PROFILE_MISSING", "a completed step has `profile: null` (only an aborted step may have none)")
		else:
			_report.unprofiled_aborted_steps += 1
		return
	if not completed:
		_error(number, "PROFILE_UNEXPECTED", "an aborted step carries a profile (its accumulators are partial; it must be null)")
	if not (profile is Dictionary):
		_error(number, "PROFILE_FIELD_INVALID", "`profile` is neither null nor an object")
		return
	_report.profiled_steps += 1
	var total: int = _prof_int(number, profile, "total_us", "profile")
	var core: int = _prof_int(number, profile, "core_us", "profile")
	var unclassified: int = _prof_int(number, profile, "unclassified_us", "profile")
	var phases: Dictionary = _prof_phases(number, profile)
	var phase_sum: int = 0
	var phases_ok: bool = not phases.is_empty()
	for name in phases:
		phase_sum += int(phases[name])
	if phases_ok and core >= 0 and phase_sum != core:
		_error(number, "PROFILE_ACCOUNTING", "the phases add up to %d us but core_us is %d us" % [phase_sum, core])
	if total >= 0 and core >= 0:
		if total < core:
			_error(number, "PROFILE_ACCOUNTING", "total_us (%d) is smaller than core_us (%d): the step interval cannot be shorter than its core" % [total, core])
		elif unclassified >= 0 and unclassified != total - core:
			_error(number, "PROFILE_ACCOUNTING", "unclassified_us is %d but total_us - core_us is %d" % [unclassified, total - core])
		var duration: Variant = rec.get("duration_ms")
		if _is_number(duration) and absf(float(duration) * 1000.0 - float(total)) > 1.0e-6 * maxf(1.0, float(total)):
			_error(number, "PROFILE_ACCOUNTING", "total_us (%d) does not equal duration_ms x 1000 (%s)" % [total, str(float(duration) * 1000.0)])
	var solver: Variant = profile.get("solver")
	var constraints: int = -1
	var rows: int = -1
	if solver is Dictionary:
		constraints = _prof_int(number, solver, "constraints", "profile.solver")
		rows = _prof_int(number, solver, "rows", "profile.solver")
		var physical: int = _prof_int(number, solver, "physical_iterations", "profile.solver")
		var split: int = _prof_int(number, solver, "split_iterations", "profile.solver")
		if _solver_iterations != null and completed:
			if physical >= 0 and physical != _solver_iterations:
				_error(number, "PROFILE_COUNTER_MISMATCH", "physical_iterations is %d but the session's solver_iterations is %d" % [physical, _solver_iterations])
			if split >= 0 and split != _solver_iterations:
				_error(number, "PROFILE_COUNTER_MISMATCH", "split_iterations is %d but the session's solver_iterations is %d" % [split, _solver_iterations])
	else:
		_error(number, "PROFILE_FIELD_INVALID", "profile.solver is missing or not an object")
	var class_sums: Dictionary = _prof_classes(number, profile, phases, constraints, rows)
	_prof_tire(number, profile, class_sums)


## A finite, non-negative integer field; -1 (after reporting) when it is not.
func _prof_int(number: int, container: Dictionary, key: String, path: String) -> int:
	var value: Variant = container.get(key)
	if not _is_index(value):
		_error(number, "PROFILE_FIELD_INVALID", "%s.%s is %s, not a finite non-negative integer" % [path, key, JSON.stringify(value)])
		return -1
	return int(value)


## The nine phases as {name: us}, or {} (after reporting) when the object is missing, incomplete, has an extra key or an invalid value.
func _prof_phases(number: int, profile: Dictionary) -> Dictionary:
	var phases: Variant = profile.get("phases_us")
	if not (phases is Dictionary):
		_error(number, "PROFILE_FIELD_INVALID", "profile.phases_us is missing or not an object")
		return {}
	var out: Dictionary = {}
	var ok: bool = true
	for name in StepProfiler.PHASE_NAMES:
		var value: int = _prof_int(number, phases, name, "profile.phases_us")
		if value < 0:
			ok = false
		out[name] = value
	for key in phases:
		if not StepProfiler.PHASE_NAMES.has(key):
			_error(number, "PROFILE_FIELD_INVALID", "profile.phases_us has an unknown phase `%s`" % str(key))
			ok = false
	return out if ok else {}


## Checks every present class; returns {class name: its entry} (valid entries only) for the cross-checks of the tyre block.
func _prof_classes(number: int, profile: Dictionary, phases: Dictionary, constraints: int, rows: int) -> Dictionary:
	var classes: Variant = profile.get("classes")
	var valid: Dictionary = {}
	if not (classes is Dictionary):
		_error(number, "PROFILE_FIELD_INVALID", "profile.classes is missing or not an object")
		return valid
	var sum_constraints: int = 0
	var sum_rows: int = 0
	var stage_sums: Dictionary = {}
	for stage in StepProfiler.STAGE_NAMES:
		stage_sums[stage] = 0
	var all_ok: bool = true
	for name in classes:
		var entry: Variant = classes[name]
		if not StepProfiler.CLASS_NAMES.has(name) or not (entry is Dictionary):
			_error(number, "PROFILE_FIELD_INVALID", "profile.classes has an unknown class or a non-object entry: `%s`" % str(name))
			all_ok = false
			continue
		var path: String = "profile.classes." + str(name)
		var n: int = _prof_int(number, entry, "constraints", path)
		var r: int = _prof_int(number, entry, "rows", path)
		var entry_ok: bool = n >= 0 and r >= 0
		for stage in StepProfiler.STAGE_NAMES:
			var us: int = _prof_int(number, entry, stage + "_us", path)
			if us < 0:
				entry_ok = false
			else:
				stage_sums[stage] += us
		if entry_ok:
			sum_constraints += n
			sum_rows += r
			valid[name] = entry
		else:
			all_ok = false
	if not all_ok:
		return valid
	if constraints >= 0 and sum_constraints != constraints:
		_error(number, "PROFILE_ACCOUNTING", "the class constraint counts add up to %d but solver.constraints is %d" % [sum_constraints, constraints])
	if rows >= 0 and sum_rows != rows:
		_error(number, "PROFILE_ACCOUNTING", "the class row counts add up to %d but solver.rows is %d" % [sum_rows, rows])
	if not phases.is_empty() and sum_constraints > 0:
		for stage in StepProfiler.STAGE_NAMES:
			var phase_name: String = "solver_" + stage
			if int(stage_sums[stage]) != int(phases[phase_name]):
				_error(number, "PROFILE_ACCOUNTING", "the class %s times add up to %d us but phases_us.%s is %d us" % [stage, stage_sums[stage], phase_name, phases[phase_name]])
	return valid


func _prof_tire(number: int, profile: Dictionary, classes: Dictionary) -> void:
	var tire: Variant = profile.get("tire")
	if not (tire is Dictionary):
		_error(number, "PROFILE_FIELD_INVALID", "profile.tire is missing or not an object")
		return
	for wheel in tire:
		var entry: Variant = tire[wheel]
		if not StepProfiler.WHEEL_NAMES.has(wheel) or not (entry is Dictionary):
			_error(number, "PROFILE_FIELD_INVALID", "profile.tire has an unknown wheel or a non-object entry: `%s`" % str(wheel))
			continue
		var path: String = "profile.tire." + str(wheel)
		var active: int = _prof_int(number, entry, "active_rows", path)
		var values: Dictionary = {}
		var ok: bool = active >= 0
		for field in StepProfiler.TIRE_FIELD_NAMES:
			var us: int = _prof_int(number, entry, field + "_us", path)
			if us < 0:
				ok = false
			values[field] = us
		if not ok:
			continue
		var class_name_: String = "tire_patch_" + str(wheel)
		if not classes.has(class_name_):
			_error(number, "PROFILE_ACCOUNTING", "%s has timings but the step has no %s constraint class entry" % [path, class_name_])
			continue
		var cls: Dictionary = classes[class_name_]
		var prepare_nested: int = int(values.sampling) + int(values.row_build) + int(values.row_prepare) + int(values.tire_prepare)
		var physical_nested: int = int(values.normal_rows) + int(values.aggregate) + int(values.tangential)
		if prepare_nested > int(cls.prepare_us):
			_error(number, "PROFILE_ACCOUNTING", "%s prepare sub-phases add up to %d us, more than the %s prepare time %d us they are nested in" % [path, prepare_nested, class_name_, cls.prepare_us])
		if physical_nested > int(cls.physical_us):
			_error(number, "PROFILE_ACCOUNTING", "%s physical sub-phases add up to %d us, more than the %s physical time %d us they are nested in" % [path, physical_nested, class_name_, cls.physical_us])
		if active > int(cls.rows):
			_error(number, "PROFILE_ACCOUNTING", "%s.active_rows (%d) exceeds the %s row count (%d)" % [path, active, class_name_, cls.rows])
