extends "res://Tests/sim_test_case.gd"
## M2.5.4.5: the JSONL steering-state validator (Simulation/Debug/steering_jsonl_validator.gd and its CLI Tools/validate_steering_jsonl.gd).
## The three committed fixtures in Tests/fixtures/ are SYNTHETIC (hand-built, labelled as such inside the file): a valid recording through all three
## modes, one with a truncated line and one with five deliberate semantic defects. They are test inputs, not real interactive recordings. Every
## error code of the validator is also provoked in memory by corrupting exactly one thing in the valid fixture, so each check is shown to fire on its
## own defect and to stay quiet on the untouched fixture. Validation of the real recording that the owner will supply is a separate, later step.

const Validator = preload("res://Simulation/Debug/steering_jsonl_validator.gd")
const FIXTURE_VALID: String = "res://Tests/fixtures/steering_modes_synthetic.jsonl"
const FIXTURE_MALFORMED: String = "res://Tests/fixtures/steering_modes_synthetic_malformed.jsonl"
const FIXTURE_INVALID: String = "res://Tests/fixtures/steering_modes_synthetic_invalid.jsonl"
const CLI: String = "res://Tools/validate_steering_jsonl.gd"

# Record layout of the valid fixture (0-based index = file line - 1): 0 session; steps 0-1 manual; event manual->disabled; steps 2-3 disabled; event
# disabled->manual; steps 4-6 manual (4-5 active, 6 neutral); event manual->steering_angle; steps 7-9 steering_angle (Kp 8); steering_pid_config event
# (Kp 12); steps 10-11 steering_angle (11 saturated); step 12 steering_angle with an INVALID PID update (motor released); event steering_angle->manual;
# step 13 manual; event manual->disabled; steps 14-15 disabled; the end record. Cases address records by step number or event name, not by position.


func fixture_records() -> Array:
	var records: Array = []
	var f: FileAccess = FileAccess.open(FIXTURE_VALID, FileAccess.READ)
	check(f != null, "the valid fixture opens")
	while f != null and not f.eof_reached():
		var line: String = f.get_line()
		if line != "":
			records.append(JSON.parse_string(line))
	return records


func to_lines(records: Array) -> PackedStringArray:
	var out: PackedStringArray = PackedStringArray()
	for r in records:
		out.append(r if r is String else JSON.stringify(r))
	return out


func validate(records: Array) -> Dictionary:
	return Validator.new().validate_lines(to_lines(records))


func codes(report: Dictionary) -> Array:
	return report.errors.map(func(e): return e.code)


func step_of(records: Array, n: int) -> Dictionary:
	return records.filter(func(r): return r is Dictionary and r.type == "step" and int(r.step) == n)[0]


func config_event(records: Array) -> Dictionary:
	return records.filter(func(r): return r is Dictionary and r.type == "event" and r.event == "steering_pid_config")[0]


func event_to(records: Array, new_mode: String) -> Dictionary:
	return records.filter(func(r): return r is Dictionary and r.type == "event" and r.event == "steering_mode_change" and r.new_mode == new_mode)[0]


# ---------------------------------------------------------------- the fixtures


func test_the_valid_synthetic_fixture_passes_and_is_summarized_exactly() -> void:
	var report: Dictionary = Validator.new().validate_file(FIXTURE_VALID)
	check(report.ok and report.error_count == 0 and report.warning_count == 0, "no errors, no warnings: %s" % JSON.stringify(report.errors))
	check(report.lines == 24 and report.schema_version == 2, "24 lines, schema version 2")
	check(report.record_types == {"session": 1, "step": 16, "event": 6, "end": 1}, "record types: %s" % JSON.stringify(report.record_types))
	check(report.telemetry_samples == 16 and report.mode_transitions == 5 and report.pid_config_events == 1, "16 samples, 5 transitions, 1 PID configuration event")
	check(report.modes_seen == {"disabled": 4, "manual": 6, "steering_angle": 6}, "all three modes appear: %s" % JSON.stringify(report.modes_seen))
	check(report.samples_with_mode == 16 and report.samples_without_steering_state == 0 and report.attribution_complete, "every sample is associated with its mode")
	check(Validator.format_report(report).begins_with("RESULT: PASS"), "the text summary starts with RESULT: PASS")


func test_the_malformed_fixture_is_reported_with_its_line_number() -> void:
	var report: Dictionary = Validator.new().validate_file(FIXTURE_MALFORMED)
	check(not report.ok and not report.attribution_complete, "FAIL, attribution not complete")
	var malformed: Array = report.errors.filter(func(e): return e.code == "MALFORMED_JSON")
	check(malformed.size() == 1 and malformed[0].line == 10, "exactly one malformed line, line 10 (got %s)" % JSON.stringify(malformed))
	check(Validator.format_report(report).contains("line 10 [MALFORMED_JSON]"), "the text summary names line 10")


func test_the_semantically_invalid_fixture_fails_with_one_error_per_defect() -> void:
	var report: Dictionary = Validator.new().validate_file(FIXTURE_INVALID)
	check(not report.ok, "FAIL")
	var got: Array = report.errors.map(func(e): return [e.line, e.code])
	var want: Array = [[5, "MOTOR_INCONSISTENT"], [9, "PID_STALE"], [11, "TRANSITION_ORDER"], [13, "PID_MISSING"], [20, "MODE_INVALID"]]
	check(got == want, "errors: %s (want %s)" % [JSON.stringify(got), JSON.stringify(want)])


# ---------------------------------------------------------------- one defect, one error code


func test_each_defect_provokes_its_own_error_code() -> void:
	# [description, the corruption (receives the record array), the code that must appear]
	var cases: Array = [
		["steering null although the controls were applied", func(r): step_of(r, 3)["steering"] = null, "STEERING_STATE_MISSING"],
		["steering key absent", func(r): step_of(r, 3).erase("steering"), "STEERING_KEY_MISSING"],
		["steering present although inputs_applied is false", func(r): step_of(r, 3)["inputs_applied"] = false, "STEERING_STATE_UNEXPECTED"],
		["mode `invalid`", func(r): step_of(r, 3).steering["mode"] = "invalid", "MODE_INVALID"],
		["mode missing", func(r): step_of(r, 3).steering.erase("mode"), "MODE_INVALID"],
		["mode of another vocabulary", func(r): step_of(r, 3).steering["mode"] = "Disabled", "MODE_INVALID"],
		["released motor with misleading zero values", func(r): step_of(r, 0).steering.motor["target_speed"] = 0.0, "MOTOR_INCONSISTENT"],
		["enabled motor without a target speed", func(r): step_of(r, 4).steering.motor["target_speed"] = null, "MOTOR_INCONSISTENT"],
		["motor without an enabled flag", func(r): step_of(r, 4).steering.motor.erase("enabled"), "MOTOR_INCONSISTENT"],
		["disabled mode with an enabled motor", func(r): step_of(r, 2).steering["motor"] = {"enabled": true, "target_speed": 0.3, "max_torque": 40.0}, "MOTOR_INCONSISTENT"],
		["manual input 0.5 but the motor released", func(r): step_of(r, 4).steering["motor"] = {"enabled": false, "target_speed": null, "max_torque": null}, "MOTOR_INCONSISTENT"],
		["manual target not input * max rate", func(r): step_of(r, 4).steering.motor["target_speed"] = 0.9, "MOTOR_INCONSISTENT"],
		["manual neutral input but the motor enabled", func(r): step_of(r, 6).steering["motor"] = {"enabled": true, "target_speed": 0.0, "max_torque": 40.0}, "MOTOR_INCONSISTENT"],
		["steering angle: motor target differs from the PID output", func(r): step_of(r, 7).steering.motor["target_speed"] = 0.5, "MOTOR_INCONSISTENT"],
		["steering angle: invalid PID update with an enabled motor", func(r): step_of(r, 12).steering["motor"] = {"enabled": true, "target_speed": 0.0, "max_torque": 40.0}, "MOTOR_INCONSISTENT"],
		["steering angle without a PID object", func(r): step_of(r, 8).steering["pid"] = null, "PID_MISSING"],
		["pid key absent", func(r): step_of(r, 3).steering.erase("pid"), "PID_MISSING"],
		["steering angle with a null measurement although valid", func(r): step_of(r, 9).steering.pid["measurement"] = null, "PID_FIELD_INVALID"],
		["pid.saturation out of range", func(r): step_of(r, 9).steering.pid["saturation"] = 2, "PID_FIELD_INVALID"],
		["pid.error != setpoint - measurement", func(r): step_of(r, 8).steering.pid["error"] = step_of(r, 8).steering.pid.error + 0.01, "PID_INCONSISTENT"],
		["pid.output beyond the configured limits", func(r): (func(): step_of(r, 8).steering.pid["output"] = 1.5; step_of(r, 8).steering.motor["target_speed"] = 1.5).call(), "PID_INCONSISTENT"],
		["no PID configuration known", func(r): (func(): r[0].controller.steering.erase("pid"); r.erase(config_event(r))).call(), "PID_CONFIG_MISSING"],
		["PID values left in a disabled sample", func(r): step_of(r, 3).steering["pid"] = step_of(r, 8).steering.pid, "PID_STALE"],
		["PID values left in the first manual sample after steering angle", func(r): step_of(r, 13).steering["pid"] = step_of(r, 11).steering.pid, "PID_STALE"],
		["transition between identical modes", func(r): event_to(r, "disabled")["previous_mode"] = "disabled", "TRANSITION_NOOP"],
		["transition whose previous mode is not the active one", func(r): event_to(r, "steering_angle")["previous_mode"] = "disabled", "TRANSITION_PREVIOUS_MISMATCH"],
		["transition with an unknown mode name", func(r): event_to(r, "steering_angle")["new_mode"] = "angle", "TRANSITION_INVALID"],
		["transition ordered at the wrong step", func(r): event_to(r, "steering_angle")["next_step"] = 8, "TRANSITION_ORDER"],
		["transition event missing: the mode changes between two steps", func(r): r.erase(event_to(r, "steering_angle")), "MODE_CHANGE_UNRECORDED"],
		["invalid PID configuration event (min >= max)", func(r): config_event(r)["output_min"] = 2.0, "PID_CONFIG_INVALID"],
		["PID configuration event ordered at the wrong step", func(r): config_event(r)["next_step"] = 11, "TRANSITION_ORDER"],
		["step line lost", func(r): r.erase(step_of(r, 5)), "STEP_INDEX"],
		["session record missing", func(r): r.remove_at(0), "SESSION_NOT_FIRST"],
		["second session record", func(r): r.insert(3, r[0].duplicate(true)), "DUPLICATE_SESSION"],
		["record after the end record", func(r): r.append(step_of(r, 15).duplicate(true)), "RECORD_AFTER_END"],
		["time decreasing", func(r): step_of(r, 5)["t"] = 0.0, "TIME_DECREASES"],
		["schema version 1 (no steering state)", func(r): r[0]["schema_version"] = 1, "UNSUPPORTED_SCHEMA"],
		["session without the controller description", func(r): r[0]["controller"] = null, "SESSION_CONTROLLER_MISSING"],
		["session with an unknown initial mode", func(r): r[0].controller.steering["initial_mode"] = "auto", "SESSION_FIELD_INVALID"],
		["a line that is JSON but not an object", func(r): r[4] = "[1, 2]", "NOT_AN_OBJECT"],
		["a record without a type", func(r): r[4].erase("type"), "MISSING_TYPE"],
		["a line that is not JSON", func(r): r[4] = "{\"type\": \"step\", ", "MALFORMED_JSON"],
	]
	var clean: Dictionary = validate(fixture_records())
	check(clean.ok, "precondition: the untouched fixture is valid")
	for c in cases:
		var records: Array = fixture_records()
		c[1].call(records)
		var report: Dictionary = validate(records)
		check(not report.ok and codes(report).has(c[2]), "%s -> %s (got %s)" % [c[0], c[2], JSON.stringify(codes(report))])
		check(not report.attribution_complete, "%s: attribution is not reported complete" % c[0])


func test_schema_version_one_recordings_cannot_be_attributed() -> void:
	var records: Array = fixture_records()
	records[0]["schema_version"] = 1
	for r in records:
		if r is Dictionary and r.type == "step":
			r.erase("steering")  # a version 1 file has no steering key at all
	var report: Dictionary = validate(records)
	check(codes(report) == ["UNSUPPORTED_SCHEMA"] and not report.attribution_complete, "one clear UNSUPPORTED_SCHEMA error and no per-step noise: %s" % JSON.stringify(codes(report)))
	check(report.telemetry_samples == 16 and report.samples_with_mode == 0, "the samples are counted but none is attributed")


# ---------------------------------------------------------------- legitimate edge cases


func test_a_missing_end_record_is_a_warning_not_an_error() -> void:
	var records: Array = fixture_records()
	records.pop_back()
	var report: Dictionary = validate(records)
	check(report.ok and report.warning_count == 1 and report.warnings[0].code == "NO_END_RECORD", "a recording that was not stopped cleanly is reported, not rejected")
	check(report.attribution_complete, "its samples are still all attributed")


func test_samples_whose_controls_were_not_evaluated_are_counted_not_assigned_a_mode() -> void:
	var records: Array = fixture_records()
	var s: Dictionary = step_of(records, 3)
	s["inputs_applied"] = false
	s["inputs"] = null
	s["steering"] = null
	var report: Dictionary = validate(records)
	check(report.ok, "legitimate: apply_forces did not run in that step (%s)" % JSON.stringify(report.errors))
	check(report.samples_without_steering_state == 1 and report.samples_with_mode == 15 and not report.attribution_complete, "counted separately; attribution is reported INCOMPLETE")
	check(report.modes_seen == {"disabled": 3, "manual": 6, "steering_angle": 6}, "the unevaluated sample is not counted as a Disabled sample")


func test_empty_and_unreadable_files_fail_explicitly() -> void:
	var empty: Dictionary = Validator.new().validate_lines(PackedStringArray())
	check(not empty.ok and codes(empty) == ["EMPTY_FILE"], "an empty recording fails with EMPTY_FILE")
	var missing: Dictionary = Validator.new().validate_file("user://no_such_recording_%08x.jsonl" % randi())
	check(not missing.ok and codes(missing) == ["FILE_UNREADABLE"], "an unreadable path fails with FILE_UNREADABLE")


func test_one_validator_object_can_be_reused_without_leaking_state() -> void:
	var validator = Validator.new()
	var bad: Dictionary = validator.validate_file(FIXTURE_INVALID)
	var good: Dictionary = validator.validate_file(FIXTURE_VALID)
	check(not bad.ok and good.ok and good.error_count == 0 and good.telemetry_samples == 16, "a second run starts from a clean state")


func test_the_error_list_is_bounded_but_the_count_is_exact() -> void:
	var lines: PackedStringArray = PackedStringArray()
	lines.append(JSON.stringify(fixture_records()[0]))
	for i in 500:
		lines.append("not json")
	var report: Dictionary = Validator.new().validate_lines(lines)
	check(report.error_count == 500 and report.errors.size() == Validator.MAX_REPORTED, "500 errors counted, %d listed" % Validator.MAX_REPORTED)
	check(Validator.format_report(report).contains("more errors not listed"), "the text summary says that errors were not listed")


# ---------------------------------------------------------------- the command line (a real second Godot process)


func run_cli(args: Array) -> Dictionary:
	var output: Array = []
	var full: PackedStringArray = PackedStringArray(["--headless", "--path", ProjectSettings.globalize_path("res://"), "--script", CLI, "--"])
	full.append_array(PackedStringArray(args))
	var code: int = OS.execute(OS.get_executable_path(), full, output, true)
	return {"code": code, "text": "\n".join(PackedStringArray(output))}


func test_the_command_line_returns_the_documented_exit_statuses() -> void:
	if not OS.get_executable_path().get_file().to_lower().contains("godot"):
		skip("the test host is not a Godot executable, so a second process cannot be started")
		return
	var ok: Dictionary = run_cli([FIXTURE_VALID])
	check(ok.code == 0 and ok.text.contains("RESULT: PASS") and ok.text.contains("attribution complete (every sample has a recorded mode): yes"), "valid fixture: exit 0 and PASS (exit %d)" % ok.code)
	var malformed: Dictionary = run_cli([FIXTURE_MALFORMED])
	check(malformed.code == 1 and malformed.text.contains("RESULT: FAIL") and malformed.text.contains("line 10 [MALFORMED_JSON]"), "malformed fixture: exit 1 naming line 10 (exit %d)" % malformed.code)
	var invalid: Dictionary = run_cli([FIXTURE_INVALID])
	check(invalid.code == 1 and invalid.text.contains("[PID_STALE]") and invalid.text.contains("[MODE_INVALID]"), "invalid fixture: exit 1 listing its errors (exit %d)" % invalid.code)
	var missing: Dictionary = run_cli(["res://Tests/fixtures/does_not_exist.jsonl"])
	check(missing.code == 2, "unreadable file: exit 2 (exit %d)" % missing.code)
	var usage: Dictionary = run_cli([])
	check(usage.code == 2, "no file argument: exit 2 (exit %d)" % usage.code)
	var json_run: Dictionary = run_cli([FIXTURE_VALID, "--json"])
	var start: int = json_run.text.find("{")
	var parsed: Variant = JSON.parse_string(json_run.text.substr(start)) if start >= 0 else null
	check(json_run.code == 0 and parsed is Dictionary and parsed.ok == true and int(parsed.telemetry_samples) == 16 and parsed.attribution_complete == true, "--json prints one machine-readable report (exit %d)" % json_run.code)


# ---------------------------------------------------------------- motor torque cap against the configured authority (PR #35 review, P2)


func line_of(records: Array, record: Dictionary) -> int:
	return records.find(record) + 1


func test_a_positive_but_wrong_torque_cap_on_an_enabled_motor_is_rejected_with_the_expected_and_actual_values() -> void:
	var clean: Dictionary = validate(fixture_records())
	check(clean.ok, "precondition: the untouched fixture (session max_steering_torque 40.0, every enabled motor 40.0) is valid")
	# Manual: step 4 is an enabled manual sample; Steering angle: step 8 an enabled PID sample. 41.0 and 20.0 are positive and finite.
	for case in [[4, 41.0, "manual"], [8, 20.0, "steering_angle"]]:
		var records: Array = fixture_records()
		var step: Dictionary = step_of(records, case[0])
		check(step.steering.mode == case[2] and step.steering.motor.enabled == true, "precondition: step %d is an enabled %s sample" % [case[0], case[2]])
		step.steering.motor["max_torque"] = case[1]
		var report: Dictionary = validate(records)
		var hits: Array = report.errors.filter(func(e): return e.code == "TORQUE_CAP_MISMATCH")
		check(not report.ok and hits.size() == 1, "%s: exactly one TORQUE_CAP_MISMATCH (got %s)" % [case[2], JSON.stringify(codes(report))])
		if hits.size() == 1:
			check(hits[0].line == line_of(records, step), "%s: the error carries the offending line %d (got %d)" % [case[2], line_of(records, step), hits[0].line])
			check(hits[0].message.contains("step %d" % case[0]) and hits[0].message.contains(str(case[1])) and hits[0].message.contains("40"), "%s: the message names the step and both values: %s" % [case[2], hits[0].message])
		check(codes(report).filter(func(c): return c != "TORQUE_CAP_MISMATCH").is_empty(), "%s: nothing else is flagged, the cap is the only defect" % case[2])


func test_the_torque_cap_comparison_is_not_loose_and_not_hair_trigger() -> void:
	var near: Array = fixture_records()
	step_of(near, 4).steering.motor["max_torque"] = 40.0 + 1.0e-14  # far below the 1e-12 relative tolerance: a serialization-level difference
	check(validate(near).ok, "a difference of 1e-14 N m (round-trip scale) is accepted")
	var off: Array = fixture_records()
	step_of(off, 4).steering.motor["max_torque"] = 40.0 * (1.0 + 1.0e-9)  # 4e-8 N m, a real (if tiny) difference
	check(codes(validate(off)).has("TORQUE_CAP_MISMATCH"), "a relative difference of 1e-9 is rejected")


func test_the_session_must_state_a_usable_configured_torque() -> void:
	for bad in [null, 0.0, -40.0]:
		var records: Array = fixture_records()
		records[0].controller.steering["max_steering_torque"] = bad
		var report: Dictionary = validate(records)
		check(not report.ok and report.errors.any(func(e): return e.code == "SESSION_FIELD_INVALID" and e.message.contains("max_steering_torque")), "max_steering_torque %s in the session is rejected" % str(bad))
	var absent: Array = fixture_records()
	absent[0].controller.steering.erase("max_steering_torque")
	check(codes(validate(absent)).has("SESSION_FIELD_INVALID"), "an absent max_steering_torque is rejected")


func test_released_and_enabled_zero_speed_motors_are_still_distinguished_and_a_zero_speed_motor_needs_the_right_cap() -> void:
	var records: Array = fixture_records()
	# the fixture already holds released motors (manual neutral, disabled, an invalid PID update): they carry no cap and must keep passing
	check(validate(records).ok and step_of(records, 0).steering.motor.max_torque == null and step_of(records, 12).steering.motor.enabled == false, "released motors (null cap) pass")
	# an enabled motor whose target speed is exactly 0.0: steering angle with setpoint == measurement (error 0, output 0)
	var zero: Array = fixture_records()
	var step: Dictionary = step_of(zero, 7)
	step.steering["pid"] = {"setpoint": 0.02, "measurement": 0.02, "error": 0.0, "output": 0.0, "unsaturated_output": 0.0, "saturation": 0, "valid": true}
	step.steering["motor"] = {"enabled": true, "target_speed": 0.0, "max_torque": 40.0}
	var ok: Dictionary = validate(zero)
	check(ok.ok, "an enabled zero-speed motor with the configured cap passes: %s" % JSON.stringify(ok.errors))
	step.steering.motor["max_torque"] = 25.0
	var wrong: Dictionary = validate(zero)
	check(not wrong.ok and codes(wrong) == ["TORQUE_CAP_MISMATCH"], "the same zero-speed motor with a wrong cap is rejected: %s" % JSON.stringify(codes(wrong)))
	# a released motor must still carry no cap at all (null), even if the wrong value would "match" nothing
	var released: Array = fixture_records()
	step_of(released, 0).steering.motor["max_torque"] = 40.0
	check(codes(validate(released)).has("MOTOR_INCONSISTENT"), "a released motor that records a torque cap is still rejected")
