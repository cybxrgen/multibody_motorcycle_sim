extends "res://Tests/sim_test_case.gd"
## M2.5.4 Stage D1: phase profiling in the runtime recording. The real path is used (controls -> world -> probe -> recorder -> file -> validator); timings are
## whatever the engine clock gave, so NO test asserts a duration value: only structure, finiteness, non-negativity and the accounting identities. Malformed
## recordings are made by editing the JSON lines of a real recording (never by hand-building a record from nothing), and every mutation must be rejected
## with its own error code. Recordings go to private user:// directories.

const Recorder = preload("res://Simulation/Debug/runtime_recorder.gd")
const Probe = preload("res://Simulation/Debug/motorcycle_telemetry_probe.gd")
const Validator = preload("res://Simulation/Debug/steering_jsonl_validator.gd")
const StepProfiler = preload("res://Simulation/Debug/step_profiler.gd")
const BuildInfo = preload("res://Simulation/Debug/build_info.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")

var _dirs: Array = []


func cleanup() -> void:
	for dir in _dirs:
		var abs: String = ProjectSettings.globalize_path(dir)
		var d: DirAccess = DirAccess.open(abs)
		if d != null:
			for f in d.get_files():
				d.remove(f)
		DirAccess.remove_absolute(abs)
	_dirs.clear()


## Records `steps` steps of the production assembly and returns the file's lines.
func _record(profiling: bool, steps: int = 6) -> PackedStringArray:
	var world: SimWorld = SimWorld.new()
	var assembly = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var recorder: Recorder = Recorder.new()
	recorder.log_dir = "user://test_profiling_%08x" % randi()
	_dirs.append(recorder.log_dir)
	var probe: Probe = Probe.new()
	probe.profiling_enabled = profiling
	probe.attach(world, assembly, recorder)
	check(recorder.start(probe.session_metadata("test", "prototype")), "recording starts: %s" % recorder.last_error)
	var path: String = recorder.output_path
	probe.frame_begin()
	for i in steps:
		world.step()
	probe.frame_end(0.0167, false, steps)
	probe.detach()
	check(recorder.stop(), "recording stops")
	check(world.profiler == null and assembly.front_tire_patch.profiler == null and assembly.front_tire_patch.profile_wheel == -1, "detach() removes the profiler everywhere")
	return FileAccess.get_file_as_string(path).split("\n", false)


func _validate(lines: PackedStringArray) -> Dictionary:
	return Validator.new().validate_lines(lines)


func _codes(report: Dictionary) -> Array:
	var out: Array = []
	for e in report.errors:
		out.append(str(e.get("code", "")) if e is Dictionary else str(e))
	return out


## Edits the first step record (index of the first line with "type":"step") through `mutate` and returns the new line set.
func _mutated(lines: PackedStringArray, mutate: Callable, which: int = 0) -> PackedStringArray:
	var out: PackedStringArray = lines.duplicate()
	var seen: int = 0
	for i in out.size():
		var rec: Variant = JSON.parse_string(out[i])
		if rec is Dictionary and rec.get("type") == "step":
			if seen == which:
				mutate.call(rec)
				out[i] = JSON.stringify(rec)
				break
			seen += 1
	return out


func _first(lines: PackedStringArray, type: String) -> Dictionary:
	for l in lines:
		var rec: Variant = JSON.parse_string(l)
		if rec is Dictionary and rec.get("type") == type:
			return rec
	return {}


# --- serialization ---

func test_profiled_recording_carries_the_documented_fields_and_validates() -> void:
	var lines: PackedStringArray = _record(true)
	var session: Dictionary = _first(lines, "session")
	check(session.profiling.enabled == true and session.profiling.schema == 1 and session.profiling.unit == "us" and session.schema_version == 2, "the session states profiling enabled, profile schema 1, unit us, record schema still 2")
	check(session.profiling.phases == StepProfiler.PHASE_NAMES and session.profiling.classes == StepProfiler.CLASS_NAMES, "the session lists the phase and class vocabulary")
	var step: Dictionary = _first(lines, "step")
	var profile: Dictionary = step.profile
	for key in ["total_us", "core_us", "unclassified_us", "phases_us", "solver", "classes", "tire"]:
		check(profile.has(key), "profile.%s present" % key)
	check(profile.phases_us.keys().size() == StepProfiler.PHASE_COUNT, "all nine phases are present")
	check(profile.tire.has("front") and profile.tire.has("rear") and profile.classes.has("tire_patch_front") and profile.classes.has("tire_patch_rear"), "front and rear tyre blocks and classes")
	check(profile.solver.physical_iterations == session.simulation.solver_iterations and profile.solver.split_iterations == session.simulation.solver_iterations, "iteration counters equal the session's solver_iterations")
	check(is_equal_approx(profile.total_us, step.duration_ms * 1000.0) or absf(profile.total_us - step.duration_ms * 1000.0) < 1.0, "total_us is the step's duration_ms in microseconds")
	for l in lines:
		var rec: Dictionary = JSON.parse_string(l)
		if rec.type == "step":
			check(rec.profile != null and rec.profile.core_us + rec.profile.unclassified_us == rec.profile.total_us, "every step: core + unclassified == total")
	var report: Dictionary = _validate(lines)
	check(report.errors.is_empty() and report.profiled_steps == 6 and report.profiling == "enabled", "the validator accepts it (errors %s)" % str(_codes(report)))
	check(report.git_commit == session.git_commit, "the report surfaces the session's git commit")
	cleanup()


func test_disabled_profiling_emits_no_timing_data_and_is_declared_off() -> void:
	var lines: PackedStringArray = _record(false)
	var session: Dictionary = _first(lines, "session")
	check(session.profiling == {"enabled": false}, "the session declares profiling off and nothing else")
	for l in lines:
		var rec: Dictionary = JSON.parse_string(l)
		check(not rec.has("profile"), "no record (%s) carries a profile when profiling is off" % rec.type)
	var report: Dictionary = _validate(lines)
	check(report.errors.is_empty() and report.profiling == "disabled" and report.profiled_steps == 0, "the validator accepts it as a recording without profiling")
	var injected: PackedStringArray = _mutated(lines, func(r): r["profile"] = {"total_us": 1})
	check("PROFILE_UNEXPECTED" in _codes(_validate(injected)), "a profile in a recording that declares profiling off is rejected (never presents unmeasured timing)")
	cleanup()


func test_a_probe_without_profiling_leaves_the_world_unprofiled() -> void:
	var world: SimWorld = SimWorld.new()
	var assembly = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var recorder: Recorder = Recorder.new()
	recorder.log_dir = "user://test_profiling_%08x" % randi()
	_dirs.append(recorder.log_dir)
	var probe: Probe = Probe.new()
	probe.attach(world, assembly, recorder)
	check(probe.profiler == null and world.profiler == null and assembly.front_tire_patch.profiler == null, "profiling off: no profiler is created or attached anywhere")
	probe.detach()
	cleanup()


# --- legacy (pre-D1) version-2 recordings ---

func test_a_version_2_recording_made_before_d1_still_validates() -> void:
	var lines: PackedStringArray = _record(false)
	var legacy: PackedStringArray = PackedStringArray()
	for l in lines:
		var rec: Dictionary = JSON.parse_string(l)
		if rec.type == "session":
			rec.erase("profiling")  # a pre-D1 session record has no profiling key
			rec["git_commit"] = null
			rec["unavailable"] = {"git_commit": "not supplied"}
		legacy.append(JSON.stringify(rec))
	var report: Dictionary = _validate(legacy)
	check(report.errors.is_empty() and report.profiling == "legacy" and report.git_commit == null, "it validates unchanged as 'legacy' (errors %s)" % str(_codes(report)))
	var with_profile: PackedStringArray = _mutated(legacy, func(r): r["profile"] = {"total_us": 1})
	check("PROFILE_UNEXPECTED" in _codes(_validate(with_profile)), "but a profile in a legacy recording is rejected")
	cleanup()


# --- the validator rejects malformed data, each with its own code ---

func test_the_validator_rejects_each_kind_of_malformed_profile() -> void:
	var lines: PackedStringArray = _record(true)
	var cases: Array = [
		["PROFILE_MISSING", func(r): r.erase("profile")],
		["PROFILE_MISSING", func(r): r["profile"] = null],
		["PROFILE_FIELD_INVALID", func(r): r.profile["total_us"] = -1],
		["PROFILE_FIELD_INVALID", func(r): r.profile.phases_us["forces"] = -5],
		["PROFILE_FIELD_INVALID", func(r): r.profile.phases_us["forces"] = 1.5],
		["PROFILE_FIELD_INVALID", func(r): r.profile.phases_us["forces"] = "7"],
		["PROFILE_FIELD_INVALID", func(r): r.profile.phases_us.erase("forces")],
		["PROFILE_FIELD_INVALID", func(r): r.profile.phases_us["invented"] = 1],
		["PROFILE_FIELD_INVALID", func(r): r.profile.erase("solver")],
		["PROFILE_FIELD_INVALID", func(r): r.profile["classes"] = 3],
		["PROFILE_FIELD_INVALID", func(r): r.profile.tire.front["sampling_us"] = null],
		["PROFILE_FIELD_INVALID", func(r): r.profile.tire["middle"] = {}],
		["PROFILE_FIELD_INVALID", func(r): r.profile = "fast"],
		["PROFILE_ACCOUNTING", func(r): r.profile.phases_us["forces"] += 3],
		["PROFILE_ACCOUNTING", func(r): r.profile["unclassified_us"] += 1],
		["PROFILE_ACCOUNTING", func(r): r.profile["total_us"] = r.profile.core_us - 1; r.profile["unclassified_us"] = 0],
		["PROFILE_ACCOUNTING", func(r): r.profile.classes.hinge["physical_us"] += 2],
		["PROFILE_ACCOUNTING", func(r): r.profile.classes.hinge["constraints"] += 1],
		["PROFILE_ACCOUNTING", func(r): r.profile.classes.hinge["rows"] += 1],
		["PROFILE_ACCOUNTING", func(r): r.profile.tire.front["normal_rows_us"] = r.profile.classes.tire_patch_front.physical_us + 1],
		["PROFILE_ACCOUNTING", func(r): r.profile.tire.rear["active_rows"] = r.profile.classes.tire_patch_rear.rows + 1],
		["PROFILE_COUNTER_MISMATCH", func(r): r.profile.solver["physical_iterations"] += 1],
		["PROFILE_COUNTER_MISMATCH", func(r): r.profile.solver["split_iterations"] -= 1],
	]
	for c in cases:
		var report: Dictionary = _validate(_mutated(lines, c[1]))
		check(c[0] in _codes(report), "expected %s, got %s" % [c[0], str(_codes(report))])
	# a non-finite value cannot be written by JSON.stringify as a number: the text forms a hand edit could produce are rejected too
	for bad in ["NaN", "Infinity", "-Infinity", "1e400"]:
		var text: PackedStringArray = lines.duplicate()
		for i in text.size():
			if text[i].contains("\"type\":\"step\""):
				var at: int = text[i].find("\"forces\":")
				var end: int = text[i].find(",", at)
				text[i] = text[i].substr(0, at) + "\"forces\":" + bad + text[i].substr(end)  # the value of `forces` replaced by the literal
				break
		var report: Dictionary = _validate(text)
		check(not report.errors.is_empty(), "a non-finite literal (%s) never passes validation" % bad)
	cleanup()


func test_profiling_session_description_errors_and_unusable_vocabulary() -> void:
	var lines: PackedStringArray = _record(true)
	var edits: Array = [
		func(s): s["profiling"] = "yes",
		func(s): s.profiling["enabled"] = "true",
		func(s): s.profiling["schema"] = 2,
		func(s): s.profiling["unit"] = "ms",
		func(s): s.profiling["phases"] = ["capture_state"],
	]
	for edit in edits:
		var out: PackedStringArray = lines.duplicate()
		for i in out.size():
			var rec: Variant = JSON.parse_string(out[i])
			if rec is Dictionary and rec.get("type") == "session":
				edit.call(rec)
				out[i] = JSON.stringify(rec)
				break
		check("PROFILING_SESSION_INVALID" in _codes(_validate(out)), "an unusable profiling description is reported (got %s)" % str(_codes(_validate(out))))
	cleanup()


func test_an_aborted_step_must_carry_a_null_profile() -> void:
	var lines: PackedStringArray = _record(true)
	var aborted: PackedStringArray = _mutated(lines, func(r):
		r["completed"] = false
		r["fault"] = "injected"
		r["profile"] = null)
	var codes: Array = _codes(_validate(aborted))
	check(not ("PROFILE_MISSING" in codes) and not ("PROFILE_UNEXPECTED" in codes), "an aborted step with profile null raises no profile error (got %s)" % str(codes))
	var carrying: PackedStringArray = _mutated(lines, func(r):
		r["completed"] = false
		r["fault"] = "injected")
	check("PROFILE_UNEXPECTED" in _codes(_validate(carrying)), "an aborted step that carries a profile is rejected")
	cleanup()


# --- commit identification (never fabricated) ---

func _write(path: String, text: String) -> void:
	DirAccess.make_dir_recursive_absolute(path.get_base_dir())
	var f: FileAccess = FileAccess.open(path, FileAccess.WRITE)
	f.store_string(text)
	f.close()


func test_build_info_reads_head_stamp_packed_refs_and_never_invents() -> void:
	var root: String = "user://test_buildinfo_%08x" % randi()
	_dirs.append(root)
	var hash_a: String = "0123456789abcdef0123456789abcdef01234567"
	var hash_b: String = "fedcba9876543210fedcba9876543210fedcba98"
	var r: Dictionary = BuildInfo.read(root)
	check(r.commit == null and r.reason != "", "no .git and no stamp: null with a reason")
	_write(root + "/.git/HEAD", hash_a + "\n")
	check(BuildInfo.read(root).commit == hash_a and BuildInfo.read(root).source == "git_head", "a detached HEAD is read")
	_write(root + "/.git/HEAD", "ref: refs/heads/topic\n")
	check(BuildInfo.read(root).commit == null and BuildInfo.read(root).reason.contains("refs/heads/topic"), "a ref that resolves nowhere is null with the reason")
	_write(root + "/.git/packed-refs", "# pack-refs\n%s refs/heads/topic\n^%s\n" % [hash_b, hash_a])
	check(BuildInfo.read(root).commit == hash_b, "a ref found only in packed-refs is read")
	_write(root + "/.git/refs/heads/topic", hash_a.to_upper() + "\n")
	check(BuildInfo.read(root).commit == hash_a, "a loose ref wins over packed-refs and is lower-cased")
	_write(root + "/build_info.json", "{\"git_commit\": \"%s\"}" % hash_b)
	check(BuildInfo.read(root).commit == hash_b and BuildInfo.read(root).source == "build_info.json", "the launch-time stamp takes precedence")
	_write(root + "/build_info.json", "{\"git_commit\": \"not-a-hash\"}")
	var bad: Dictionary = BuildInfo.read(root)
	check(bad.commit == hash_a, "an invalid stamp is ignored (falls back to the repository), never trusted")
	_write(root + "/.git/HEAD", "garbage\n")
	var none: Dictionary = BuildInfo.read(root)
	check(none.commit == null and none.reason.contains("build_info.json") and none.reason.contains("HEAD"), "invalid stamp and unreadable HEAD: null, both reasons stated")
	check(BuildInfo.is_hash(hash_a) and not BuildInfo.is_hash("abc") and not BuildInfo.is_hash(hash_a.substr(1) + "z"), "is_hash accepts only full hexadecimal object names")
	cleanup()


func test_the_session_record_uses_the_probes_build_root() -> void:
	var world: SimWorld = SimWorld.new()
	var assembly = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var recorder: Recorder = Recorder.new()
	var probe: Probe = Probe.new()
	var root: String = "user://test_buildroot_%08x" % randi()
	_dirs.append(root)
	_write(root + "/build_info.json", "{\"git_commit\": \"0123456789abcdef0123456789abcdef01234567\"}")
	probe.build_root = root
	probe.attach(world, assembly, recorder)
	var meta: Dictionary = probe.session_metadata("t", "p")
	check(meta.git_commit == "0123456789abcdef0123456789abcdef01234567" and meta.git_commit_source == "build_info.json" and not meta.unavailable.has("git_commit"), "the stamp's commit is in the session metadata")
	probe.build_root = "user://does_not_exist_%08x" % randi()
	var none: Dictionary = probe.session_metadata("t", "p")
	check(none.git_commit == null and none.unavailable.has("git_commit"), "an undeterminable commit is null with an explicit reason")
	probe.detach()
	cleanup()
