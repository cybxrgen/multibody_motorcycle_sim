extends "res://Tests/sim_test_case.gd"
## M2.5.4.2 RuntimeRecorder (Simulation/Debug/runtime_recorder.gd): lifecycle, JSON Lines serialization, failure containment. The recorder is
## generic (plain Dictionaries in, lines out), so these tests use synthetic records; the association with real fixed steps is in
## test_runtime_recorder_integration.gd. Every test writes only under a private user:// directory that it removes (never user://logs).

const Recorder = preload("res://Simulation/Debug/runtime_recorder.gd")

var _dirs: Array = []


func make_recorder() -> Recorder:
	var r: Recorder = Recorder.new()
	var dir: String = "user://test_recorder_%08x" % randi()
	r.log_dir = dir
	_dirs.append(dir)
	return r


func cleanup() -> void:
	for dir in _dirs:
		var abs: String = ProjectSettings.globalize_path(dir)
		var d: DirAccess = DirAccess.open(abs)
		if d != null:
			for f in d.get_files():
				d.remove(f)
		DirAccess.remove_absolute(abs)
	_dirs.clear()


## Parses a recording: an Array of Dictionaries, or null when a line is not valid JSON or the file does not end with a newline.
func read_records(path: String) -> Variant:
	var text: String = FileAccess.get_file_as_string(path)
	if text == "" or not text.ends_with("\n"):
		return null
	var records: Array = []
	for line in text.trim_suffix("\n").split("\n"):
		var parsed: Variant = JSON.parse_string(line)
		if not (parsed is Dictionary):
			return null
		records.append(parsed)
	return records


func test_start_creates_a_unique_file_with_the_session_record_first() -> void:
	var r: Recorder = make_recorder()
	check(not r.is_recording() and r.output_path == "", "idle before start")
	check(r.start({"scene": "synthetic"}), "start succeeds: %s" % r.last_error)
	check(r.is_recording() and r.output_path.begins_with(r.log_dir) and r.output_path.ends_with(".jsonl"), "recording, file under log_dir with .jsonl")
	check(FileAccess.file_exists(r.output_path), "the file exists immediately")
	var path: String = r.output_path
	check(r.stop(), "stop succeeds")
	var recs = read_records(path)
	check(recs != null and recs.size() == 2, "session + end records, valid JSON Lines")
	if recs != null and recs.size() == 2:
		var s: Dictionary = recs[0]
		check(s.type == "session" and int(s.schema_version) == Recorder.SCHEMA_VERSION, "the first record is the session record with the schema version")
		check(s.session_id == r.session_id and s.scene == "synthetic" and s.has("started_utc") and s.has("system") and s.has("unavailable"), "session fields present, caller metadata merged")
		check(path.get_file().contains(r.session_id) and path.get_file().begins_with(Recorder.FILE_PREFIX), "file name carries the prefix and the session id")
		check(recs[1].type == "end" and int(recs[1].frames) == 0, "the last record is the end record")
	cleanup()


func test_frame_and_step_records_serialize_with_numeric_structured_values() -> void:
	var r: Recorder = make_recorder()
	check(r.start(), "start")
	r.record_frame({"delta_s": 0.0166667, "fps": 60.0, "steps": 2, "paused": false})
	r.record_step({"dt": 1.0 / 120.0, "inputs": {"throttle": 1.0, "brake": 0.0, "steering": -0.5}, "chassis": {"position": Recorder.vec3(Vector3(1, 2, 3)), "orientation": Recorder.quat(Quaternion.IDENTITY)}})
	r.record_step({"dt": 1.0 / 120.0})
	r.record_event("reset", {"epoch": 1})
	var path: String = r.output_path
	check(r.stop(), "stop")
	var recs = read_records(path)
	check(recs != null and recs.size() == 6, "session, frame, 2 steps, event, end")
	if recs != null and recs.size() == 6:
		check(recs[1].type == "frame" and int(recs[1].frame) == 0 and typeof(recs[1].delta_s) == TYPE_FLOAT and recs[1].paused == false, "frame record typed fields")
		check(recs[2].type == "step" and int(recs[2].step) == 0 and int(recs[3].step) == 1, "step indices count from 0 within the recording")
		check(absf(recs[2].dt - 1.0 / 120.0) < 1e-15, "float64 precision survives (dt)")
		check(recs[2].inputs.steering == -0.5 and recs[2].chassis.position == [1.0, 2.0, 3.0] and recs[2].chassis.orientation == [0.0, 0.0, 0.0, 1.0], "nested objects and arrays stay structured and numeric")
		check(recs[4].type == "event" and recs[4].event == "reset" and int(recs[4].epoch) == 1, "event record")
		check(recs[1].t >= 0.0 and recs[2].t >= recs[1].t and recs[4].t >= recs[3].t, "monotonic elapsed times")
		check(int(recs[5].frames) == 1 and int(recs[5].steps) == 2 and int(recs[5].events) == 1, "end record counters")
	cleanup()


func test_non_finite_numbers_become_null_and_the_file_stays_valid_json() -> void:
	var r: Recorder = make_recorder()
	r.start()
	r.record_step({"a": Recorder.num(NAN), "v": Recorder.vec3(Vector3(1, INF, 3))})
	r.record_step({"raw_inf": INF, "nested": {"x": [1.0, INF]}})  # not sanitized by the caller: the recorder's safety net
	var path: String = r.output_path
	r.stop()
	var recs = read_records(path)
	check(recs != null and recs.size() == 4, "valid JSON Lines")
	if recs != null and recs.size() == 4:
		check(recs[1].a == null and recs[1].v == [1.0, null, 3.0], "helpers write null for non-finite values")
		check(recs[2].raw_inf == null and recs[2].nested.x == [1.0, null], "a raw INF is sanitized to null")
	cleanup()


func test_flush_policy_and_stop_flush_the_buffer() -> void:
	var r: Recorder = make_recorder()
	r.flush_record_threshold = 10
	r.flush_interval_s = 3600.0
	r.start()
	var base: int = FileAccess.get_file_as_string(r.output_path).count("\n")
	check(base == 1, "the session record is flushed by start()")
	for i in 5:
		r.record_step({"i": i})
	check(FileAccess.get_file_as_string(r.output_path).count("\n") == 1 and r.flush_count == 1, "below the threshold nothing is written per record")
	for i in 5:
		r.record_step({"i": i})
	check(FileAccess.get_file_as_string(r.output_path).count("\n") == 11 and r.flush_count == 2, "reaching the threshold writes the whole buffer once")
	r.record_step({"i": 99})
	var path: String = r.output_path
	check(r.stop(), "stop")
	var recs = read_records(path)
	check(recs != null and recs.size() == 13, "stop wrote the remaining record and the end record")
	check(not r.is_recording() and r.flush_count == 3, "closed after stop, one write per flush (3 flushes)")
	# time-based flush
	var q: Recorder = make_recorder()
	q.flush_record_threshold = 100000
	q.flush_interval_s = 0.0
	q.start()
	q.record_step({})
	check(q.flush_count == 2, "an elapsed interval flushes at the next record")
	q.stop()
	cleanup()


func test_repeated_sessions_never_overwrite_each_other() -> void:
	var r: Recorder = make_recorder()
	var paths: Array = []
	for k in 3:
		check(r.start(), "start %d" % k)
		r.record_step({"k": k})
		paths.append(r.output_path)
		check(r.stop(), "stop %d" % k)
	check(paths[0] != paths[1] and paths[1] != paths[2] and paths[0] != paths[2], "three sessions, three distinct files")
	for k in 3:
		var recs = read_records(paths[k])
		check(recs != null and recs.size() == 3 and int(recs[1].k) == k and int(recs[1].step) == 0, "file %d keeps its own content, indices restart per session" % k)
	# a pre-existing file with the exact candidate name is never overwritten
	var dir: String = r.log_dir
	var rr: Recorder = Recorder.new()
	rr.log_dir = dir
	rr.start()
	var first: String = rr.output_path
	rr.stop()
	var before: String = FileAccess.get_file_as_string(first)
	for k in 5:
		rr.start()
		rr.stop()
	check(FileAccess.get_file_as_string(first) == before, "earlier recording untouched")
	cleanup()


func test_stop_when_inactive_and_start_when_active_are_safe() -> void:
	var r: Recorder = make_recorder()
	check(r.stop() and not r.is_recording(), "stop while idle is harmless")
	r.record_step({})
	r.record_frame({})
	check(r.step_count == 0 and r.frame_count == 0 and r.output_path == "", "records while idle are ignored")
	check(r.start(), "start")
	var path: String = r.output_path
	var id: String = r.session_id
	r.record_step({"a": 1})
	check(not r.start(), "a second start while recording is refused")
	check(r.is_recording() and r.output_path == path and r.session_id == id and r.last_error.contains("already"), "the active session is untouched and the reason is reported")
	r.record_step({"a": 2})
	check(r.stop(), "stop")
	var recs = read_records(path)
	check(recs != null and recs.size() == 4 and int(recs[2].step) == 1, "no overlap or corruption: session, 2 steps, end")
	check(r.stop(), "a second stop is harmless")
	cleanup()


func test_unavailable_metadata_does_not_prevent_recording() -> void:
	var r: Recorder = make_recorder()
	check(r.start({"git_commit": null, "unavailable": {"git_commit": "not supplied"}}), "start with null metadata")
	var path: String = r.output_path
	r.stop()
	var recs = read_records(path)
	check(recs != null and recs[0].git_commit == null and recs[0].unavailable.git_commit == "not supplied", "null value with an explanatory availability field")
	var system: Dictionary = recs[0].system
	check(system.has("godot_version") and system.has("os") and system.has("architecture") and system.has("cpu_name") and system.has("rendering_driver") and system.has("window_size") and system.has("vsync_mode") and system.has("physics_ticks_per_second"), "system metadata keys are always present")
	check(system.godot_version != null and str(system.godot_version).begins_with("4."), "the Godot version is reported")
	for key in ["window_size", "vsync_mode", "gpu_name", "cpu_name", "rendering_driver"]:
		check(system[key] != null or recs[0].unavailable.has("system." + key), "%s is a value or explicitly unavailable" % key)
	cleanup()


func test_open_failure_is_reported_and_nothing_is_recording() -> void:
	var r: Recorder = make_recorder()
	# the log directory path is a regular file: the directory cannot be created
	var blocker: String = "user://test_recorder_blocker_%08x" % randi()
	var f: FileAccess = FileAccess.open(blocker, FileAccess.WRITE)
	f.store_string("x")
	f.close()
	r.log_dir = blocker + "/sub"
	check(not r.start(), "start fails")
	check(not r.is_recording() and r.last_error != "" and r.output_path == "", "reported, not recording, no path")
	r.record_step({})
	check(r.step_count == 0, "records are ignored after a failed start")
	check(r.stop(), "stop after a failed start is harmless")
	DirAccess.remove_absolute(ProjectSettings.globalize_path(blocker))
	cleanup()


class FailingWriter extends "res://Simulation/Debug/runtime_recorder.gd":
	var fail_writes_after: int = 1  # the first write (the session record) succeeds
	var writes: int = 0

	func _write_text(text: String) -> bool:
		writes += 1
		if writes > fail_writes_after:
			return false
		return super._write_text(text)


class FailingOpener extends "res://Simulation/Debug/runtime_recorder.gd":
	func _open_file(_path: String) -> FileAccess:
		return null


class FailingFirstWrite extends "res://Simulation/Debug/runtime_recorder.gd":
	func _write_text(_text: String) -> bool:
		return false


func test_start_reports_open_and_first_write_failures() -> void:
	var a: FailingOpener = FailingOpener.new()
	a.log_dir = "user://test_recorder_%08x" % randi()
	_dirs.append(a.log_dir)
	check(not a.start() and not a.is_recording() and a.last_error.contains("cannot open"), "open failure reported by start")
	var b: FailingFirstWrite = FailingFirstWrite.new()
	b.log_dir = "user://test_recorder_%08x" % randi()
	_dirs.append(b.log_dir)
	check(not b.start() and not b.is_recording() and b.last_error.contains("session record"), "a failed first write is reported, never 'recording'")
	check(b.stop(), "stop afterwards is harmless")
	cleanup()


func test_write_failure_keeps_the_buffer_bounded_then_fails_safely() -> void:
	var r: FailingWriter = FailingWriter.new()
	r.log_dir = "user://test_recorder_%08x" % randi()
	_dirs.append(r.log_dir)
	r.flush_record_threshold = 4
	r.max_buffer_records = 20
	check(r.start(), "start (the first write works)")
	for i in 200:
		r.record_step({"i": i})  # no exception, whatever the writer does
	check(r.is_failed() and not r.is_recording(), "the recorder entered the FAILED state")
	check(r.write_failures > 0 and r.records_dropped >= 20, "failures counted, the discarded buffer counted as dropped")
	check(r._lines.size() == 0, "the buffer was discarded")
	var dropped: int = r.records_dropped
	for i in 50:
		r.record_step({"i": i})
	check(r.records_dropped == dropped and r._lines.size() == 0, "after failing nothing is buffered any more (bounded memory)")
	check(r.status_text().begins_with("RECORDING FAILED"), "the status says it failed")
	r.stop()  # must not raise; the result may be false because the writer still fails
	check(not r.is_recording() and not r.is_failed(), "idle after stop")
	# a new session works again after the failure
	var ok: Recorder = Recorder.new()
	ok.log_dir = r.log_dir
	check(ok.start(), "a healthy recorder can start in the same directory")
	ok.stop()
	cleanup()


func test_buffer_never_exceeds_its_bound_while_writes_fail() -> void:
	var r: FailingWriter = FailingWriter.new()
	r.log_dir = "user://test_recorder_%08x" % randi()
	_dirs.append(r.log_dir)
	r.flush_record_threshold = 1000000
	r.flush_interval_s = 0.0  # a flush attempt at every record: all of them fail
	r.max_buffer_records = 30
	r.start()
	var peak: int = 0
	for i in 100:
		r.record_step({"i": i})
		peak = maxi(peak, r._lines.size())
	check(peak <= 30, "peak buffer %d stays within the bound" % peak)
	check(r.is_failed(), "and the recording ended in the failed state")
	r.stop()
	cleanup()


func test_recorder_overhead_counters_are_reported() -> void:
	var r: Recorder = make_recorder()
	r.start()
	for i in 50:
		r.record_step({"i": i})
	var path: String = r.output_path
	r.stop()
	var recs = read_records(path)
	var end: Dictionary = recs[recs.size() - 1]
	check(end.recorder_overhead_ms.serialize_buffer >= 0.0 and end.recorder_overhead_ms.flush >= 0.0 and r.record_usec > 0, "overhead in the end record")
	cleanup()
