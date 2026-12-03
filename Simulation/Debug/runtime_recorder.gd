extends RefCounted
## Runtime performance recorder (M2.5.4.2): a small, reusable JSON Lines writer for interactive-run telemetry. It is an OBSERVABILITY component,
## independent of the motorcycle physics: it knows nothing about bodies, joints or controls, it never touches simulation state, and it only
## serializes the plain Dictionaries its caller hands it (the motorcycle-specific content is built by MotorcycleTelemetryProbe).
##
## Lifecycle: start() -> record_frame() / record_step() / record_event() ... -> stop(). start() creates a NEW uniquely named file under
## `log_dir` (default user://logs/, created when missing), writes the session metadata record FIRST and flushes it, so a failed open or write
## is reported by start() itself (it returns false and last_error says why; nothing is ever reported as recording when the file is not open).
## Records are serialized to one JSON line each and buffered in memory; the buffer is written with ONE store_string call and flushed when it
## holds `flush_record_threshold` records or `flush_interval_s` seconds have passed since the last flush, and at stop(). The file is opened once
## and closed once per session. If a write fails, the buffer is kept and the next write attempt is deferred until `retry_interval_s` has passed
## since the failure (the record-count threshold does NOT bypass this: no synchronous write happens per record after a failure); a successful
## retry restores the normal threshold / interval flushing. If the buffer reaches `max_buffer_records` while writes keep failing, the recorder
## enters the FAILED state: it discards the buffer (counted as dropped) and from then on every record_frame / record_step / record_event call is
## counted as dropped without serializing, buffering or writing anything, until a new start(). Memory stays bounded and the simulation is never
## affected (no method here raises or stops anything).
##
## Time: every elapsed value is MONOTONIC (Time.get_ticks_usec()) in seconds since start(); wall-clock time appears only in the metadata
## (start timestamp) and the file name, never in a duration.
##
## Schema (version SCHEMA_VERSION, JSON Lines, one object per line; all numbers are JSON numbers, vectors are [x, y, z], quaternions [x, y, z, w],
## non-finite values are written as null): see Documentation/TESTING.md ("Runtime performance recorder"). Record types: "session" (first line),
## "frame", "step", "event", "end" (last line, written by stop()).
##
## Schema history: version 1 (M2.5.4.2) had no steering-control state. Version 2 (M2.5.4.5) is ADDITIVE for the telemetry: every version 1 field keeps its
## name, unit and meaning; the session record's `controller` field (always null in version 1) now holds the controller description, each step record
## gains a `steering` object (null when the step's controls were not evaluated) and two event kinds (steering_mode_change, steering_pid_config) are
## written. The recorder itself stays generic: those contents are built by MotorcycleTelemetryProbe.

const SCHEMA_VERSION: int = 2
const DEFAULT_LOG_DIR: String = "user://logs"
const FILE_PREFIX: String = "motorcycle_run_"
const STATE_IDLE: int = 0
const STATE_RECORDING: int = 1
const STATE_FAILED: int = 2

## Directory of the recordings (a user:// path; tests point it elsewhere).
var log_dir: String = DEFAULT_LOG_DIR
## A flush is due when this many records are buffered, or this many seconds after the previous flush (checked when a record is added).
var flush_record_threshold: int = 256
var flush_interval_s: float = 1.0
## Hard bound of the in-memory buffer (records). Reaching it while the file cannot be written ends the recording (FAILED state).
var max_buffer_records: int = 4096
## Minimum time between a failed write and the next write attempt (seconds).
var retry_interval_s: float = 1.0

var state: int = STATE_IDLE
var output_path: String = ""
var session_id: String = ""
var last_error: String = ""

## Counters of the current (or last) session.
var frame_count: int = 0
var step_count: int = 0
var event_count: int = 0
var records_written: int = 0
var records_dropped: int = 0
var flush_count: int = 0
var write_failures: int = 0
var bytes_written: int = 0
## The recorder's OWN cost in microseconds (serialization + buffering, and file writing), so its overhead is visible.
var record_usec: int = 0
var flush_usec: int = 0

var _file: FileAccess = null
var _lines: PackedStringArray = PackedStringArray()
var _start_usec: int = 0
var _last_flush_usec: int = 0
var _retry_pending: bool = false  # the last write failed: attempts are rate-limited by retry_interval_s
var _last_failure_usec: int = 0


func is_recording() -> bool:
	return state == STATE_RECORDING


func is_failed() -> bool:
	return state == STATE_FAILED


## Seconds since start() (monotonic). 0 when never started.
func elapsed() -> float:
	return float(_now_usec() - _start_usec) * 1.0e-6 if _start_usec != 0 else 0.0


## Starts a new session. `metadata` (the caller's simulation / scene / build values) is merged into the session record after the
## recorder's own system information. Returns true only when the file is open and the session record has been written and flushed.
## Starting while a session is active changes nothing and returns false (last_error says so): sessions never overlap.
func start(metadata: Dictionary = {}) -> bool:
	if state == STATE_RECORDING:
		last_error = "a recording is already active (%s); stop it first" % output_path
		return false
	_reset_counters()
	var dir_error: int = DirAccess.make_dir_recursive_absolute(ProjectSettings.globalize_path(log_dir)) if log_dir.begins_with("user://") else DirAccess.make_dir_recursive_absolute(log_dir)
	if dir_error != OK:
		return _fail_start("cannot create the log directory %s (error %d)" % [log_dir, dir_error])
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.randomize()
	session_id = "%08x" % rng.randi()
	var stamp: String = _file_timestamp()
	var path: String = ""
	var attempt: int = 0
	while true:
		path = "%s/%s%s_%s%s.jsonl" % [log_dir, FILE_PREFIX, stamp, session_id, "" if attempt == 0 else "_%d" % attempt]
		if not FileAccess.file_exists(path):
			break
		attempt += 1  # never overwrite an earlier recording
	_file = _open_file(path)
	if _file == null:
		return _fail_start("cannot open %s for writing (error %d)" % [path, FileAccess.get_open_error()])
	output_path = path
	_start_usec = _now_usec()
	_last_flush_usec = _start_usec
	var session: Dictionary = {"type": "session", "schema_version": SCHEMA_VERSION, "session_id": session_id, "t": 0.0,
		"file": path.get_file(), "started_utc": Time.get_datetime_string_from_system(true) + "Z", "started_unix": Time.get_unix_time_from_system()}
	var unavailable: Dictionary = {}
	var system: Dictionary = collect_system_metadata(unavailable)
	session["system"] = system
	for key in metadata:
		if key == "unavailable" and metadata[key] is Dictionary:
			unavailable.merge(metadata[key])
		else:
			session[key] = metadata[key]
	session["unavailable"] = unavailable
	_lines.append(_serialize(session))
	if not _flush():
		var reason: String = last_error
		_abandon_file()
		state = STATE_IDLE
		return _fail_start("cannot write the session record to %s: %s" % [path, reason])
	state = STATE_RECORDING
	last_error = ""
	return true


## Ends the session: writes the closing "end" record, flushes and closes the file. Harmless when nothing is recording (returns true when
## there is nothing to do). Returns false when the final flush or the close failed (last_error says why); the recorder is idle afterwards
## in every case.
func stop() -> bool:
	if state == STATE_IDLE:
		return true
	var ok: bool = state == STATE_RECORDING
	if state == STATE_RECORDING:
		var end: Dictionary = {"type": "end", "t": elapsed(), "frames": frame_count, "steps": step_count, "events": event_count,
			"records_dropped": records_dropped, "flushes": flush_count, "write_failures": write_failures,
			"recorder_overhead_ms": {"serialize_buffer": float(record_usec) * 1.0e-3, "flush": float(flush_usec) * 1.0e-3}}
		_lines.append(_serialize(end))
		ok = _flush()
		if not ok:
			records_dropped += _lines.size()  # the final flush failed: these buffered records (the end record included) are discarded below, counted once
		if _file != null:
			if _file.get_error() != OK:
				ok = false
				last_error = "file error %d at close" % _file.get_error()
			_file.close()
	_abandon_file()
	state = STATE_IDLE
	return ok


## One rendered frame. `data` carries the caller's fields; the recorder adds "type", "t" (monotonic seconds) and "frame" (index).
func record_frame(data: Dictionary) -> void:
	if state != STATE_RECORDING:
		_count_dropped_if_failed()
		return
	var t0: int = _now_usec()
	var record: Dictionary = {"type": "frame", "t": float(t0 - _start_usec) * 1.0e-6, "frame": frame_count}
	record.merge(data)
	frame_count += 1
	_add(record, t0)


## One executed fixed step. The recorder adds "type", "t" and "step" (index within this recording; it never restarts, also across a reset
## of the simulated world).
func record_step(data: Dictionary) -> void:
	if state != STATE_RECORDING:
		_count_dropped_if_failed()
		return
	var t0: int = _now_usec()
	var record: Dictionary = {"type": "step", "t": float(t0 - _start_usec) * 1.0e-6, "step": step_count}
	record.merge(data)
	step_count += 1
	_add(record, t0)


## A named occurrence (reset, pause, resume ...). Adds "type", "t" and "event".
func record_event(event_name: String, data: Dictionary = {}) -> void:
	if state != STATE_RECORDING:
		_count_dropped_if_failed()
		return
	var t0: int = _now_usec()
	var record: Dictionary = {"type": "event", "t": float(t0 - _start_usec) * 1.0e-6, "event": event_name}
	record.merge(data)
	event_count += 1
	_add(record, t0)


## Writes the buffered records now. Returns true when nothing is buffered or the write succeeded.
func flush() -> bool:
	if state == STATE_IDLE:
		return true
	return _flush()


## One short line for the scene: state, file name and counters.
func status_text() -> String:
	match state:
		STATE_RECORDING:
			return "RECORDING %s  (%d frames, %d steps%s)" % [output_path.get_file(), frame_count, step_count, ", %d dropped" % records_dropped if records_dropped > 0 else ""]
		STATE_FAILED:
			return "RECORDING FAILED: %s (%d records dropped)" % [last_error, records_dropped]
	return "not recording%s" % (" (last error: %s)" % last_error if last_error != "" else "")


## Finite float for JSON (null for NaN / INF). Use for every float that can be non-finite.
static func num(value: float) -> Variant:
	return value if is_finite(value) else null


static func vec3(v: Vector3) -> Array:
	return [num(v.x), num(v.y), num(v.z)]


static func quat(q: Quaternion) -> Array:
	return [num(q.x), num(q.y), num(q.z), num(q.w)]


## Information obtainable from the engine and the OS. A value that cannot be obtained is null and its reason is added to `unavailable`
## (field -> reason); nothing here can make a recording fail.
static func collect_system_metadata(unavailable: Dictionary) -> Dictionary:
	var info: Dictionary = Engine.get_version_info()
	var system: Dictionary = {"godot_version": info.get("string", null), "godot_hash": info.get("hash", null), "os": OS.get_name(), "os_version": OS.get_version(),
		"architecture": Engine.get_architecture_name(), "debug_build": OS.is_debug_build(), "headless": DisplayServer.get_name() == "headless",
		"physics_ticks_per_second": Engine.physics_ticks_per_second, "max_fps": Engine.max_fps}
	var cpu: String = OS.get_processor_name()
	system["cpu_name"] = cpu if cpu != "" else null
	if cpu == "":
		unavailable["system.cpu_name"] = "OS.get_processor_name() returned an empty string"
	system["cpu_threads"] = OS.get_processor_count()
	var adapter: String = RenderingServer.get_video_adapter_name()
	system["gpu_name"] = adapter if adapter != "" else null
	if adapter == "":
		unavailable["system.gpu_name"] = "no video adapter name (headless or dummy rendering)"
	var driver: String = RenderingServer.get_current_rendering_driver_name()
	system["rendering_driver"] = driver if driver != "" else null
	if driver == "":
		unavailable["system.rendering_driver"] = "no rendering driver (headless or dummy rendering)"
	var method: Variant = ProjectSettings.get_setting("rendering/renderer/rendering_method", null)
	system["rendering_method"] = method
	system["display_driver"] = DisplayServer.get_name()
	var headless: bool = DisplayServer.get_name() == "headless"
	if headless:
		system["window_size"] = null
		system["vsync_mode"] = null
		unavailable["system.window_size"] = "headless display server has no window"
		unavailable["system.vsync_mode"] = "headless display server has no window"
	else:
		var size: Vector2i = DisplayServer.window_get_size()
		system["window_size"] = [size.x, size.y]
		var modes: Array = ["disabled", "enabled", "adaptive", "mailbox"]
		var mode: int = DisplayServer.window_get_vsync_mode()
		system["vsync_mode"] = modes[mode] if mode >= 0 and mode < modes.size() else mode
	return system


# --- internals (overridable seams for the failure tests) ---

## Monotonic clock in microseconds (seam: tests inject a controlled clock).
func _now_usec() -> int:
	return Time.get_ticks_usec()


## A record arrived in the FAILED state: it is dropped, and counted exactly once. Nothing is serialized, buffered or written.
func _count_dropped_if_failed() -> void:
	if state == STATE_FAILED:
		records_dropped += 1


## Opens `path` for writing (null on failure).
func _open_file(path: String) -> FileAccess:
	return FileAccess.open(path, FileAccess.WRITE)


## Writes text to the open file; false on failure.
func _write_text(text: String) -> bool:
	return _file != null and _file.store_string(text) and _file.get_error() == OK


## Forces buffered data to the device; false on failure.
func _flush_file() -> bool:
	if _file == null:
		return false
	_file.flush()
	return _file.get_error() == OK


func _add(record: Dictionary, t0: int) -> void:
	_lines.append(_serialize(record))
	var now: int = _now_usec()
	record_usec += now - t0
	if _retry_pending:
		# A write failed earlier: the buffer may sit above the record threshold, but writing is only retried once the retry interval passed.
		if _lines.size() >= max_buffer_records:
			_enter_failed("the output could not be written and the buffer reached its bound of %d records" % max_buffer_records)
		elif float(now - _last_failure_usec) * 1.0e-6 >= retry_interval_s:
			if not _flush() and _lines.size() >= max_buffer_records:
				_enter_failed("the output could not be written and the buffer reached its bound of %d records" % max_buffer_records)
		return
	if _lines.size() >= flush_record_threshold or _lines.size() >= max_buffer_records or float(now - _last_flush_usec) * 1.0e-6 >= flush_interval_s:
		if not _flush() and _lines.size() >= max_buffer_records:
			_enter_failed("the output could not be written and the buffer reached its bound of %d records" % max_buffer_records)


func _serialize(record: Dictionary) -> String:
	var line: String = JSON.stringify(record, "", false, true)
	if line.contains("e99999"):  # an INF slipped through: JSON has no infinity; sanitize and serialize again
		line = JSON.stringify(_sanitize(record), "", false, true)
	return line


static func _sanitize(value: Variant) -> Variant:
	match typeof(value):
		TYPE_FLOAT:
			return value if is_finite(value) else null
		TYPE_DICTIONARY:
			var out: Dictionary = {}
			for key in value:
				out[key] = _sanitize(value[key])
			return out
		TYPE_ARRAY:
			var arr: Array = []
			for item in value:
				arr.append(_sanitize(item))
			return arr
	return value


## Writes the whole buffer in one call. On failure the buffer is kept (bounded by the caller) and false is returned.
func _flush() -> bool:
	if _lines.is_empty():
		return true
	var t0: int = _now_usec()
	var text: String = "\n".join(_lines) + "\n"
	var ok: bool = _write_text(text) and _flush_file()
	flush_usec += _now_usec() - t0
	if ok:
		records_written += _lines.size()
		bytes_written += text.length()
		flush_count += 1
		_lines.clear()
		_retry_pending = false
		_last_flush_usec = _now_usec()
		return true
	write_failures += 1
	last_error = "writing to %s failed" % output_path
	_retry_pending = true
	_last_failure_usec = _now_usec()
	_last_flush_usec = _last_failure_usec
	return false


func _enter_failed(reason: String) -> void:
	records_dropped += _lines.size()
	_lines.clear()
	if _file != null:
		_file.close()
	_file = null
	state = STATE_FAILED
	last_error = reason


func _fail_start(reason: String) -> bool:
	last_error = reason
	state = STATE_IDLE
	output_path = ""
	return false


func _abandon_file() -> void:
	_file = null
	_lines.clear()


func _reset_counters() -> void:
	frame_count = 0
	step_count = 0
	event_count = 0
	records_written = 0
	records_dropped = 0
	flush_count = 0
	write_failures = 0
	bytes_written = 0
	record_usec = 0
	flush_usec = 0
	output_path = ""
	last_error = ""
	_retry_pending = false
	_last_failure_usec = 0
	_lines.clear()


func _file_timestamp() -> String:
	var d: Dictionary = Time.get_datetime_dict_from_system(true)
	return "%04d%02d%02dT%02d%02d%02dZ" % [d.year, d.month, d.day, d.hour, d.minute, d.second]


func _notification(what: int) -> void:
	if what == NOTIFICATION_PREDELETE and state == STATE_RECORDING:
		stop()
