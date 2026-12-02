extends SceneTree
## Command-line validation of the steering-control state in a runtime recording (M2.5.4.5). All checks live in
## res://Simulation/Debug/steering_jsonl_validator.gd (what it checks and what it cannot establish: see its header and TESTING.md).
##
##   godot --headless --path <project_dir> --script res://Tools/validate_steering_jsonl.gd -- <recording.jsonl> [--json]
##
## <recording.jsonl> is a path the engine can open: an absolute path, or res:// / user:// (the recorder writes to user://logs/, on Linux
## ~/.local/share/godot/app_userdata/<project name>/logs/). Default output is a short human-readable summary; --json prints the report as one JSON
## document instead (machine-readable). Exit status: 0 = valid, 1 = the recording failed validation (malformed JSON, schema or steering-state
## inconsistency; the errors are listed with line numbers), 2 = usage error or the file cannot be read.

const Validator = preload("res://Simulation/Debug/steering_jsonl_validator.gd")


func _initialize() -> void:
	quit(_run(OS.get_cmdline_user_args()))


func _run(args: PackedStringArray) -> int:
	var path: String = ""
	var as_json: bool = false
	for arg in args:
		if arg == "--json":
			as_json = true
		elif arg.begins_with("--") or path != "":
			printerr("usage: godot --headless --path <project_dir> --script res://Tools/validate_steering_jsonl.gd -- <recording.jsonl> [--json]")
			return 2
		else:
			path = arg
	if path == "":
		printerr("usage: godot --headless --path <project_dir> --script res://Tools/validate_steering_jsonl.gd -- <recording.jsonl> [--json]")
		return 2
	var report: Dictionary = Validator.new().validate_file(path)
	for e in report.errors:
		if e.code == "FILE_UNREADABLE":
			printerr(e.message)
			return 2
	print(JSON.stringify(report, "  ") if as_json else Validator.format_report(report))
	return 0 if report.ok else 1
