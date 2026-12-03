extends RefCounted
## Identifies the exact Git commit of the source tree that is running (M2.5.4 Stage D1), for the session record of a recording. It NEVER invents a
## value: when the commit cannot be determined the result is null with the reason, and the caller records `git_commit: null` plus `unavailable.git_commit`.
##
## Two mechanisms, tried in this order (no process is spawned and nothing is written):
##  1. The repository itself: `.git/HEAD` (a `ref:` line followed to its loose ref file or to `packed-refs`, or a detached hash). A `.git` FILE (`gitdir:
##     <path>`, a linked worktree) is followed, and the shared `commondir` is searched for refs. Readable Git metadata is authoritative: a stamp written
##     earlier can be stale after the checkout moved, so it never overrides a commit that Git itself reports.
##  2. `build_info.json` in the project root: {"git_commit": "<40 hex digits>"} (also accepted: 64 digits for a SHA-256 repository). It is the launch-time /
##     build-time stamp for a tree that has no usable Git metadata (an exported build, an unpacked ZIP): Tools/write_build_info.sh writes it from
##     `git rev-parse HEAD`. The file is git-ignored; a stamp that is not a valid hash is ignored (reported as unavailable), never trusted.
## If neither yields a valid hash the commit is null and `reason` names every source that was tried and why it failed.
## What this does NOT establish: whether the working tree has uncommitted changes (a modified file still reports the HEAD commit), or that a stamp
## matches the tree it sits in (it is only used when Git metadata is unavailable). Both are documented limitations (Documentation/TESTING.md, "Phase profiling").

const STAMP_FILE: String = "build_info.json"


## Returns {"commit": String or null, "source": "git_head" | "build_info.json" | null, "reason": String} (reason is "" when the commit was found).
static func read(project_root: String = "res://") -> Dictionary:
	var root: String = project_root if project_root.ends_with("/") else project_root + "/"
	var problems: PackedStringArray = PackedStringArray()
	var head: String = _commit_from_git(root, problems)
	if head != "":
		return {"commit": head, "source": "git_head", "reason": ""}
	var stamp_path: String = root + STAMP_FILE
	if FileAccess.file_exists(stamp_path):
		var parsed: Variant = JSON.parse_string(FileAccess.get_file_as_string(stamp_path))
		var stamped: Variant = parsed.get("git_commit") if parsed is Dictionary else null
		if stamped is String and is_hash(stamped):
			return {"commit": String(stamped).to_lower(), "source": STAMP_FILE, "reason": ""}
		problems.append("%s exists but holds no valid git_commit" % STAMP_FILE)
	if problems.is_empty():
		problems.append("no .git directory and no %s in %s" % [STAMP_FILE, root])
	return {"commit": null, "source": null, "reason": "; ".join(problems)}


## True for a full object name: 40 (SHA-1) or 64 (SHA-256) hexadecimal digits.
static func is_hash(text: String) -> bool:
	return (text.length() == 40 or text.length() == 64) and text.is_valid_hex_number(false)


static func _commit_from_git(root: String, problems: PackedStringArray) -> String:
	var git_path: String = root + ".git"
	var git_dir: String = ""
	if FileAccess.file_exists(git_path + "/HEAD"):
		git_dir = git_path  # an ordinary repository (a directory)
	elif FileAccess.file_exists(git_path):
		var pointer: String = FileAccess.get_file_as_string(git_path).strip_edges()
		if not pointer.begins_with("gitdir:"):
			problems.append(".git is a file without a gitdir: line")
			return ""
		var target: String = pointer.trim_prefix("gitdir:").strip_edges()
		git_dir = target if target.is_absolute_path() else root + target
	else:
		return ""  # not a repository: the caller reports the generic reason
	var head_path: String = git_dir + "/HEAD"
	if not FileAccess.file_exists(head_path):
		problems.append("%s has no HEAD file" % git_dir)
		return ""
	var head: String = FileAccess.get_file_as_string(head_path).strip_edges()
	if is_hash(head):
		return head.to_lower()  # detached HEAD
	if not head.begins_with("ref:"):
		problems.append("HEAD is neither a hash nor a ref line")
		return ""
	var ref: String = head.trim_prefix("ref:").strip_edges()
	var search: PackedStringArray = PackedStringArray([git_dir])
	var common_path: String = git_dir + "/commondir"
	if FileAccess.file_exists(common_path):
		var common: String = FileAccess.get_file_as_string(common_path).strip_edges()
		search.append(common if common.is_absolute_path() else git_dir + "/" + common)
	for dir in search:
		var loose: String = dir + "/" + ref
		if FileAccess.file_exists(loose):
			var value: String = FileAccess.get_file_as_string(loose).strip_edges()
			if is_hash(value):
				return value.to_lower()
		var packed_path: String = dir + "/packed-refs"
		if FileAccess.file_exists(packed_path):
			for line in FileAccess.get_file_as_string(packed_path).split("\n"):
				var text: String = line.strip_edges()
				if text == "" or text.begins_with("#") or text.begins_with("^"):
					continue
				var parts: PackedStringArray = text.split(" ", false)
				if parts.size() == 2 and parts[1] == ref and is_hash(parts[0]):
					return parts[0].to_lower()
	problems.append("HEAD points to %s, which is neither a loose ref nor in packed-refs" % ref)
	return ""
