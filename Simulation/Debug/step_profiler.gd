extends RefCounted
## Phase profiler of one fixed simulation step (M2.5.4 Stage D1, diagnostics only). OBSERVATIONAL: it reads a monotonic clock and adds integer
## microsecond differences to preallocated accumulators. It never reads or writes physical state, never changes the order or the number of any
## call the simulation makes, and a world without a profiler (`SimWorld.profiler == null`, the default) pays one null check per instrumented site.
##
## CLOCK AND UNIT. Every duration is an INTEGER number of microseconds from `now()` (= Time.get_ticks_usec(), monotonic, resolution 1 us; no wall-clock
## time is involved). A segment shorter than the resolution can read 0 and a segment can be off by up to 1 us; consecutive segments share their boundary
## reading, so a chain of segments sums EXACTLY to the interval it spans (no quantization loss in a sum, only in the individual attribution).
## `now()` is the single seam: tests subclass this script and return a scripted clock.
##
## ACCOUNTING (documented in Documentation/TESTING.md, "Phase profiling"). The step core (`SimWorld._step_core`) is cut into the EXCLUSIVE phases below by
## `mark()` calls placed between its existing statements. Phases are contiguous: begin_step() .. mark(a) .. mark(b) .. end_step(), so
##     core_us == sum(phases_us)   (exactly, by construction)
## and `unclassified_us = total_us - core_us` is the time the observer measured around the core but outside it (observer callbacks, the profiler's own
## begin/end bookkeeping, the call overhead of `_step_unchecked`); it is >= 0 because the observer interval contains the core interval.
## The four solver phases are further attributed to constraint CLASSES by run boundaries: the solver reads the clock only where the class of the
## next constraint differs from the previous one, so a class segment is a contiguous run of same-class calls and INCLUDES the loop bookkeeping between
## those calls. The class segments of one stage chain from the start of the solver phase to its end: for each stage
##     sum over classes of class_us == the phase's phase_us   (exactly; both are zero when no constraint is active).
## The tire sub-phases (`tire_us`) are NESTED inside the class segments of the tire patch of that wheel (prepare: sampling + row_build + row_prepare +
## tire_prepare <= class prepare; physical: normal_rows + aggregate + tangential <= class physical). They are a breakdown, never added to the phases.
const PHASE_NAMES: Array = ["capture_state", "forces", "integrate_velocities", "solver_prepare", "solver_physical", "solver_split_setup", "solver_split",
		"solver_finish", "post_solve"]
const PH_CAPTURE_STATE: int = 0
const PH_FORCES: int = 1
const PH_INTEGRATE_VELOCITIES: int = 2
const PH_SOLVER_PREPARE: int = 3
const PH_SOLVER_PHYSICAL: int = 4
const PH_SOLVER_SPLIT_SETUP: int = 5
const PH_SOLVER_SPLIT: int = 6
const PH_SOLVER_FINISH: int = 7
const PH_POST_SOLVE: int = 8
const PHASE_COUNT: int = 9

## Constraint classes (keyed by the script file name, walking the base scripts, so the core never preloads a motorcycle script).
const CLASS_NAMES: Array = ["hinge", "prismatic", "ball_joint", "tire_patch_front", "tire_patch_rear", "tire_patch_other", "box_contact", "wheel_contact",
		"contact_other", "other"]
const CL_HINGE: int = 0
const CL_PRISMATIC: int = 1
const CL_BALL_JOINT: int = 2
const CL_TIRE_PATCH_FRONT: int = 3
const CL_TIRE_PATCH_REAR: int = 4
const CL_TIRE_PATCH_OTHER: int = 5
const CL_BOX_CONTACT: int = 6
const CL_WHEEL_CONTACT: int = 7
const CL_CONTACT_OTHER: int = 8
const CL_OTHER: int = 9
const CLASS_COUNT: int = 10
const _SCRIPT_CLASSES: Dictionary = {"hinge_joint_constraint.gd": CL_HINGE, "prismatic_joint_constraint.gd": CL_PRISMATIC, "ball_joint_constraint.gd": CL_BALL_JOINT,
		"tire_patch_normal_support.gd": CL_TIRE_PATCH_OTHER, "box_ground_contact.gd": CL_BOX_CONTACT, "wheel_ground_contact.gd": CL_WHEEL_CONTACT,
		"tire_ground_contact.gd": CL_WHEEL_CONTACT, "contact_constraint.gd": CL_CONTACT_OTHER}

const STAGE_NAMES: Array = ["prepare", "physical", "split", "finish"]
const ST_PREPARE: int = 0
const ST_PHYSICAL: int = 1
const ST_SPLIT: int = 2
const ST_FINISH: int = 3
const STAGE_COUNT: int = 4

## Tyre contact-patch sub-phases, per wheel (a breakdown nested in the wheel's patch class segments).
const TIRE_FIELD_NAMES: Array = ["sampling", "row_build", "row_prepare", "tire_prepare", "normal_rows", "aggregate", "tangential"]
const TF_SAMPLING: int = 0
const TF_ROW_BUILD: int = 1
const TF_ROW_PREPARE: int = 2
const TF_TIRE_PREPARE: int = 3
const TF_NORMAL_ROWS: int = 4
const TF_AGGREGATE: int = 5
const TF_TANGENTIAL: int = 6
const TIRE_FIELD_COUNT: int = 7
const WHEEL_NAMES: Array = ["front", "rear"]
const WHEEL_FRONT: int = 0
const WHEEL_REAR: int = 1
const WHEEL_COUNT: int = 2

## Profile record layout version written in the session record (`profiling.schema`).
const PROFILE_SCHEMA: int = 1
## Clock identifier and resolution written in the session record and required by the validator (one definition for emitter and validator).
const CLOCK_ID: String = "Time.get_ticks_usec (monotonic)"
const RESOLUTION_US: int = 1

# Accumulators of the CURRENT step (public on purpose: the instrumented hot paths add to them directly, without a call).
var phase_us: PackedInt64Array = PackedInt64Array()
var class_us: PackedInt64Array = PackedInt64Array()  # index stage * CLASS_COUNT + class
var class_constraints: PackedInt32Array = PackedInt32Array()
var class_rows: PackedInt32Array = PackedInt32Array()
var tire_us: PackedInt64Array = PackedInt64Array()  # index wheel * TIRE_FIELD_COUNT + field
var tire_active_rows: PackedInt32Array = PackedInt32Array()
var tire_seen: PackedInt32Array = PackedInt32Array()  # 1 when the wheel's patch took part in this step's solver
var tire_sampled_at: PackedInt64Array = PackedInt64Array()  # clock reading right after the sampler returned (per wheel; -1 = none this step)
var tire_aggregate_scratch: int = 0  # aggregate time of the iteration in progress (summed by the patch's profiled solve_iteration)
var physical_iterations: int = 0
var split_iterations: int = 0
var constraints_active: int = 0
var rows_total: int = 0
var core_us: int = 0
## True between begin_step() and end_step() of a step that has not aborted; the solver profiles only then.
var step_open: bool = false
## True after end_step(): the accumulators hold a complete step.
var step_complete: bool = false
## Clock reading of the last mark (the start of the next segment).
var last_mark_us: int = 0

var _begin_us: int = 0
var _script_class: Dictionary = {}  # Script -> class index (cache; the class of a script never changes)


func _init() -> void:
	phase_us.resize(PHASE_COUNT)
	class_us.resize(STAGE_COUNT * CLASS_COUNT)
	class_constraints.resize(CLASS_COUNT)
	class_rows.resize(CLASS_COUNT)
	tire_us.resize(WHEEL_COUNT * TIRE_FIELD_COUNT)
	tire_active_rows.resize(WHEEL_COUNT)
	tire_seen.resize(WHEEL_COUNT)
	tire_sampled_at.resize(WHEEL_COUNT)
	reset()


## The clock, in microseconds (monotonic). The only place that reads time; tests override it.
func now() -> int:
	return Time.get_ticks_usec()


## Zeroes every accumulator (nothing is allocated).
func reset() -> void:
	phase_us.fill(0)
	class_us.fill(0)
	class_constraints.fill(0)
	class_rows.fill(0)
	tire_us.fill(0)
	tire_active_rows.fill(0)
	tire_seen.fill(0)
	tire_sampled_at.fill(-1)
	tire_aggregate_scratch = 0
	physical_iterations = 0
	split_iterations = 0
	constraints_active = 0
	rows_total = 0
	core_us = 0
	step_open = false
	step_complete = false


## Starts a step: clears the accumulators and opens the first segment.
func begin_step() -> void:
	reset()
	_begin_us = now()
	last_mark_us = _begin_us
	step_open = true


## Closes the segment that started at the previous mark and attributes it to `phase`.
func mark(phase: int) -> void:
	var t: int = now()
	phase_us[phase] += t - last_mark_us
	last_mark_us = t


## Like mark(), with the boundary reading supplied by the caller (the solver closes its last class segment and the phase with ONE reading).
func mark_at(phase: int, t: int) -> void:
	phase_us[phase] += t - last_mark_us
	last_mark_us = t


## Ends a completed step: the last segment (everything after the solver) is the post-solve phase.
func end_step() -> void:
	mark(PH_POST_SOLVE)
	core_us = last_mark_us - _begin_us
	step_open = false
	step_complete = true


## An aborted step is never reported (its accumulators are partial).
func abort_step() -> void:
	step_open = false
	step_complete = false


## Records the reading taken right after the sampler returned for `wheel` (the boundary between sampling and row building).
func tire_sampled(wheel: int) -> void:
	tire_sampled_at[wheel] = now()


## Class index of a constraint. Walks the script and its base scripts and looks the file name up; the script -> class result is cached. A tire patch is
## split by the wheel label its owner set (`profile_wheel`: 0 front, 1 rear). Unknown scripts (test doubles, the bare SimConstraint) are "other".
## Overridable: tests classify by a property of their own constraints.
func classify(constraint) -> int:
	var script = constraint.get_script()
	var cls: int = int(_script_class.get(script, -1))
	if cls < 0:
		cls = CL_OTHER
		var s = script
		while s != null:
			var file: String = String(s.resource_path).get_file()
			if _SCRIPT_CLASSES.has(file):
				cls = int(_SCRIPT_CLASSES[file])
				break
			s = s.get_base_script()
		_script_class[script] = cls
	if cls == CL_TIRE_PATCH_OTHER:
		var wheel: int = int(constraint.get("profile_wheel")) if constraint.get("profile_wheel") != null else -1
		if wheel == WHEEL_FRONT:
			return CL_TIRE_PATCH_FRONT
		if wheel == WHEEL_REAR:
			return CL_TIRE_PATCH_REAR
	return cls


## The profile object of the completed step for the JSONL step record. `total_us` is the observer interval around the step (the same two readings as the
## record's `duration_ms`). Classes and wheels that did not take part in the step are omitted. Built once per step, never inside a hot loop.
func build_record(total_us: int) -> Dictionary:
	var phases: Dictionary = {}
	for i in PHASE_COUNT:
		phases[PHASE_NAMES[i]] = phase_us[i]
	var classes: Dictionary = {}
	for k in CLASS_COUNT:
		if class_constraints[k] == 0:
			continue
		var entry: Dictionary = {"constraints": class_constraints[k], "rows": class_rows[k]}
		for s in STAGE_COUNT:
			entry[STAGE_NAMES[s] + "_us"] = class_us[s * CLASS_COUNT + k]
		classes[CLASS_NAMES[k]] = entry
	var tire: Dictionary = {}
	for w in WHEEL_COUNT:
		if tire_seen[w] == 0:
			continue
		var wheel: Dictionary = {"active_rows": tire_active_rows[w]}
		for f in TIRE_FIELD_COUNT:
			wheel[TIRE_FIELD_NAMES[f] + "_us"] = tire_us[w * TIRE_FIELD_COUNT + f]
		tire[WHEEL_NAMES[w]] = wheel
	return {"total_us": total_us, "core_us": core_us, "unclassified_us": total_us - core_us, "phases_us": phases,
		"solver": {"constraints": constraints_active, "rows": rows_total, "physical_iterations": physical_iterations, "split_iterations": split_iterations},
		"classes": classes, "tire": tire}


## The `profiling` object of the session record. `enabled` false carries no timing vocabulary: nothing will be recorded.
static func session_description(enabled: bool) -> Dictionary:
	if not enabled:
		return {"enabled": false}
	return {"enabled": true, "schema": PROFILE_SCHEMA, "clock": CLOCK_ID, "unit": "us", "resolution_us": RESOLUTION_US,
		"phases": PHASE_NAMES.duplicate(), "classes": CLASS_NAMES.duplicate(), "stages": STAGE_NAMES.duplicate(),
		"tire_fields": TIRE_FIELD_NAMES.duplicate(), "wheels": WHEEL_NAMES.duplicate()}
