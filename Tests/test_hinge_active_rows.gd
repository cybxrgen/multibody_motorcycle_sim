extends "res://Tests/sim_test_case.gd"
## M2.5.4 Stage D3-1: the hinge visits only the rows that can change state (active-row iteration, see the header of
## Simulation/Solver/hinge_joint_constraint.gd) and must stay EQUIVALENT to the frozen accepted hinge
## (Tests/reference_hinge_joint_constraint.gd, a copy of the file at base commit e539099 that visits every row).
##
## COMPARISON RULE (stated once, used everywhere below): the primary comparison is BYTE equality of `var_to_bytes` (exact float bit patterns, so
## +0.0 and -0.0 are DIFFERENT, NaN equals the same NaN). No tolerance is used anywhere. Where a test needs numeric equality (`==`, under
## which +0.0 == -0.0) it says so; that appears only in the signed-zero characterization and in the fault-path snapshot, the two places where the
## optimisation is documented (PROFILE_ANALYSIS_D2.md 6.1) to differ from the reference.
##
## Compared per step, for the optimised world and the reference world built from the same fixed-seed specification: every body's pose and
## physical and split velocities; every field of all 8 rows of every hinge (Jacobians, bias, softness, effective mass, physical and split
## accumulated impulses, all four bounds, split bias, split_enabled); the hinge's own state (tracked angle, last wrapped angle, lever arms,
## motor / limit settings, row count). Warm-start state is exactly the rows' accumulated impulses (the hinge has no other carried state).
## Whole-trajectory comparison of the full motorcycle against the base tree is done by the external digest harness (TESTING.md); the last test
## here compares a motorcycle built with the live hinges against one whose four hinges are replaced by reference hinges.

const LiveHinge = preload("res://Simulation/Solver/hinge_joint_constraint.gd")
const RefHinge = preload("res://Tests/reference_hinge_joint_constraint.gd")
const SimConstraintScript = preload("res://Simulation/Solver/sim_constraint.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")

const DT: float = 1.0 / 120.0
const ROW_MOTOR: int = 5
const ROW_LOWER: int = 6
const ROW_UPPER: int = 7


## Defect: the selection is rebuilt, then the named row is dropped from the visited list (an ACTIVE row accidentally omitted).
class DropRowHinge extends "res://Simulation/Solver/hinge_joint_constraint.gd":
	var drop_row: int = -1
	var drop_split: bool = false

	func _update_rows(dt: float, config) -> void:
		super(dt, config)
		var list: Array = _split_rows if drop_split else _physical_rows
		list.erase(rows[drop_row])


## Defect: a STALE selection (the lists of the first prepare() are kept for ever, so a later motor / limit change is not picked up).
class StaleSelectionHinge extends "res://Simulation/Solver/hinge_joint_constraint.gd":
	var frozen: bool = false
	var kept_physical: Array = []
	var kept_split: Array = []

	func _update_rows(dt: float, config) -> void:
		super(dt, config)
		if not frozen:
			frozen = true
			kept_physical = _physical_rows.duplicate()
			kept_split = _split_rows.duplicate()
		else:
			_physical_rows = kept_physical.duplicate()  # a copy: the hinge clears and refills its lists in place on every prepare
			_split_rows = kept_split.duplicate()


## Test constraint: after `trigger_call` solve_iteration() calls of the armed step it writes NaN into a body's velocity (a numerical fault
## that appears INSIDE the solve), and at finish() it records the accumulated impulses of the watched hinge's rows.
class FaultInjector extends "res://Simulation/Solver/sim_constraint.gd":
	var victim = null
	var watched = null
	var armed: bool = false
	var trigger_call: int = 1
	var calls: int = 0
	var impulses_at_finish: Array = []

	func solve_iteration() -> void:
		if not armed:
			return
		calls += 1
		if calls == trigger_call:
			victim.linear_velocity = Vector3(NAN, NAN, NAN)

	func finish() -> void:
		if not armed:
			return
		impulses_at_finish = []
		for row in watched.rows:
			impulses_at_finish.append(row.accumulated_impulse)


# --- Builders ---------------------------------------------------------------------------------------------------------------------

func _box(mass: float, pos: Vector3, rot: Quaternion, rng: RandomNumberGenerator):
	var size: Vector3 = Vector3(rng.randf_range(0.3, 0.8), rng.randf_range(0.1, 0.4), rng.randf_range(0.2, 0.6))
	return make_body(mass, SimMassProperties.box_inertia(mass, size), pos, rot)


## Hinge from world data with an explicit script (live, reference or a mutant), same frame construction as HingeJoint.from_world().
func _hinge(script, ba, bb, anchor: Vector3, axis: Vector3, reference: Vector3):
	var inv_a: Quaternion = ba.orientation.inverse()
	var inv_b: Quaternion = bb.orientation.inverse()
	return script.new(ba, bb, inv_a * (anchor - ba.position), inv_b * (anchor - bb.position), inv_a * axis, inv_b * axis,
		inv_a * reference, inv_b * reference)


func _perp(axis: Vector3) -> Vector3:
	var helper: Vector3 = Vector3.UP if absf(axis.dot(Vector3.UP)) < 0.9 else Vector3.RIGHT
	return axis.cross(helper).normalized()


## One rig = a world with bodies A (static or dynamic), B, C and two hinges A-B and B-C about different axes. Built from `seed` only, so two rigs
## built with the same arguments differ only in the hinge script.
func _rig(script, seed: int, static_a: bool, iterations: int = 20) -> Dictionary:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = seed
	var w = make_world(Vector3(0.0, -9.81, 0.0))
	w.config.solver_iterations = iterations
	var anchor1: Vector3 = Vector3(0.3, 1.0, -0.2)
	var axis1: Vector3 = Vector3(rng.randf_range(0.2, 1.0), rng.randf_range(-0.5, 0.5), rng.randf_range(-0.8, 0.8)).normalized()
	var a
	if static_a:
		a = make_static(anchor1 + Vector3(-0.4, 0.1, 0.2))
	else:
		a = _box(3.0, anchor1 + Vector3(-0.4, 0.1, 0.2), Quaternion(Vector3.UP, 0.3), rng)
	var b = _box(1.5, anchor1 + Vector3(0.5, -0.2, 0.1), Quaternion(Vector3.RIGHT, 0.2), rng)
	var anchor2: Vector3 = b.position + Vector3(0.4, -0.1, 0.0)
	var axis2: Vector3 = Vector3(rng.randf_range(-1.0, 0.0), rng.randf_range(0.2, 1.0), rng.randf_range(-0.3, 0.3)).normalized()
	var c = _box(0.8, anchor2 + Vector3(0.3, -0.3, 0.1), Quaternion(Vector3.FORWARD, -0.1), rng)
	var bodies: Array = [a, b, c]
	for body in bodies:
		w.add_body(body)
	if not static_a:
		a.linear_velocity = Vector3(rng.randf_range(-0.5, 0.5), 0.0, rng.randf_range(-0.5, 0.5))
	b.angular_velocity = Vector3(rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0))
	c.angular_velocity = Vector3(rng.randf_range(-2.0, 2.0), rng.randf_range(-2.0, 2.0), rng.randf_range(-2.0, 2.0))
	var h1 = _hinge(script, a, b, anchor1, axis1, _perp(axis1))
	var h2 = _hinge(script, b, c, anchor2, axis2, _perp(axis2))
	w.add_constraint(h1)
	w.add_constraint(h2)
	return {"world": w, "bodies": bodies, "hinges": [h1, h2], "axes": [axis1, axis2]}


# --- Digest -----------------------------------------------------------------------------------------------------------------------

func _row_fields(row) -> Array:
	return [row.linear_a, row.angular_a, row.linear_b, row.angular_b, row.bias, row.softness, row.effective_mass, row.accumulated_impulse,
		row.min_impulse, row.max_impulse, row.split_enabled, row.split_bias, row.split_min_impulse, row.split_max_impulse,
		row.split_accumulated_impulse]


## Named components of the complete compared state of a rig (byte arrays; see the comparison rule above).
func _digest(rig: Dictionary) -> Dictionary:
	var out: Dictionary = {}
	var i: int = 0
	for body in rig.bodies:
		out["body%d" % i] = var_to_bytes([body.position, body.orientation, body.linear_velocity, body.angular_velocity,
			body.split_linear_velocity, body.split_angular_velocity])
		i += 1
	i = 0
	for h in rig.hinges:
		var rows: Array = []
		for row in h.rows:
			rows.append(_row_fields(row))
		out["hinge%d_rows" % i] = var_to_bytes(rows)
		out["hinge%d_state" % i] = var_to_bytes([h._angle, h._last_wrapped, h._r_a, h._r_b, h.motor_enabled, h.motor_target_speed,
			h.motor_max_torque, h.limit_enabled, h.lower_limit, h.upper_limit, h.enabled, h.rows.size()])
		i += 1
	return out


## "" when identical, otherwise the name of the first differing component.
func _first_difference(a: Dictionary, b: Dictionary) -> String:
	for key in a:
		if a[key] != b[key]:
			return key
	return ""


# --- Scenario driver -------------------------------------------------------------------------------------------------------------

## Settings applied identically to both rigs before every step. `spec`: motor, limit, toggle (bool), amplitude of the drive torque.
func _apply_settings(rig: Dictionary, step: int, spec: Dictionary) -> void:
	var k: int = 0
	for h in rig.hinges:
		var phase: int = step + 17 * k
		var motor_on: bool = spec.motor
		var limit_on: bool = spec.limit
		var torque_cap: float = 40.0 + 10.0 * k
		var lower: float = -0.35 - 0.1 * k
		var upper: float = 0.30 + 0.1 * k
		if step < spec.get("delay", 0):
			motor_on = false  # motor and limits off at the start, so the first selection skips them
			limit_on = false
		if spec.toggle:
			motor_on = (phase / 37) % 2 == 0
			limit_on = (phase / 53) % 2 == 0
			if phase >= 100 and phase < 125:
				torque_cap = 0.0  # motor_enabled with a zero torque cap: behaves as disabled
		if spec.get("violate", false):
			# Force a violation (limit entering the violated state, split rows active), then release it.
			if phase >= 60 and phase < 110:
				var angle: float = h.angle()
				lower = angle + 0.15
				upper = lower + 0.5
		h.motor_enabled = motor_on
		h.motor_target_speed = 2.5 * sin(float(phase) * 0.11) + 0.5 * k
		h.motor_max_torque = torque_cap
		h.limit_enabled = limit_on
		h.lower_limit = lower
		h.upper_limit = upper
		var axis: Vector3 = rig.axes[k]
		var amplitude: float = spec.amplitude
		rig.bodies[k + 1].apply_torque(axis * (amplitude * sin(float(phase) * 0.07)))
		k += 1


## Runs `steps` steps of one scenario on the optimised and the reference rig. Returns the number of steps with a mismatch (first mismatch
## reported through check()) and a dictionary of non-vacuity counters measured on the OPTIMISED rig.
func _run_pair(label: String, seed: int, static_a: bool, spec: Dictionary, steps: int, mutant_script = null) -> Dictionary:
	var live = _rig(mutant_script if mutant_script != null else LiveHinge, seed, static_a)
	var ref = _rig(RefHinge, seed, static_a)
	var counters: Dictionary = {"mismatch_steps": 0, "limit_impulse_steps": 0, "motor_impulse_steps": 0, "split_limit_steps": 0,
		"skipped_physical_rows": 0, "steps": 0, "first_mismatch": ""}
	for step in steps:
		_apply_settings(live, step, spec)
		_apply_settings(ref, step, spec)
		var ok_live: bool = live.world.step()
		var ok_ref: bool = ref.world.step()
		counters.steps += 1
		if not (ok_live and ok_ref):
			check(false, "%s: step %d aborted (live %s, reference %s)" % [label, step, ok_live, ok_ref])
			counters.mismatch_steps += 1
			break
		var d: String = _first_difference(_digest(live), _digest(ref))
		if d != "":
			counters.mismatch_steps += 1
			if counters.first_mismatch == "":
				counters.first_mismatch = "step %d component %s" % [step, d]
		for h in live.hinges:
			if absf(h.rows[ROW_LOWER].accumulated_impulse) > 0.0 or absf(h.rows[ROW_UPPER].accumulated_impulse) > 0.0:
				counters.limit_impulse_steps += 1
			if absf(h.rows[ROW_MOTOR].accumulated_impulse) > 0.0:
				counters.motor_impulse_steps += 1
			if h.rows[ROW_LOWER].split_enabled or h.rows[ROW_UPPER].split_enabled:
				counters.split_limit_steps += 1
			if mutant_script == null:
				counters.skipped_physical_rows += h.rows.size() - h._physical_rows.size()
	check(counters.mismatch_steps == 0, "%s: optimised hinge equals the reference on every step (first mismatch: %s)" % [label, counters.first_mismatch])
	return counters


# --- Tests: the comparison itself ------------------------------------------------------------------------------------------------

func test_a1_comparison_distinguishes_signed_zero_and_equal_floats() -> void:
	# NOTE: the GDScript parser folds the literal -0.0 to +0.0, so a negative zero must be created at run time (negating a variable).
	var z: float = 0.0
	var nz: float = -z
	check(1.0 / nz < 0.0 and 1.0 / z > 0.0, "the run-time values are really -0.0 and +0.0")
	check(var_to_bytes(z) != var_to_bytes(nz), "var_to_bytes tells +0.0 from -0.0 (byte comparison is signed-zero sensitive)")
	check(z == nz, "numeric == does not (the two comparison modes of the signed-zero test are different)")
	check(var_to_bytes([Vector3(z, 1.0, 2.0)]) != var_to_bytes([Vector3(nz, 1.0, 2.0)]), "also inside a Vector3 in an Array")
	check(var_to_bytes(NAN) == var_to_bytes(NAN), "the same NaN compares equal as bytes")


# --- Tests: selection structure ---------------------------------------------------------------------------------------------------

func test_b1_fresh_hinge_visits_every_row_before_the_first_prepare() -> void:
	var rig = _rig(LiveHinge, 1, true)
	var h = rig.hinges[0]
	check(h.rows.size() == 8, "8 rows")
	check(h._physical_rows.size() == 8 and h._split_rows.is_empty(), "before the first prepare(): all rows physical (as the unoptimised hinge), no split row (split_enabled is false)")
	for i in 8:
		check(h._physical_rows[i] == h.rows[i], "row %d in registration order" % i)


func test_b2_selection_follows_motor_and_limit_state_and_keeps_order_and_identity() -> void:
	var rig = _rig(LiveHinge, 2, true)
	var h = rig.hinges[0]
	var identities: Array = h.rows.duplicate()
	for motor in [false, true]:
		for limit in [false, true]:
			h.motor_enabled = motor
			h.motor_target_speed = 1.0
			h.motor_max_torque = 30.0
			h.limit_enabled = limit
			h.lower_limit = -0.4
			h.upper_limit = 0.4
			check(rig.world.step(), "step (motor %s, limit %s)" % [motor, limit])
			var expected: Array = [0, 1, 2, 3, 4]
			if motor:
				expected.append(ROW_MOTOR)
			if limit:
				expected.append(ROW_LOWER)
				expected.append(ROW_UPPER)
			var actual: Array = []
			for row in h._physical_rows:
				actual.append(h.rows.find(row))
			check(actual == expected, "physical visits motor=%s limit=%s: %s expected %s" % [motor, limit, actual, expected])
			var split_expected: Array = []
			for i in 8:
				if h.rows[i].split_enabled:
					split_expected.append(i)
			var split_actual: Array = []
			for row in h._split_rows:
				split_actual.append(h.rows.find(row))
			check(split_actual == split_expected, "split visits are exactly the split_enabled rows: %s expected %s" % [split_actual, split_expected])
			check(split_actual == [0, 1, 2, 3, 4], "no limit violated: split rows are the 5 always-on rows (%s)" % [split_actual])
			check(h.rows.size() == 8, "public rows collection keeps its 8 rows")
			for i in 8:
				check(h.rows[i] == identities[i], "row %d identity preserved" % i)
			# Inactive rows keep their documented state: bounds [0, 0], exactly zero impulses.
			if not motor:
				check(h.rows[ROW_MOTOR].min_impulse == 0.0 and h.rows[ROW_MOTOR].max_impulse == 0.0 and h.rows[ROW_MOTOR].accumulated_impulse == 0.0, "inactive motor row: bounds [0,0], impulse 0")
			if not limit:
				for r in [ROW_LOWER, ROW_UPPER]:
					check(h.rows[r].max_impulse == 0.0 and h.rows[r].accumulated_impulse == 0.0 and h.rows[r].split_accumulated_impulse == 0.0, "inactive limit row %d: bound 0, impulses 0" % r)


func test_b3_zero_torque_cap_motor_is_not_visited_and_matches_the_reference() -> void:
	var rig = _rig(LiveHinge, 3, true)
	var h = rig.hinges[0]
	h.motor_enabled = true
	h.motor_target_speed = 2.0
	h.motor_max_torque = 0.0
	check(rig.world.step(), "step")
	check(not h._physical_rows.has(h.rows[ROW_MOTOR]), "motor_enabled with motor_max_torque == 0 is inactive: same condition as _deactivate()")
	h.motor_max_torque = 25.0
	check(rig.world.step(), "step")
	check(h._physical_rows.has(h.rows[ROW_MOTOR]), "motor row visited again as soon as the cap is positive")


# --- Tests: trajectory equivalence against the frozen reference -------------------------------------------------------------------

func test_c1_every_motor_and_limit_combination_static_and_dynamic_parent() -> void:
	var seed: int = 100
	var totals: Dictionary = {}
	for motor in [false, true]:
		for limit in [false, true]:
			for static_a in [true, false]:
				seed += 1
				var spec: Dictionary = {"motor": motor, "limit": limit, "toggle": false, "amplitude": 150.0}
				var label: String = "motor=%s limit=%s static_parent=%s" % [motor, limit, static_a]
				var c: Dictionary = _run_pair(label, seed, static_a, spec, 200)
				totals[label] = c
				if limit:
					check(c.limit_impulse_steps > 20, "%s: limits really engage (steps with a nonzero limit impulse: %d)" % [label, c.limit_impulse_steps])
				else:
					check(c.limit_impulse_steps == 0, "%s: no limit impulse without limits" % label)
				if motor:
					check(c.motor_impulse_steps > 100, "%s: the motor really acts (steps with a nonzero motor impulse: %d)" % [label, c.motor_impulse_steps])
				else:
					check(c.motor_impulse_steps == 0, "%s: no motor impulse without a motor" % label)
				if not motor or not limit:
					check(c.skipped_physical_rows > 0, "%s: rows are really skipped (%d row visits per step set)" % [label, c.skipped_physical_rows])


func test_c2_motor_and_limit_toggling_during_the_trajectory_including_reenable_from_zero() -> void:
	for static_a in [true, false]:
		var spec: Dictionary = {"motor": true, "limit": true, "toggle": true, "amplitude": 180.0}
		var c: Dictionary = _run_pair("toggling static_parent=%s" % static_a, 200 + (1 if static_a else 2), static_a, spec, 320)
		check(c.limit_impulse_steps > 20 and c.motor_impulse_steps > 20, "toggling run exercises motor and limits (limit steps %d, motor steps %d)" % [c.limit_impulse_steps, c.motor_impulse_steps])
		check(c.skipped_physical_rows > 0, "toggling run skips rows on some steps")


func test_c3_limits_entering_and_leaving_violation_with_split_impulses() -> void:
	for static_a in [true, false]:
		var spec: Dictionary = {"motor": false, "limit": true, "toggle": false, "violate": true, "amplitude": 60.0}
		var c: Dictionary = _run_pair("violation static_parent=%s" % static_a, 300 + (1 if static_a else 2), static_a, spec, 240)
		check(c.split_limit_steps > 40, "violated limits drive the split channel (steps with split-enabled limit rows: %d)" % c.split_limit_steps)
		var spec_motor: Dictionary = {"motor": true, "limit": true, "toggle": false, "violate": true, "amplitude": 60.0}
		var c2: Dictionary = _run_pair("violation + motor static_parent=%s" % static_a, 310 + (1 if static_a else 2), static_a, spec_motor, 240)
		check(c2.split_limit_steps > 40 and c2.motor_impulse_steps > 20, "violation with an active motor (split steps %d, motor steps %d)" % [c2.split_limit_steps, c2.motor_impulse_steps])


func test_c4_motor_reenabled_from_exactly_zero_starts_from_zero_and_matches() -> void:
	var live = _rig(LiveHinge, 400, true)
	var ref = _rig(RefHinge, 400, true)
	for step in 90:
		var on: bool = step >= 40 and step < 70  # off, on, off
		for rig in [live, ref]:
			var h = rig.hinges[0]
			h.motor_enabled = on
			h.motor_target_speed = 3.0
			h.motor_max_torque = 50.0
			h.limit_enabled = false
		check(live.world.step() and ref.world.step(), "step %d" % step)
		check(_first_difference(_digest(live), _digest(ref)) == "", "re-enable run: identical at step %d (%s)" % [step, _first_difference(_digest(live), _digest(ref))])
		if step == 39:
			check(live.hinges[0].rows[ROW_MOTOR].accumulated_impulse == 0.0, "motor impulse is exactly 0 while the motor was never enabled")
		if step == 40:
			check(live.hinges[0].rows[ROW_MOTOR].accumulated_impulse != 0.0, "the re-enabled motor produces an impulse in its first step")
		if step == 89:
			check(live.hinges[0].rows[ROW_MOTOR].accumulated_impulse == 0.0, "after being disabled again the impulse is exactly 0")


# --- Tests: signed zero and the non-finite fault path ----------------------------------------------------------------------------

## All floats of the bodies of a rig, flat (for the numeric / zero-sign comparison of the signed-zero test).
func _body_floats(rig: Dictionary) -> PackedFloat64Array:
	var out: PackedFloat64Array = PackedFloat64Array()
	for body in rig.bodies:
		for v in [body.position, body.linear_velocity, body.angular_velocity, body.split_linear_velocity, body.split_angular_velocity]:
			out.append_array(PackedFloat64Array([v.x, v.y, v.z]))
		out.append_array(PackedFloat64Array([body.orientation.x, body.orientation.y, body.orientation.z, body.orientation.w]))
	return out


## Documented deviation (a): a skipped row no longer adds +-0.0 to the velocities, so the SIGN of an exactly-zero velocity component can differ from
## the reference (the reference turns -0.0 into +0.0 through -0.0 + 0.0). This test measures it instead of assuming it: bodies at rest whose
## components are run-time negative zeros, no gravity and no forces, hinges without motor or limits (three skipped rows per hinge), over fixed seeds.
## Required: (1) numeric (==) equality of ALL body floats in every case; (2) every byte-level difference, if one occurs, is a +0.0 / -0.0 pair.
## Measured outcome (recorded in PROFILE_ANALYSIS_D2.md, not asserted: the active rows of the same hinge usually normalise a -0.0 component to
## +0.0 in both worlds, so the byte-level difference is possible but was not observed in these cases): the message of the last check.
func test_d1_signed_zero_difference_is_confined_to_exact_zero_components() -> void:
	var zero: float = 0.0
	var neg: float = -zero
	var cases_with_byte_difference: int = 0
	var cases_numeric_equal: int = 0
	var cases_only_zero_sign_differs: int = 0
	var cases: int = 24
	for seed in cases:
		var live = _rig(LiveHinge, 800 + seed, seed % 2 == 0)
		var ref = _rig(RefHinge, 800 + seed, seed % 2 == 0)
		var rng: RandomNumberGenerator = RandomNumberGenerator.new()
		rng.seed = 900 + seed
		for k in 2:
			var lin: Vector3 = Vector3(neg if rng.randi() % 2 == 0 else zero, neg if rng.randi() % 2 == 0 else zero, neg if rng.randi() % 2 == 0 else zero)
			var ang: Vector3 = Vector3(neg if rng.randi() % 2 == 0 else zero, neg if rng.randi() % 2 == 0 else zero, neg if rng.randi() % 2 == 0 else zero)
			for rig in [live, ref]:
				var body = rig.bodies[k + 1]
				body.linear_velocity = lin
				body.angular_velocity = ang
		for rig in [live, ref]:
			rig.world.config.gravity = Vector3.ZERO
			if seed % 3 == 0:  # also a motor-only configuration (motor row visited, limit rows skipped)
				rig.hinges[0].motor_enabled = true
				rig.hinges[0].motor_target_speed = 0.0
				rig.hinges[0].motor_max_torque = 10.0
		var ok: bool = live.world.step() and ref.world.step()
		check(ok, "signed-zero case %d: steps complete" % seed)
		var fl: PackedFloat64Array = _body_floats(live)
		var fr: PackedFloat64Array = _body_floats(ref)
		var numeric_equal: bool = true
		var only_zero_sign: bool = true
		var byte_differs: bool = false
		for i in fl.size():
			if not (fl[i] == fr[i]):
				numeric_equal = false
			if var_to_bytes(fl[i]) != var_to_bytes(fr[i]):
				byte_differs = true
				if not (fl[i] == 0.0 and fr[i] == 0.0):
					only_zero_sign = false
		if numeric_equal:
			cases_numeric_equal += 1
		if byte_differs:
			cases_with_byte_difference += 1
		if only_zero_sign:
			cases_only_zero_sign_differs += 1
	check(cases_numeric_equal == cases, "numeric (==) equality of all body floats in all %d cases (got %d)" % [cases, cases_numeric_equal])
	check(cases_only_zero_sign_differs == cases, "every byte-level difference is a +0.0 / -0.0 pair (%d of %d cases)" % [cases_only_zero_sign_differs, cases])
	check(true, "measurement: byte-level (var_to_bytes) differences in %d of %d cases" % [cases_with_byte_difference, cases])
	print("D3-1 signed-zero measurement: byte-level differences in %d of %d cases, numeric equality in %d" % [cases_with_byte_difference, cases, cases_numeric_equal])


func _fault_rig(script, seed: int, all_active: bool) -> Dictionary:
	var rig: Dictionary = _rig(script, seed, true)
	var h = rig.hinges[0]
	if all_active:
		h.motor_enabled = true
		h.motor_target_speed = 1.5
		h.motor_max_torque = 30.0
		h.limit_enabled = true
		h.lower_limit = -0.5
		h.upper_limit = 0.5
	var injector = FaultInjector.new(rig.bodies[1], rig.bodies[2])
	injector.victim = rig.bodies[2]
	injector.watched = h
	rig.world.add_constraint(injector)
	rig["injector"] = injector
	return rig


## D2 6.1: with a non-finite velocity the reference writes NaN into the accumulated impulse of its INACTIVE rows, the optimised hinge leaves them
## at 0. The step is aborted either way and the warm-start reset zeroes every impulse, so after the abort (and after recovery) the two worlds
## are identical byte for byte.
func test_e1_non_finite_fault_aborts_and_leaves_no_persistent_state_difference() -> void:
	for all_active in [false, true]:
		var live = _fault_rig(LiveHinge, 600, all_active)
		var ref = _fault_rig(RefHinge, 600, all_active)
		var tag: String = "all rows active" if all_active else "inactive motor and limit rows"
		for step in 30:
			check(live.world.step() and ref.world.step(), "%s: warm-up step %d" % [tag, step])
		check(_first_difference(_digest(live), _digest(ref)) == "", "%s: identical before the fault" % tag)
		# Arm the fault for the next step: NaN velocity after the first solver iteration.
		for rig in [live, ref]:
			rig.injector.armed = true
			rig.injector.calls = 0
			rig.injector.trigger_call = 1
		var ok_live: bool = live.world.step()
		var ok_ref: bool = ref.world.step()
		check(not ok_live and not ok_ref, "%s: both worlds abort the step (live %s, reference %s)" % [tag, ok_live, ok_ref])
		check(live.world.numerical_fault != "" and live.world.numerical_fault == ref.world.numerical_fault,
			"%s: the same fault is reported (live: %s)" % [tag, live.world.numerical_fault])
		check(live.world.numerical_fault.contains("after the constraint solve"), "%s: detected after the solve" % tag)
		# Inside the aborted step: the reference carries NaN in its inactive rows at finish(), the optimised hinge does not (documented deviation).
		var il: Array = live.injector.impulses_at_finish
		var ir: Array = ref.injector.impulses_at_finish
		check(il.size() == 8 and ir.size() == 8, "%s: finish() snapshots of all 8 rows" % tag)
		var nan_in_ref: int = 0
		var nan_in_live: int = 0
		var differing_inactive_only: bool = true
		for i in 8:
			if is_nan(ir[i]):
				nan_in_ref += 1
			if is_nan(il[i]):
				nan_in_live += 1
			var inactive: bool = (i == ROW_MOTOR and not all_active) or ((i == ROW_LOWER or i == ROW_UPPER) and not all_active)
			if var_to_bytes(il[i]) != var_to_bytes(ir[i]) and not inactive:
				differing_inactive_only = false
		check(nan_in_ref > 0, "%s: the fault really propagated through the reference rows (%d NaN impulses)" % [tag, nan_in_ref])
		if all_active:
			check(nan_in_live == nan_in_ref, "%s: every row is visited, so the NaN pattern is identical (%d)" % [tag, nan_in_live])
		else:
			check(nan_in_live == nan_in_ref - 3, "%s: the 3 inactive rows stay at 0 in the optimised hinge (NaN rows: live %d, reference %d)" % [tag, nan_in_live, nan_in_ref])
			check(il[ROW_MOTOR] == 0.0 and il[ROW_LOWER] == 0.0 and il[ROW_UPPER] == 0.0, "%s: skipped rows keep their exact 0 impulse" % tag)
		check(differing_inactive_only, "%s: no other row differs between the two at finish()" % tag)
		# After the abort: restored state, warm-start reset. Complete state equality, bytes.
		var d_abort: String = _first_difference(_digest(live), _digest(ref))
		check(d_abort == "", "%s: identical state after the abort and the warm-start reset (%s)" % [tag, d_abort])
		for h in live.hinges:
			for row in h.rows:
				check(row.accumulated_impulse == 0.0 and row.split_accumulated_impulse == 0.0, "%s: every carried impulse is exactly 0 after the reset" % tag)
		# Recovery: clear the fault, disarm, run on; identical at every step.
		for rig in [live, ref]:
			rig.injector.armed = false
			rig.world.clear_numerical_fault()
		for step in 120:
			check(live.world.step() and ref.world.step(), "%s: recovery step %d" % [tag, step])
			var d: String = _first_difference(_digest(live), _digest(ref))
			check(d == "", "%s: identical at recovery step %d (%s)" % [tag, step, d])


func test_e2_fault_in_a_later_iteration_and_in_the_all_inactive_case_also_leaves_no_difference() -> void:
	# The fault appears in the LAST physical iteration (trigger call 20): only the final row visits see NaN.
	var live = _fault_rig(LiveHinge, 610, false)
	var ref = _fault_rig(RefHinge, 610, false)
	for step in 10:
		check(live.world.step() and ref.world.step(), "warm-up %d" % step)
	for rig in [live, ref]:
		rig.injector.armed = true
		rig.injector.trigger_call = 20
	check(not live.world.step() and not ref.world.step(), "both abort (NaN written in the last physical iteration, seen by the split pass or by the check)")
	check(_first_difference(_digest(live), _digest(ref)) == "", "identical after the abort")
	for rig in [live, ref]:
		rig.injector.armed = false
		rig.world.clear_numerical_fault()
	for step in 60:
		check(live.world.step() and ref.world.step(), "recovery %d" % step)
		check(_first_difference(_digest(live), _digest(ref)) == "", "identical at recovery step %d" % step)


# --- Tests: defect injection (the oracle must catch the regression class) --------------------------------------------------------

func _mutant_detected(label: String, script, spec: Dictionary, configure: Callable) -> void:
	# `configure` sets the mutant's fields through the first hinge of the rig built from `script`; here the rig is built by _run_pair, so the
	# mutation parameters are static for the script. Returns via check().
	var c: Dictionary = _run_pair_mutant(label, script, spec, configure)
	check(c.mismatch_steps > 0, "DEFECT INJECTION: %s is detected by the equivalence comparison (%d mismatching steps, first: %s)" % [label, c.mismatch_steps, c.first_mismatch])


## Like _run_pair() but reports mismatches instead of failing the test, and lets `configure` tune the mutant hinges after construction.
func _run_pair_mutant(_label: String, script, spec: Dictionary, configure: Callable) -> Dictionary:
	var live = _rig(script, 700, true)
	var ref = _rig(RefHinge, 700, true)
	for h in live.hinges:
		configure.call(h)
	var result: Dictionary = {"mismatch_steps": 0, "first_mismatch": ""}
	for step in 240:
		_apply_settings(live, step, spec)
		_apply_settings(ref, step, spec)
		live.world.step()
		ref.world.step()
		var d: String = _first_difference(_digest(live), _digest(ref))
		if d != "":
			result.mismatch_steps += 1
			if result.first_mismatch == "":
				result.first_mismatch = "step %d %s" % [step, d]
	return result


func test_f1_defect_injection_dropping_an_active_row_is_detected() -> void:
	var spec_all: Dictionary = {"motor": true, "limit": true, "toggle": false, "violate": true, "amplitude": 120.0}
	var cases: Array = [
		["active motor row dropped from the physical list", ROW_MOTOR, false],
		["engaged lower limit row dropped from the physical list", ROW_LOWER, false],
		["engaged upper limit row dropped from the physical list", ROW_UPPER, false],
		["anchor row 0 dropped from the physical list", 0, false],
		["axis-alignment row 4 dropped from the physical list", 4, false],
		["violated lower limit row dropped from the split list", ROW_LOWER, true],
		["violated upper limit row dropped from the split list", ROW_UPPER, true],
		["anchor row 2 dropped from the split list", 2, true],
		["axis-alignment row 3 dropped from the split list", 3, true],
	]
	for c in cases:
		var row_index: int = c[1]
		var split: bool = c[2]
		var configure: Callable = func(h) -> void:
			h.drop_row = row_index
			h.drop_split = split
		_mutant_detected(c[0], DropRowHinge, spec_all, configure)


func test_f2_defect_injection_stale_selection_is_detected() -> void:
	# Frozen at the first prepare with motor and limits OFF (rows skipped); from step 40 they are ON in the reference but never visited by the mutant.
	var spec: Dictionary = {"motor": true, "limit": true, "toggle": false, "delay": 40, "amplitude": 150.0}
	_mutant_detected("stale selection (lists never rebuilt after the first prepare)", StaleSelectionHinge, spec, func(_h) -> void: pass)


func test_f3_the_unmutated_live_hinge_passes_the_same_harness() -> void:
	# Control for f1/f2: the identical harness with the real hinge reports no mismatch, so a detection above is caused by the defect alone.
	var spec: Dictionary = {"motor": true, "limit": true, "toggle": true, "violate": true, "amplitude": 150.0}
	var c: Dictionary = _run_pair_mutant("control", LiveHinge, spec, func(_h) -> void: pass)
	check(c.mismatch_steps == 0, "control: no mismatch with the real hinge (%d, %s)" % [c.mismatch_steps, c.first_mismatch])


# --- Test: whole motorcycle with reference hinges ------------------------------------------------------------------------------

## Replaces the four hinges of `asm.world` by reference hinges with identical frames, tracker state and settings, at the same index of
## `world.constraints`. The assembly's own fields are typed to the live hinge script, so the reference hinges are returned in a dictionary
## (name -> hinge) and only the (untyped) steering reference of the controls is redirected.
func _swap_hinges_for_reference(asm) -> Dictionary:
	var refs: Dictionary = {}
	for n in ["steering_joint", "swingarm_joint", "front_axle_joint", "rear_axle_joint"]:
		var live = asm.get(n)
		var ref = RefHinge.new(live.body_a, live.body_b, live.local_anchor_a, live.local_anchor_b, live.local_axis_a, live.local_axis_b,
			live.local_reference_a, live.local_reference_b)
		# The constructor normalises again: copy the live hinge's exact frame vectors and tracker state so both start bit-identical.
		ref.local_axis_a = live.local_axis_a
		ref.local_axis_b = live.local_axis_b
		ref.local_reference_a = live.local_reference_a
		ref.local_reference_b = live.local_reference_b
		ref._angle = live._angle
		ref._last_wrapped = live._last_wrapped
		ref.limit_enabled = live.limit_enabled
		ref.lower_limit = live.lower_limit
		ref.upper_limit = live.upper_limit
		ref.motor_enabled = live.motor_enabled
		ref.motor_target_speed = live.motor_target_speed
		ref.motor_max_torque = live.motor_max_torque
		var idx: int = asm.world.constraints.find(live)
		check(idx >= 0, "hinge %s is registered in the world" % n)
		asm.world.constraints[idx] = ref
		refs[n] = ref
	asm.controls.steering_joint = refs["steering_joint"]
	return refs


func _bike_digest(asm, hinges: Array) -> Dictionary:
	var out: Dictionary = {}
	var i: int = 0
	for body in asm.world.bodies:
		out["body%d" % i] = var_to_bytes([body.position, body.orientation, body.linear_velocity, body.angular_velocity,
			body.split_linear_velocity, body.split_angular_velocity])
		i += 1
	i = 0
	for h in hinges:
		var rows: Array = []
		for row in h.rows:
			rows.append(_row_fields(row))
		out["hinge%d_rows" % i] = var_to_bytes(rows)
		out["hinge%d_state" % i] = var_to_bytes([h._angle, h._last_wrapped, h.motor_enabled, h.motor_target_speed, h.motor_max_torque])
		i += 1
	return out


func test_g1_motorcycle_with_live_hinges_equals_motorcycle_with_reference_hinges() -> void:
	# Manual steering with neutral stretches (motor on and off), throttle, then the PID steering mode (motor on, setpoint changes).
	var live_world = SimWorld.new()
	var ref_world = SimWorld.new()
	var live = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), live_world)
	var ref = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), ref_world)
	check(live != null and ref != null, "motorcycles built")
	var ref_hinges: Dictionary = _swap_hinges_for_reference(ref)
	var live_list: Array = [live.steering_joint, live.swingarm_joint, live.front_axle_joint, live.rear_axle_joint]
	var ref_list: Array = [ref_hinges.steering_joint, ref_hinges.swingarm_joint, ref_hinges.front_axle_joint, ref_hinges.rear_axle_joint]
	var steering_rows_skipped: int = 0
	var mismatches: int = 0
	var first: String = ""
	for step in 420:
		var steer: float = 0.0
		if step < 300:
			steer = 0.4 if (step / 40) % 3 == 1 else (-0.7 if (step / 40) % 3 == 2 else 0.0)
		elif step == 300:
			live.controls.set_mode(live.controls.Mode.STEERING_ANGLE)
			ref.controls.set_mode(ref.controls.Mode.STEERING_ANGLE)
			live.controls.set_pid_setpoint(0.15)
			ref.controls.set_pid_setpoint(0.15)
		elif step == 360:
			live.controls.set_pid_setpoint(-0.1)
			ref.controls.set_pid_setpoint(-0.1)
		for a in [live, ref]:
			a.controls.set_inputs(0.5, 0.0, steer)
		var ok_live: bool = live_world.step()
		var ok_ref: bool = ref_world.step()
		if not (ok_live and ok_ref):
			check(false, "motorcycle step %d aborted (%s, %s)" % [step, ok_live, ok_ref])
			break
		var diff: String = _first_difference(_bike_digest(live, live_list), _bike_digest(ref, ref_list))
		if diff != "":
			mismatches += 1
			if first == "":
				first = "step %d component %s" % [step, diff]
		steering_rows_skipped += 8 - live.steering_joint._physical_rows.size()
	check(mismatches == 0, "motorcycle: live hinges equal reference hinges on every one of 420 steps (first mismatch: %s)" % first)
	check(steering_rows_skipped > 0, "the motorcycle run really skips rows (%d steering-hinge row visits per step skipped over the run)" % steering_rows_skipped)
