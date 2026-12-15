extends "res://Tests/sim_test_case.gd"
## M2.5.4 Stage D3-2: the tyre normal rows use a ONE-SIDED update (VelocityJacobianRow.solve_one_sided(), body A omitted) only while the ground
## body is verified inert AND every ground-side Jacobian it omits is finite at prepare() (TirePatchNormalSupport._ground_inert); every other case runs the
## unchanged general two-body update.
## The oracles are FROZEN copies of the code before this change: Tests/reference_velocity_jacobian_row_d3.gd (the row at ff8fa8d) and
## Tests/reference_tire_patch_normal_support_d3.gd (the support with its normal rows pinned to the general update).
##
## COMPARISON RULE: byte equality of `var_to_bytes` (exact float bit patterns: +0.0 and -0.0 DIFFER, no tolerance), with two documented exceptions
## that are measured, not assumed: (1) the sign of an exactly-zero value (the sum ((+-0) + B1) + B2 of the general update equals B1 + B2 only in value);
## (2) NaN payloads in the non-finite row cases (any NaN equals any NaN there). Everything else in the compared state (poses, velocities, all row
## fields, impulses, warm-start state, row order and count) must be bit-identical on every step.

const TireGeometry = preload("res://Simulation/Motorcycle/tire_geometry.gd")
const TirePatchNormalSupport = preload("res://Simulation/Motorcycle/tire_patch_normal_support.gd")
const RefSupport = preload("res://Tests/reference_tire_patch_normal_support_d3.gd")
const VelocityJacobianRow = preload("res://Simulation/Solver/velocity_jacobian_row.gd")
const RefRow = preload("res://Tests/reference_velocity_jacobian_row_d3.gd")
const TireModel = preload("res://Simulation/Motorcycle/tire_model.gd")
const MotorcycleConfig = preload("res://Simulation/Motorcycle/motorcycle_config.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")

const R: float = 0.31
const W: float = 0.18
const RHO: float = 0.10
const DT: float = 1.0 / 120.0
const K_A: float = 4.0e6
const C_A: float = 1.0e5
const D_MAX: float = 0.05
const MU_S: float = 0.8
const LIGHT: float = 15.0
const ROW_FIELDS: Array = ["linear_a", "angular_a", "linear_b", "angular_b", "velocity_angular_a", "velocity_angular_b", "bias", "softness",
	"effective_mass", "accumulated_impulse", "min_impulse", "max_impulse", "split_enabled", "split_bias", "split_min_impulse", "split_max_impulse",
	"split_accumulated_impulse"]
const SKIP_VARS: Array = ["_ground_inert", "profiler", "body_a", "body_b"]


# --- Defect mutants ---------------------------------------------------------------------------------------------------------------

## Defect: the guard is bypassed (the one-sided path is used for any ground).
class AlwaysOneSidedSupport extends "res://Simulation/Motorcycle/tire_patch_normal_support.gd":
	func _ground_is_inert() -> bool:
		return true


## Defect: the guard is evaluated once (first prepare) and never again.
class StaleGuardSupport extends "res://Simulation/Motorcycle/tire_patch_normal_support.gd":
	var mut_evaluated: bool = false
	var mut_value: bool = false

	func _ground_is_inert() -> bool:
		if not mut_evaluated:
			mut_evaluated = true
			mut_value = super()
		return mut_value


## Defect: the guard ignores the velocities (only the labels are checked: "static").
class LabelOnlyGuardSupport extends "res://Simulation/Motorcycle/tire_patch_normal_support.gd":
	func _ground_is_inert() -> bool:
		return body_a.inverse_mass == 0.0


## Defect (the review finding on PR #39): the guard checks only that the ground is inert and ignores whether the omitted ground-side Jacobians are finite.
class InertOnlyGuardSupport extends "res://Simulation/Motorcycle/tire_patch_normal_support.gd":
	func _omitted_a_terms_finite() -> bool:
		return true


## Row defects: solve_one_sided() measuring the wrench Jacobian instead of the velocity-side one; and one that drops the bound clamp.
class WrenchInCdotRow extends "res://Simulation/Solver/velocity_jacobian_row.gd":
	func solve_one_sided() -> void:
		var bb: SimRigidBody = body_b
		var cdot: float = linear_b.dot(bb.linear_velocity) + angular_b.dot(bb.angular_velocity)
		var delta: float = -effective_mass * (cdot + bias + softness * accumulated_impulse)
		var new_total: float = clampf(accumulated_impulse + delta, min_impulse, max_impulse)
		delta = new_total - accumulated_impulse
		accumulated_impulse = new_total
		bb.linear_velocity += linear_b * (bb.inverse_mass * delta)
		bb.angular_velocity += bb.inverse_inertia_world * (angular_b * delta)


class NoClampRow extends "res://Simulation/Solver/velocity_jacobian_row.gd":
	func solve_one_sided() -> void:
		var bb: SimRigidBody = body_b
		var cdot: float = linear_b.dot(bb.linear_velocity) + velocity_angular_b.dot(bb.angular_velocity)
		var delta: float = -effective_mass * (cdot + bias + softness * accumulated_impulse)
		accumulated_impulse = accumulated_impulse + delta
		bb.linear_velocity += linear_b * (bb.inverse_mass * delta)
		bb.angular_velocity += bb.inverse_inertia_world * (angular_b * delta)


## Test constraint: writes NaN into the wheel velocity during the first iteration of an armed step (a fault INSIDE the solve).
class FaultInjector extends "res://Simulation/Solver/sim_constraint.gd":
	var victim = null
	var armed: bool = false

	func solve_iteration() -> void:
		if armed:
			armed = false
			victim.linear_velocity = Vector3(NAN, NAN, NAN)


# --- Fixtures -----------------------------------------------------------------------------------------------------------------------

func geo() -> TireGeometry:
	return TireGeometry.new(W, RHO)


## One wheel on the static ground plane. opts: height, yaw, camber, velocity, omega, spin, no_tire, dmax, ground_velocity, ground_omega.
func _rig(script, opts: Dictionary = {}) -> Dictionary:
	var q: Quaternion = Quaternion(Vector3.UP, opts.get("yaw", 0.0)) * Quaternion(Vector3(0.0, 0.0, 1.0), opts.get("camber", 0.0))
	var w: SimWorld = make_world(Vector3(0.0, -9.81, 0.0))
	w.config.solver_iterations = 20
	var ground: SimRigidBody = make_static()
	var wheel: SimRigidBody = make_body(LIGHT, MotorcycleConfig.wheel_inertia(LIGHT, R, 0.75 * R, W), Vector3(0.0, opts.get("height", R), 0.0), q)
	var u: Vector3 = q * Vector3.RIGHT
	wheel.linear_velocity = opts.get("velocity", Vector3.ZERO)
	wheel.angular_velocity = -u * opts.get("spin", 0.0) + opts.get("omega", Vector3.ZERO)
	if opts.has("ground_position"):
		ground.position = opts["ground_position"]
	if opts.has("wheel_position"):
		wheel.position = opts["wheel_position"]
	ground.linear_velocity = opts.get("ground_velocity", Vector3.ZERO)
	ground.angular_velocity = opts.get("ground_omega", Vector3.ZERO)
	w.add_body(ground)
	w.add_body(wheel)
	var support = script.new(ground, wheel, geo(), R, Vector3.ZERO, Vector3.UP, K_A, C_A, opts.get("dmax", D_MAX), 9, 48)
	if not opts.get("no_tire", false):
		support.tire = MotorcyclePrototype.tire_spec(R).duplicate_spec()
		support.surface_friction = MU_S
	support.plane_normal = Vector3.UP
	var errors: PackedStringArray = support.validate()
	check(errors.is_empty(), "fixture support is valid (%s)" % "; ".join(errors))
	w.add_constraint(support)
	return {"world": w, "ground": ground, "wheel": wheel, "support": support}


func _ser(v, out: Array, depth: int) -> void:
	if depth > 4:
		return
	match typeof(v):
		TYPE_BOOL, TYPE_INT, TYPE_FLOAT, TYPE_VECTOR2, TYPE_VECTOR3, TYPE_QUATERNION, TYPE_BASIS, TYPE_PACKED_FLOAT32_ARRAY, TYPE_PACKED_FLOAT64_ARRAY, \
				TYPE_PACKED_INT32_ARRAY, TYPE_PACKED_VECTOR3_ARRAY, TYPE_STRING, TYPE_NIL, TYPE_TRANSFORM3D:
			out.append(v)
		TYPE_ARRAY:
			var sub: Array = []
			for e in v:
				_ser(e, sub, depth + 1)
			out.append(sub)
		TYPE_DICTIONARY:
			var sub: Array = []
			for k in v:
				sub.append(str(k))
				_ser(v[k], sub, depth + 1)
			out.append(sub)
		TYPE_OBJECT:
			if v != null and "accumulated_impulse" in v:
				var f: Array = []
				for name in ROW_FIELDS:
					f.append(v.get(name))
				out.append(f)


## Named byte components of the complete compared state of a rig: both bodies and every script variable of the support (rows of every kind field by
## field; the warm-start dictionary of rows; tangential carried impulses; aggregate; tyre response state), minus the variables that exist only
## in the optimised code (_ground_inert) or in a mutant (mut_*).
func _digest(rig: Dictionary) -> Dictionary:
	var out: Dictionary = {}
	var i: int = 0
	for body in [rig.ground, rig.wheel]:
		out["body%d" % i] = var_to_bytes([body.position, body.orientation, body.linear_velocity, body.angular_velocity,
			body.split_linear_velocity, body.split_angular_velocity])
		i += 1
	var s = rig.support
	var items: Array = []
	for p in s.get_property_list():
		if (p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE) == 0:
			continue
		var n: String = p.name
		if n in SKIP_VARS or n.begins_with("mut_"):
			continue
		var part: Array = [n]
		_ser(s.get(n), part, 0)
		out["support." + n] = var_to_bytes(part)
	return out


func _first_difference(a: Dictionary, b: Dictionary) -> String:
	for key in a:
		if a[key] != b[key]:
			return key
	return ""


## Runs `steps` world steps of the same rig built with two supports; `before_step` (Callable(step, rig)) applies identical changes to both rigs.
## Returns counters measured on the first (optimised) rig. Reports the first mismatch through check().
func _run_pair(label: String, opts: Dictionary, steps: int, script_a = TirePatchNormalSupport, script_b = RefSupport, before_step: Callable = Callable(),
		expect_equal: bool = true) -> Dictionary:
	var a: Dictionary = _rig(script_a, opts)
	var b: Dictionary = _rig(script_b, opts)
	var c: Dictionary = {"mismatch_steps": 0, "first_mismatch": "", "row_steps": 0, "bottomed_steps": 0, "one_sided_steps": 0, "general_steps": 0,
		"max_rows": 0, "steps": 0}
	for step in steps:
		if before_step.is_valid():
			before_step.call(step, a)
			before_step.call(step, b)
		var ok_a: bool = a.world.step()
		var ok_b: bool = b.world.step()
		c.steps += 1
		if not (ok_a and ok_b):
			check(false, "%s: step %d aborted (%s, %s)" % [label, step, ok_a, ok_b])
			break
		var d: String = _first_difference(_digest(a), _digest(b))
		if d != "":
			c.mismatch_steps += 1
			if c.first_mismatch == "":
				c.first_mismatch = "step %d component %s" % [step, d]
		var s = a.support
		if s.rows.size() > 0:
			c.row_steps += 1
			if s.bottomed_sample_count() > 0:
				c.bottomed_steps += 1
			if s._ground_inert:
				c.one_sided_steps += 1
			else:
				c.general_steps += 1
		c.max_rows = maxi(c.max_rows, s.rows.size())
	if expect_equal:
		check(c.mismatch_steps == 0, "%s: equals the frozen reference on every step (first mismatch: %s)" % [label, c.first_mismatch])
	return c


# --- Row level --------------------------------------------------------------------------------------------------------------------

func _row_floats(row, a, b) -> PackedFloat64Array:
	var out: PackedFloat64Array = PackedFloat64Array()
	for name in ["bias", "softness", "effective_mass", "accumulated_impulse", "min_impulse", "max_impulse"]:
		out.append(row.get(name))
	for v in [b.linear_velocity, b.angular_velocity, a.linear_velocity, a.angular_velocity]:
		out.append_array(PackedFloat64Array([v.x, v.y, v.z]))
	return out


func _row_bytes(row, a, b) -> PackedByteArray:
	var f: Array = []
	for name in ROW_FIELDS:
		f.append(row.get(name))
	return var_to_bytes([f, b.linear_velocity, b.angular_velocity, a.linear_velocity, a.angular_velocity, b.split_linear_velocity, b.split_angular_velocity])


## Two bodies pairs with identical state and a random row on each. kind: inert (static, zero velocities), moving (static, non-zero velocities),
## dynamic (a dynamic body A with non-zero velocities). bounds: "free" [0, 1e9], "bottoming" [0, small] (clamps), "closed" [0, 0].
func _row_case(script_row, seed: int, kind: String, bounds: String, special: String = "") -> Dictionary:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = seed
	var out: Dictionary = {}
	var bodies: Array = []
	for copy in 2:
		var a: SimRigidBody
		if kind == "dynamic":
			a = make_body(rng_mass(seed), Basis.from_scale(rng_inertia(seed)), Vector3(0.1, 0.2, 0.3))
		else:
			a = make_static(Vector3(0.0, 0.0, 0.0))
		var b: SimRigidBody = make_body(15.0, MotorcycleConfig.wheel_inertia(15.0, R, 0.75 * R, W), Vector3(0.0, 0.3, 0.0), Quaternion(Vector3.UP, 0.4))
		bodies.append([a, b])
	var r2: RandomNumberGenerator = RandomNumberGenerator.new()
	r2.seed = seed + 7
	var v_b: Vector3 = Vector3(r2.randf_range(-3, 3), r2.randf_range(-3, 3), r2.randf_range(-3, 3))
	var w_b: Vector3 = Vector3(r2.randf_range(-20, 20), r2.randf_range(-20, 20), r2.randf_range(-20, 20))
	var v_a: Vector3 = Vector3.ZERO
	var w_a: Vector3 = Vector3.ZERO
	if kind != "inert":
		v_a = Vector3(r2.randf_range(-2, 2), r2.randf_range(-2, 2), r2.randf_range(-2, 2))
		w_a = Vector3(r2.randf_range(-5, 5), r2.randf_range(-5, 5), r2.randf_range(-5, 5))
	match special:
		"nan":
			v_b = Vector3(NAN, 1.0, 2.0)
		"inf":
			v_b = Vector3(INF, -INF, 0.0)
		"overflow":
			v_b = Vector3(1.0e30, -1.0e30, 1.0e30)
			w_b = Vector3(1.0e30, 1.0e30, -1.0e30)
	var jac: Array = []
	for k in 6:
		jac.append(Vector3(r2.randf_range(-1, 1), r2.randf_range(-1, 1), r2.randf_range(-1, 1)))
	var em: float = r2.randf_range(0.01, 5.0)
	var bias: float = r2.randf_range(-3.0, 3.0)
	var soft: float = r2.randf_range(0.0, 0.01)
	var acc: float = r2.randf_range(0.0, 2.0)
	var max_imp: float = 1.0e9
	if bounds == "bottoming":
		max_imp = r2.randf_range(0.2, 1.5)
		acc = minf(acc, max_imp)
	elif bounds == "closed":
		max_imp = 0.0
		acc = 0.0
	if special == "overflow":
		em = 1.0e30
	var rows: Array = []
	for copy in 2:
		var a2: SimRigidBody = bodies[copy][0]
		var b2: SimRigidBody = bodies[copy][1]
		a2.linear_velocity = v_a
		a2.angular_velocity = w_a
		b2.linear_velocity = v_b
		b2.angular_velocity = w_b
		var row = (script_row if copy == 0 else RefRow).new(a2, b2)
		row.linear_a = jac[0]
		row.angular_a = jac[1]
		row.linear_b = jac[2]
		row.angular_b = jac[3]
		row.velocity_angular_a = jac[4]
		row.velocity_angular_b = jac[5]
		row.effective_mass = em
		row.bias = bias
		row.softness = soft
		row.accumulated_impulse = acc
		row.min_impulse = 0.0
		row.max_impulse = max_imp
		rows.append(row)
	out["rows"] = rows
	out["bodies"] = bodies
	return out


func rng_mass(seed: int) -> float:
	return 3.0 + float(seed % 7)


func rng_inertia(seed: int) -> Vector3:
	return Vector3(0.2 + 0.01 * float(seed % 5), 0.3, 0.25 + 0.02 * float(seed % 3))


## Steps `n` solves: the optimised row calls `method`, the frozen reference its general solve(). Returns {bytes_equal, numeric_equal,
## only_zero_sign, b_equal (row fields and body B, values equal or both NaN), ground_ok (ground velocities bytewise equal, or - non-finite inputs only -
## the frozen row wrote NaN into the ground velocity while the one-sided row left it at exactly 0)}.
func _row_compare(script_row, seed: int, kind: String, bounds: String, method: String, n: int = 6, special: String = "") -> Dictionary:
	var c: Dictionary = _row_case(script_row, seed, kind, bounds, special)
	var live = c.rows[0]
	var ref = c.rows[1]
	var la = c.bodies[0][0]
	var lb = c.bodies[0][1]
	var ra = c.bodies[1][0]
	var rb = c.bodies[1][1]
	var res: Dictionary = {"bytes_equal": true, "numeric_equal": true, "only_zero_sign": true, "b_equal": true, "ground_ok": true}
	for i in n:
		live.call(method)
		ref.solve()
		if _row_bytes(live, la, lb) != _row_bytes(ref, ra, rb):
			res.bytes_equal = false
		var fl: PackedFloat64Array = _row_floats(live, la, lb)
		var fr: PackedFloat64Array = _row_floats(ref, ra, rb)
		for k in fl.size():
			var x: float = fl[k]
			var y: float = fr[k]
			var is_ground: bool = k >= 12
			if is_nan(x) or is_nan(y):
				if is_ground:
					if not (is_nan(y) and x == 0.0):
						res.ground_ok = false
				elif is_nan(x) != is_nan(y):
					res.b_equal = false
				res.numeric_equal = false
				res.only_zero_sign = false
				continue
			if x != y:
				res.numeric_equal = false
				res.only_zero_sign = false
				if is_ground:
					res.ground_ok = false
				else:
					res.b_equal = false
			elif var_to_bytes(x) != var_to_bytes(y):
				if x != 0.0:
					res.only_zero_sign = false
				if is_ground:
					res.ground_ok = false
				else:
					res.b_equal = false
	return res


func test_a1_one_sided_row_equals_the_frozen_row_for_an_inert_ground_bytewise() -> void:
	var cases: int = 0
	var byte_equal: int = 0
	var numeric_equal: int = 0
	var zero_sign_only: int = 0
	for bounds in ["free", "bottoming", "closed"]:
		for seed in 40:
			var r: Dictionary = _row_compare(VelocityJacobianRow, 1000 + seed, "inert", bounds, "solve_one_sided")
			cases += 1
			if r.bytes_equal:
				byte_equal += 1
			if r.numeric_equal:
				numeric_equal += 1
			if r.only_zero_sign:
				zero_sign_only += 1
	check(numeric_equal == cases, "numeric equality in all %d cases (got %d)" % [cases, numeric_equal])
	check(zero_sign_only == cases, "every difference is the sign of an exact zero (%d of %d)" % [zero_sign_only, cases])
	check(byte_equal == cases, "byte-level equality in all %d cases (got %d)" % [cases, byte_equal])
	print("D3-2 row-level inert ground: byte-equal %d / numeric-equal %d / zero-sign-only %d of %d cases" % [byte_equal, numeric_equal, zero_sign_only, cases])


func test_a2_row_cases_exercise_unbottomed_clamped_and_closed_rows() -> void:
	# Non-vacuity: the three bound kinds really produce the three regimes (free rows move, bottoming rows hit the clamp, closed rows stay 0).
	var moved: int = 0
	var clamped: int = 0
	var closed_zero: int = 0
	for seed in 30:
		for bounds in ["free", "bottoming", "closed"]:
			var c: Dictionary = _row_case(VelocityJacobianRow, 2000 + seed, "inert", bounds)
			var row = c.rows[0]
			var before: float = row.accumulated_impulse
			for i in 6:
				row.solve_one_sided()
			if bounds == "free" and row.accumulated_impulse != before:
				moved += 1
			if bounds == "bottoming" and is_equal_approx(row.accumulated_impulse, row.max_impulse):
				clamped += 1
			if bounds == "closed" and row.accumulated_impulse == 0.0:
				closed_zero += 1
	check(moved > 20, "free rows change their impulse (%d of 30)" % moved)
	check(clamped > 5, "bottoming rows reach the clamp (%d of 30)" % clamped)
	check(closed_zero == 30, "closed rows stay at 0 (%d of 30)" % closed_zero)


func test_a3_general_update_is_unchanged_for_every_ground_kind() -> void:
	for kind in ["inert", "moving", "dynamic"]:
		for bounds in ["free", "bottoming"]:
			var all_equal: bool = true
			for seed in 25:
				var r: Dictionary = _row_compare(VelocityJacobianRow, 3000 + seed, kind, bounds, "solve")
				if not r.bytes_equal:
					all_equal = false
			check(all_equal, "live solve() equals the frozen row bytewise (%s ground, %s bounds)" % [kind, bounds])


func test_a4_non_finite_and_overflow_inputs_match_the_frozen_row() -> void:
	# Non-finite inputs: the row fields and body B equal the frozen row's (NaN where it gives NaN). Documented difference (fault path only, like D3-1):
	# the general update also writes NaN into the GROUND's velocity (0 * NaN), the one-sided update leaves it at 0; the step is aborted in both and
	# SimWorld restores every body (test_e1). Finite overflow: bytewise identical, ground included.
	for special in ["nan", "inf", "overflow"]:
		for bounds in ["free", "bottoming"]:
			var b_ok: bool = true
			var ground_ok: bool = true
			var bytes_all: bool = true
			for seed in 10:
				var r: Dictionary = _row_compare(VelocityJacobianRow, 4000 + seed, "inert", bounds, "solve_one_sided", 4, special)
				if not r.b_equal:
					b_ok = false
				if not r.ground_ok:
					ground_ok = false
				if not r.bytes_equal:
					bytes_all = false
			check(b_ok, "%s inputs (%s bounds): row fields and body B identical to the frozen row" % [special, bounds])
			check(ground_ok, "%s inputs (%s bounds): the ground velocity is equal, or the frozen row's NaN against an untouched 0" % [special, bounds])
			if special == "overflow":
				check(bytes_all, "overflow inputs (%s bounds): bytewise identical" % bounds)
			print("D3-2 non-finite case %s/%s: bytes equal in all seeds: %s" % [special, bounds, bytes_all])


func test_a5_one_sided_update_on_a_moving_ground_differs_which_is_why_the_guard_exists() -> void:
	# Control for the guard: on a ground that is NOT inert the one-sided update gives different physics (non-vacuity of the whole design).
	# (Rows clamped at their lower bound do not show the difference, hence a fraction of the cases.)
	var differ: int = 0
	for seed in 40:
		var r: Dictionary = _row_compare(VelocityJacobianRow, 5000 + seed, "moving", "free", "solve_one_sided")
		if not r.numeric_equal:
			differ += 1
	check(differ >= 10, "solve_one_sided() on a moving ground differs numerically in %d of 40 cases: it must never run there" % differ)


# --- Guard -------------------------------------------------------------------------------------------------------------------------

func _guard_rig(ground_kind: String) -> Dictionary:
	var opts: Dictionary = {"height": R - 0.01}
	var rig: Dictionary = _rig(TirePatchNormalSupport, opts)
	var g = rig.ground
	match ground_kind:
		"linear": g.linear_velocity = Vector3(0.0, 0.0, 1.0e-9)
		"angular": g.angular_velocity = Vector3(0.0, 1.0e-9, 0.0)
		"nan_linear": g.linear_velocity = Vector3(NAN, 0.0, 0.0)
		"nan_angular": g.angular_velocity = Vector3(0.0, NAN, 0.0)
		"inertia": g.inverse_inertia_world = Basis.IDENTITY
	return rig


func test_b1_guard_is_true_only_for_a_verified_inert_ground() -> void:
	var rig: Dictionary = _guard_rig("inert")
	rig.support.prepare(DT, rig.world.config)
	check(rig.support._ground_inert, "production-like ground (static, zero inertia, zero velocities) takes the one-sided path")
	for kind in ["linear", "angular", "nan_linear", "nan_angular", "inertia"]:
		var r: Dictionary = _guard_rig(kind)
		r.support.prepare(DT, r.world.config)
		check(not r.support._ground_inert, "%s: a static body that is not inert takes the general path" % kind)
	# A dynamic body A cannot pass validate(), so it is driven in place: the guard looks at inverse mass, not at labels.
	var w: SimWorld = make_world()
	var dyn: SimRigidBody = make_body(5.0, Basis.from_scale(Vector3(0.2, 0.3, 0.25)), Vector3.ZERO)
	var wheel: SimRigidBody = make_body(LIGHT, MotorcycleConfig.wheel_inertia(LIGHT, R, 0.75 * R, W), Vector3(0.0, R - 0.01, 0.0))
	w.add_body(dyn)
	w.add_body(wheel)
	var s = TirePatchNormalSupport.new(dyn, wheel, geo(), R, Vector3.ZERO, Vector3.UP, K_A, C_A, D_MAX, 9, 48)
	check(not s.validate().is_empty(), "a dynamic ground is invalid for the real constraint")
	check(not s._ground_is_inert(), "dynamic body A (non-zero inverse mass, zero velocities): not inert")
	check(not s._ground_inert, "before the first prepare() the flag is false (general path)")


func test_b2_guard_is_reevaluated_every_prepare_in_both_directions() -> void:
	var rig: Dictionary = _rig(TirePatchNormalSupport, {"height": R - 0.01})
	var s = rig.support
	var trace: Array = []
	for step in 30:
		if step == 10:
			rig.ground.linear_velocity = Vector3(0.0, 0.5, 0.0)
		if step == 20:
			rig.ground.linear_velocity = Vector3.ZERO
		check(rig.world.step(), "step %d" % step)
		trace.append(s._ground_inert)
	check(trace[0] and trace[9], "inert for steps 0-9")
	check(not trace[10] and not trace[19], "general path while the ground moves (steps 10-19)")
	check(trace[20] and trace[29], "one-sided again once the ground is at rest (steps 20-29)")


func test_b3_negative_zero_ground_velocity_takes_the_general_path_and_matches_bytewise() -> void:
	# -0.0 == 0.0, but the general update turns a -0.0 ground velocity into +0.0 while the one-sided update would leave it: the guard demands +0.0.
	var z: float = 0.0
	var nz: float = -z
	var opts: Dictionary = {"height": R - 0.02, "ground_velocity": Vector3(nz, nz, nz), "ground_omega": Vector3(nz, nz, nz)}
	var c: Dictionary = _run_pair("negative-zero ground", opts, 60)
	# Step 0 runs the general update (the ground is not eligible with -0.0 components) and that update writes +0.0; from step 1 the ground is inert.
	check(c.row_steps > 30 and c.general_steps == 1 and c.one_sided_steps == c.row_steps - 1,
		"a ground with -0.0 components is not eligible in the first step only (general steps %d, one-sided %d of %d)" % [c.general_steps, c.one_sided_steps, c.row_steps])


# --- Support level: whole trajectories vs the frozen support --------------------------------------------------------------------------

func test_c1_unbottomed_wheel_settling_with_spin_and_forward_speed() -> void:
	var opts: Dictionary = {"height": R - 0.012, "velocity": Vector3(0.0, 0.0, -3.0), "spin": 9.7}
	var c: Dictionary = _run_pair("unbottomed riding-like", opts, 240)
	check(c.row_steps > 200 and c.one_sided_steps == c.row_steps, "rows exist and the one-sided path is used on every contact step (%d/%d)" % [c.one_sided_steps, c.row_steps])
	check(c.bottomed_steps == 0, "no bottomed sample in the unbottomed scenario")
	check(c.max_rows > 10, "a real patch (max active rows %d)" % c.max_rows)


func test_c2_bottomed_samples_hard_landing() -> void:
	var opts: Dictionary = {"height": R - 0.02, "dmax": 0.004, "velocity": Vector3(0.0, -1.0, -1.0), "spin": 3.0}
	var c: Dictionary = _run_pair("bottomed", opts, 240)
	check(c.bottomed_steps > 100, "bottomed samples are exercised (%d steps)" % c.bottomed_steps)
	check(c.one_sided_steps > 0, "one-sided path in use")


func test_c3_contact_transitions_hop_and_landing() -> void:
	var opts: Dictionary = {"height": R - 0.03, "velocity": Vector3(0.0, 2.6, -2.0), "spin": 6.0}
	var c: Dictionary = _run_pair("hop: contact, separation, re-contact", opts, 300)
	check(c.row_steps > 20 and c.row_steps < c.steps - 20, "the wheel leaves the ground and returns (rows on %d of %d steps)" % [c.row_steps, c.steps])


func test_c4_camber_yaw_and_lateral_motion() -> void:
	var opts: Dictionary = {"height": R - 0.015, "camber": 0.35, "yaw": 0.4, "velocity": Vector3(1.5, 0.0, -2.5), "spin": 8.0, "omega": Vector3(0.0, 0.6, 0.0)}
	var c: Dictionary = _run_pair("camber + yaw + lateral", opts, 240)
	check(c.row_steps > 100 and c.one_sided_steps == c.row_steps, "camber scenario uses the one-sided path (%d/%d)" % [c.one_sided_steps, c.row_steps])


func test_c5_stage_b_patch_without_a_tyre() -> void:
	var opts: Dictionary = {"height": R - 0.02, "no_tire": true, "velocity": Vector3(0.0, -0.5, 0.0)}
	var c: Dictionary = _run_pair("no tyre (Stage B)", opts, 180)
	check(c.row_steps > 100 and c.one_sided_steps == c.row_steps, "Stage B patch uses the one-sided path (%d/%d)" % [c.one_sided_steps, c.row_steps])


func test_c6_moving_ground_takes_the_general_path_and_still_matches() -> void:
	var opts: Dictionary = {"height": R - 0.012, "ground_velocity": Vector3(0.3, 0.4, -0.2), "ground_omega": Vector3(0.3, 0.1, 0.2), "spin": 5.0}
	var c: Dictionary = _run_pair("static ground with non-zero velocity", opts, 200)
	check(c.row_steps > 100 and c.one_sided_steps == 0 and c.general_steps == c.row_steps, "the guard sends every step to the general path (one-sided %d, general %d)" % [c.one_sided_steps, c.general_steps])


func test_c7_feature_toggles_ground_starts_and_stops_moving_and_friction_changes() -> void:
	var toggler: Callable = func(step: int, rig: Dictionary) -> void:
		if step == 60:
			rig.ground.linear_velocity = Vector3(0.0, 0.4, 0.0)
		if step == 100:
			rig.ground.linear_velocity = Vector3.ZERO
		if step == 130:
			rig.support.surface_friction = 0.3
		if step == 160:
			rig.support.surface_friction = MU_S
	var opts: Dictionary = {"height": R - 0.014, "velocity": Vector3(0.0, 0.0, -2.0), "spin": 6.45}
	var c: Dictionary = _run_pair("toggles", opts, 220, TirePatchNormalSupport, RefSupport, toggler)
	check(c.one_sided_steps > 50 and c.general_steps > 20, "both paths are used in one trajectory (one-sided %d, general %d)" % [c.one_sided_steps, c.general_steps])


func test_c8_direct_in_place_solving_matches_for_the_dynamic_ground_driver() -> void:
	# prepare / 20 iterations / finish on a constraint whose body A is dynamic (built without the world's validation): the general path, bytewise.
	var sums: Array = []
	for script in [TirePatchNormalSupport, RefSupport]:
		var w: SimWorld = make_world()
		var dyn: SimRigidBody = make_body(5.0, Basis.from_scale(Vector3(0.2, 0.3, 0.25)), Vector3(0.0, 0.0, 0.0))
		dyn.linear_velocity = Vector3(0.3, -0.2, 0.1)
		var wheel: SimRigidBody = make_body(LIGHT, MotorcycleConfig.wheel_inertia(LIGHT, R, 0.75 * R, W), Vector3(0.0, R - 0.015, 0.0))
		wheel.linear_velocity = Vector3(0.0, -0.4, -2.0)
		w.add_body(dyn)
		w.add_body(wheel)
		var s = script.new(dyn, wheel, geo(), R, Vector3.ZERO, Vector3.UP, K_A, C_A, D_MAX, 9, 48)
		s.plane_normal = Vector3.UP
		s.prepare(DT, w.config)
		for i in 20:
			s.solve_iteration()
		s.finish()
		sums.append(var_to_bytes([dyn.linear_velocity, dyn.angular_velocity, wheel.linear_velocity, wheel.angular_velocity,
			s.rows.map(func(r): return [r.accumulated_impulse, r.effective_mass, r.bias])]))
		if script == TirePatchNormalSupport:
			check(not s._ground_inert and s.rows.size() > 10, "dynamic body A: general path with %d rows" % s.rows.size())
	check(sums[0] == sums[1], "dynamic body A: identical to the frozen support, bytewise")


# --- Fault path ----------------------------------------------------------------------------------------------------------------------

func test_e1_non_finite_fault_inside_the_solve_aborts_and_leaves_no_difference() -> void:
	var opts: Dictionary = {"height": R - 0.015, "velocity": Vector3(0.0, 0.0, -2.0), "spin": 6.45}
	var a: Dictionary = _rig(TirePatchNormalSupport, opts)
	var b: Dictionary = _rig(RefSupport, opts)
	var inj_a = FaultInjector.new(a.ground, a.wheel)
	inj_a.victim = a.wheel
	var inj_b = FaultInjector.new(b.ground, b.wheel)
	inj_b.victim = b.wheel
	a.world.add_constraint(inj_a)
	b.world.add_constraint(inj_b)
	for step in 40:
		check(a.world.step() and b.world.step(), "warm-up %d" % step)
	check(_first_difference(_digest(a), _digest(b)) == "", "identical before the fault")
	check(a.support._ground_inert, "the one-sided path is active when the fault hits")
	inj_a.armed = true
	inj_b.armed = true
	var ok_a: bool = a.world.step()
	var ok_b: bool = b.world.step()
	check(not ok_a and not ok_b, "both worlds abort the step (%s, %s)" % [ok_a, ok_b])
	check(a.world.numerical_fault != "" and a.world.numerical_fault == b.world.numerical_fault, "the same fault is reported (%s)" % a.world.numerical_fault)
	var d: String = _first_difference(_digest(a), _digest(b))
	check(d == "", "identical state after the abort and the warm-start reset (%s)" % d)
	a.world.clear_numerical_fault()
	b.world.clear_numerical_fault()
	for step in 90:
		check(a.world.step() and b.world.step(), "recovery %d" % step)
		var dd: String = _first_difference(_digest(a), _digest(b))
		check(dd == "", "identical at recovery step %d (%s)" % [step, dd])


# --- Defect injection ---------------------------------------------------------------------------------------------------------------

func test_f1_defect_injection_one_sided_path_on_a_moving_ground_is_detected() -> void:
	var opts: Dictionary = {"height": R - 0.012, "ground_velocity": Vector3(0.3, 0.4, -0.2), "ground_omega": Vector3(0.3, 0.1, 0.2), "spin": 5.0}
	var c: Dictionary = _run_pair("bypassed guard", opts, 120, AlwaysOneSidedSupport, RefSupport, Callable(), false)
	check(c.mismatch_steps > 0, "DEFECT INJECTION: a bypassed guard on a moving ground is detected (%d mismatching steps, first: %s)" % [c.mismatch_steps, c.first_mismatch])
	var c2: Dictionary = _run_pair("label-only guard", opts, 120, LabelOnlyGuardSupport, RefSupport, Callable(), false)
	check(c2.mismatch_steps > 0, "DEFECT INJECTION: a guard that trusts the static label is detected (%d mismatching steps)" % c2.mismatch_steps)
	var c3: Dictionary = _run_pair("control: live support, same scenario", opts, 120)
	check(c3.mismatch_steps == 0, "control: the real guard passes the same scenario")


func test_f2_defect_injection_stale_guard_is_detected() -> void:
	var starter: Callable = func(step: int, rig: Dictionary) -> void:
		if step == 40:
			rig.ground.linear_velocity = Vector3(0.0, 0.6, 0.0)
	var opts: Dictionary = {"height": R - 0.012, "spin": 5.0, "velocity": Vector3(0.0, 0.0, -1.0)}
	var c: Dictionary = _run_pair("stale guard", opts, 120, StaleGuardSupport, RefSupport, starter, false)
	check(c.mismatch_steps > 0, "DEFECT INJECTION: a guard evaluated once is detected when the ground starts moving (%d mismatching steps, first: %s)" % [c.mismatch_steps, c.first_mismatch])
	var control: Dictionary = _run_pair("control: live support, ground starts moving", opts, 120, TirePatchNormalSupport, RefSupport, starter)
	check(control.general_steps > 50, "control re-evaluates the guard (general steps %d)" % control.general_steps)


func test_f3_defect_injection_row_level_regressions_are_detected() -> void:
	# The B-side regression classes: the wrench Jacobian measured instead of the velocity-side one (free rows); the bound clamp dropped (bottoming rows).
	for pair in [["wrench in cdot", WrenchInCdotRow, "free"], ["no clamp", NoClampRow, "bottoming"]]:
		var detected: int = 0
		var control: int = 0
		for seed in 40:
			var r: Dictionary = _row_compare(pair[1], 6000 + seed, "inert", pair[2], "solve_one_sided")
			if not r.bytes_equal:
				detected += 1
			var r2: Dictionary = _row_compare(VelocityJacobianRow, 6000 + seed, "inert", pair[2], "solve_one_sided")
			if r2.bytes_equal:
				control += 1
		check(detected >= 10, "DEFECT INJECTION: %s is detected by the row comparison (%d of 40 cases)" % [pair[0], detected])
		check(control == 40, "control: the real one-sided row passes the same 40 cases (%d)" % control)


# --- Finite omitted ground-side Jacobians (review finding on PR #39) ---------------------------------------------------------------------

## The state of the overflow scenario is FINITE everywhere (positions 2e38 m apart on the x axis, every velocity zero or finite); only the float32
## subtraction `sample position - ground position` overflows, which makes the ground-side Jacobian angular_a = -(r_a x n) (and velocity_angular_a) non-finite.
const OVERFLOW_OPTS: Dictionary = {"height": 0.30, "ground_position": Vector3(-2.0e38, 0.0, 0.0), "wheel_position": Vector3(2.0e38, 0.30, 0.0)}


func _all_finite_state(rig: Dictionary) -> bool:
	for body in [rig.ground, rig.wheel]:
		if not (body.position.is_finite() and body.linear_velocity.is_finite() and body.angular_velocity.is_finite() and is_finite(body.orientation.x)
				and is_finite(body.orientation.w)):
			return false
	return true


func test_g1_finite_inert_rows_stay_eligible_and_every_omitted_vector_is_finite() -> void:
	var rig: Dictionary = _rig(TirePatchNormalSupport, {"height": R - 0.012, "velocity": Vector3(0.0, 0.0, -2.0), "spin": 6.0})
	var s = rig.support
	s.prepare(DT, rig.world.config)
	check(s.rows.size() > 10, "a real patch (%d rows)" % s.rows.size())
	var finite_vectors: int = 0
	for row in s.rows:
		if row.linear_a.is_finite() and row.angular_a.is_finite() and row.velocity_angular_a.is_finite():
			finite_vectors += 1
	check(finite_vectors == s.rows.size(), "every omitted ground-side Jacobian is finite (%d of %d rows)" % [finite_vectors, s.rows.size()])
	check(s._omitted_a_terms_finite(), "the finiteness check agrees")
	check(s._ground_inert, "inert ground + finite Jacobians: the one-sided path is selected")
	# Large but finite ground-side Jacobians (1e30 m apart) stay eligible and match the frozen support bytewise: only a NON-finite value is excluded.
	var big: Dictionary = {"height": R - 0.012, "ground_position": Vector3(-1.0e30, 0.0, 0.0), "wheel_position": Vector3(1.0e30, R - 0.012, 0.0), "spin": 4.0}
	var c: Dictionary = _run_pair("large finite ground-side Jacobians", big, 40)
	check(c.row_steps > 20 and c.one_sided_steps == c.row_steps, "large finite Jacobians keep the one-sided path (%d of %d steps)" % [c.one_sided_steps, c.row_steps])


func test_g2_the_finiteness_check_covers_each_omitted_vector_and_each_kind_of_non_finite_value() -> void:
	var rig: Dictionary = _rig(TirePatchNormalSupport, {"height": R - 0.012})
	var s = rig.support
	s.prepare(DT, rig.world.config)
	check(s._omitted_a_terms_finite() and s._ground_inert, "premise: eligible before any change")
	for field in ["linear_a", "angular_a", "velocity_angular_a"]:
		for bad in [Vector3(NAN, 0.0, 0.0), Vector3(0.0, INF, 0.0), Vector3(0.0, 0.0, -INF)]:
			for index in [0, s.rows.size() - 1]:
				var row = s.rows[index]
				var saved: Vector3 = row.get(field)
				row.set(field, bad)
				check(not s._omitted_a_terms_finite(), "%s = %s on row %d is detected" % [field, bad, index])
				row.set(field, saved)
				check(s._omitted_a_terms_finite(), "restored: %s on row %d finite again" % [field, index])


func test_g3_overflowing_ground_side_jacobian_from_a_finite_state_selects_the_general_path() -> void:
	var rig: Dictionary = _rig(TirePatchNormalSupport, OVERFLOW_OPTS)
	check(_all_finite_state(rig), "premise: the whole input state is finite")
	var s = rig.support
	check(s._ground_is_inert(), "before prepare(): the ground itself is inert (static, zero velocity), so only the Jacobian condition can reject the one-sided path")
	s.prepare(DT, rig.world.config)
	check(s.rows.size() > 0, "the sample rows exist (%d)" % s.rows.size())
	var nonfinite: int = 0
	for row in s.rows:
		if not (row.angular_a.is_finite() and row.velocity_angular_a.is_finite()):
			nonfinite += 1
	check(nonfinite == s.rows.size(), "the ground-side Jacobian overflows to a non-finite value in every row (%d of %d)" % [nonfinite, s.rows.size()])
	check(not s._omitted_a_terms_finite() and not s._ground_inert, "the one-sided path is rejected")
	# The unchanged warm start (general path) multiplies the non-finite Jacobian by the zero inverse inertia (0 * inf = NaN): the ground's angular velocity is
	# no longer finite after prepare(), exactly as for the frozen support (g4 compares the whole state).
	check(not s.body_a.angular_velocity.is_finite(), "the general-path warm start propagates the non-finite Jacobian into the ground state, as in the frozen implementation")


func _step_outcome(rig: Dictionary) -> Dictionary:
	var ok: bool = rig.world.step()
	return {"ok": ok, "fault": rig.world.numerical_fault}


func test_g4_numerical_fault_matches_the_frozen_general_implementation_with_and_without_warm_starting() -> void:
	for warm in [true, false]:
		var tag: String = "warm starting %s" % ("on" if warm else "off")
		var live: Dictionary = _rig(TirePatchNormalSupport, OVERFLOW_OPTS)
		var ref: Dictionary = _rig(RefSupport, OVERFLOW_OPTS)
		check(_all_finite_state(live) and _all_finite_state(ref), "%s: premise: finite input state" % tag)
		live.world.config.warm_starting = warm
		ref.world.config.warm_starting = warm
		for step in 3:
			var o_live: Dictionary = _step_outcome(live)
			var o_ref: Dictionary = _step_outcome(ref)
			check(not o_ref.ok and o_ref.fault != "", "%s, step %d: the frozen general implementation detects a numerical fault" % [tag, step])
			check(not o_live.ok, "%s, step %d: the optimized implementation detects it too (not suppressed)" % [tag, step])
			check(o_live.fault == o_ref.fault, "%s, step %d: the same fault is reported (live: %s)" % [tag, step, o_live.fault.substr(0, 120)])
			var d: String = _first_difference(_digest(live), _digest(ref))
			check(d == "", "%s, step %d: identical state after the abort (%s)" % [tag, step, d])
			live.world.clear_numerical_fault()
			ref.world.clear_numerical_fault()
		check(not live.support._ground_inert, "%s: the general path was used" % tag)


func test_g5_defect_injection_a_guard_that_ignores_the_omitted_jacobians_hides_the_fault() -> void:
	for warm in [true, false]:
		var tag: String = "warm starting %s" % ("on" if warm else "off")
		var bad: Dictionary = _rig(InertOnlyGuardSupport, OVERFLOW_OPTS)
		var ref: Dictionary = _rig(RefSupport, OVERFLOW_OPTS)
		var good: Dictionary = _rig(TirePatchNormalSupport, OVERFLOW_OPTS)
		for rig in [bad, ref, good]:
			rig.world.config.warm_starting = warm
		var o_bad: Dictionary = _step_outcome(bad)
		var o_ref: Dictionary = _step_outcome(ref)
		var o_good: Dictionary = _step_outcome(good)
		check(not o_ref.ok, "%s: the frozen general implementation faults" % tag)
		check(o_bad.ok, "DEFECT INJECTION: %s: the pre-correction guard (inert ground only) lets the step succeed where the general implementation faults, and the comparison detects it" % tag)
		check(not o_good.ok and o_good.fault == o_ref.fault, "%s: control: the real guard reports the same fault as the general implementation" % tag)


func test_g6_a_finite_ground_side_jacobian_does_not_fault_and_matches_the_frozen_support_over_a_run() -> void:
	# The complement of g4: with finite ground-side Jacobians nothing faults in either implementation and they stay bytewise equal for a whole run.
	for warm in [true, false]:
		var before: Callable = func(_step: int, rig: Dictionary) -> void:
			rig.world.config.warm_starting = warm
		var opts: Dictionary = {"height": R - 0.014, "velocity": Vector3(0.0, 0.0, -2.0), "spin": 6.45}
		var c: Dictionary = _run_pair("finite Jacobians, warm starting %s" % ("on" if warm else "off"), opts, 120, TirePatchNormalSupport, RefSupport, before)
		check(c.steps == 120 and c.one_sided_steps == c.row_steps and c.row_steps > 100, "no fault, one-sided path on every contact step (%d of %d)" % [c.one_sided_steps, c.row_steps])
