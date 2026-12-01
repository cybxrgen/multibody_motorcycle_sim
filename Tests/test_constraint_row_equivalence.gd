extends "res://Tests/sim_test_case.gd"
## M2.5.4 Stage C: the optimised ConstraintRow.solve()/solve_split() and VelocityJacobianRow.solve()/solve_split() (operations inlined,
## same operand order) must be BIT-IDENTICAL to the frozen accepted implementation (Tests/reference_constraint_row.gd and
## Tests/reference_velocity_jacobian_row.gd, copies of the files at base commit 1b54cd7). Each case builds the same row and the same two
## bodies twice from one fixed-seed specification, runs the same call sequence on both, and after EVERY call compares the complete
## state (all row fields and all body velocities, physical and split) through var_to_bytes, i.e. exact equality including float bit
## patterns and NaN/INF. No tolerance is used anywhere.
##
## Covers: ConstraintRow and VelocityJacobianRow (velocity-side angular Jacobian different from the wrench one); the physical and the
## split path; split_enabled on and off; effective mass 0 (degenerate/disabled row) and huge; tight, unilateral and zero-width bounds;
## softness; zero and nonzero carried impulses (warm start); static bodies; non-finite and overflowing inputs. Whole-trajectory
## equivalence is checked by the external digest harness (TESTING.md), not here.

const Row = preload("res://Simulation/Solver/constraint_row.gd")
const VelocityRow = preload("res://Simulation/Solver/velocity_jacobian_row.gd")
const RefRow = preload("res://Tests/reference_constraint_row.gd")
const RefVelocityRow = preload("res://Tests/reference_velocity_jacobian_row.gd")

const MIN_DENOMINATOR: float = 1e-12
const MUTATIONS: Array = ["none", "split_off", "zero_effective_mass", "huge_effective_mass", "tight_bounds", "unilateral", "zero_width_bounds",
	"soft", "warm", "nan_bias", "inf_velocity", "overflow", "zero_jacobian", "static_b", "static_both"]

var _nonzero_cases: int = 0


func _vec(rng: RandomNumberGenerator, scale: float = 1.0) -> Vector3:
	return Vector3(rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0)) * scale


func _spec(rng: RandomNumberGenerator) -> Dictionary:
	var s: Dictionary = {}
	for key in ["a", "b"]:
		s[key] = {"mass": rng.randf_range(0.5, 40.0), "inertia": Vector3(rng.randf_range(0.05, 3.0), rng.randf_range(0.05, 3.0), rng.randf_range(0.05, 3.0)),
			"q": Quaternion(_vec(rng).normalized(), rng.randf_range(-PI, PI)), "v": _vec(rng, 3.0), "w": _vec(rng, 5.0),
			"sv": _vec(rng, 0.3), "sw": _vec(rng, 0.5)}
	for key in ["la", "aa", "lb", "ab", "va", "vb"]:  # va, vb: velocity-side angular Jacobians (VelocityJacobianRow only), independent of aa, ab
		s[key] = _vec(rng, rng.randf_range(0.2, 2.0))
	s["bias"] = rng.randf_range(-2.0, 2.0)
	s["split_bias"] = rng.randf_range(-0.5, 0.5)
	return s


func _body(d: Dictionary, static_body: bool):
	if static_body:
		return make_static(Vector3(1.0, 2.0, 3.0))
	var inertia: Vector3 = d["inertia"]
	var b = make_body(d["mass"], Basis.from_scale(inertia), Vector3(0.1, 0.2, 0.3), d["q"])
	b.update_world_inertia()
	b.linear_velocity = d["v"]
	b.angular_velocity = d["w"]
	b.split_linear_velocity = d["sv"]
	b.split_angular_velocity = d["sw"]
	return b


func _rig(script, spec: Dictionary, mutation: String) -> Dictionary:
	var ba = _body(spec["a"], mutation == "static_both")
	var bb = _body(spec["b"], mutation == "static_b" or mutation == "static_both")
	var row = script.new(ba, bb)
	row.linear_a = spec["la"]
	row.angular_a = spec["aa"]
	row.linear_b = spec["lb"]
	row.angular_b = spec["ab"]
	if "velocity_angular_a" in row:
		row.velocity_angular_a = spec["va"]
		row.velocity_angular_b = spec["vb"]
	row.bias = spec["bias"]
	row.split_enabled = true
	row.split_bias = spec["split_bias"]
	match mutation:
		"split_off":
			row.split_enabled = false
		"tight_bounds":
			row.min_impulse = -0.01
			row.max_impulse = 0.02
			row.split_min_impulse = -0.001
			row.split_max_impulse = 0.002
		"unilateral":
			row.min_impulse = 0.0
			row.split_min_impulse = 0.0
		"zero_width_bounds":
			row.min_impulse = 0.0
			row.max_impulse = 0.0
			row.split_min_impulse = 0.0
			row.split_max_impulse = 0.0
		"soft":
			row.softness = 0.3
		"nan_bias":
			row.bias = NAN
			row.split_bias = NAN
		"inf_velocity":
			ba.linear_velocity = Vector3(INF, 0.0, 1.0)
			ba.split_angular_velocity = Vector3(0.0, -INF, 0.0)
		"overflow":
			row.linear_a = row.linear_a * 1e30
			row.angular_b = row.angular_b * 1e30
			if "velocity_angular_a" in row:
				row.velocity_angular_a = row.velocity_angular_a * 1e30
			ba.linear_velocity = ba.linear_velocity * 1e20
			ba.split_linear_velocity = ba.split_linear_velocity * 1e20
		"zero_jacobian":
			row.linear_a = Vector3.ZERO
			row.angular_a = Vector3.ZERO
			row.linear_b = Vector3.ZERO
			row.angular_b = Vector3.ZERO
			if "velocity_angular_a" in row:
				row.velocity_angular_a = Vector3.ZERO
				row.velocity_angular_b = Vector3.ZERO
	return {"row": row, "a": ba, "b": bb}


func _state(rig: Dictionary) -> PackedByteArray:
	var r = rig["row"]
	var arr: Array = [r.linear_a, r.angular_a, r.linear_b, r.angular_b, r.bias, r.softness, r.effective_mass, r.accumulated_impulse, r.min_impulse,
		r.max_impulse, r.split_enabled, r.split_bias, r.split_min_impulse, r.split_max_impulse, r.split_accumulated_impulse]
	if "velocity_angular_a" in r:
		arr.append_array([r.velocity_angular_a, r.velocity_angular_b])
	for key in ["a", "b"]:
		var b = rig[key]
		arr.append_array([b.linear_velocity, b.angular_velocity, b.split_linear_velocity, b.split_angular_velocity, b.position, b.orientation])
	return var_to_bytes(arr)


func _finite(x: float) -> bool:
	return not is_nan(x) and not is_inf(x)


## Runs the same call sequence on the optimised and the reference rig and compares the full state after every call.
func _compare(script, ref_script, spec: Dictionary, mutation: String, label: String) -> void:
	var o: Dictionary = _rig(script, spec, mutation)
	var f: Dictionary = _rig(ref_script, spec, mutation)
	var rows: Array = [o["row"], f["row"]]
	if mutation == "warm":
		for r in rows:
			r.accumulated_impulse = 0.7
			r.split_accumulated_impulse = 0.4  # prepare() must zero it
	for r in rows:
		r.prepare(MIN_DENOMINATOR)
		if mutation == "zero_effective_mass":
			r.effective_mass = 0.0
		elif mutation == "huge_effective_mass":
			r.effective_mass = 3.0e38
		if mutation == "warm":
			r.warm_start(true, 0.9)
	check(_state(o) == _state(f), "%s: state differs after prepare()/warm_start()" % label)
	for i in 6:
		for call in ["solve", "solve_split", "solve", "solve", "solve_split"]:
			for r in rows:
				r.call(call)
			if _state(o) != _state(f):
				check(false, "%s: state differs after %s() #%d" % [label, call, i])
				return
	check(true, label)
	var row = o["row"]
	if _finite(row.accumulated_impulse) and row.accumulated_impulse != 0.0 and _finite(row.split_accumulated_impulse) and row.split_accumulated_impulse != 0.0:
		_nonzero_cases += 1


func _run(script, ref_script, label: String, seed_value: int) -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = seed_value
	for mutation in MUTATIONS:
		for k in 12:
			_compare(script, ref_script, _spec(rng), mutation, "%s %s case %d" % [label, mutation, k])


func test_a_constraint_row_is_bit_identical_to_the_reference() -> void:
	_nonzero_cases = 0
	_run(Row, RefRow, "ConstraintRow", 254)
	check(_nonzero_cases >= 60, "the comparison must exercise nonzero physical and split impulses (got %d cases)" % _nonzero_cases)


func test_b_velocity_jacobian_row_is_bit_identical_to_the_reference() -> void:
	_nonzero_cases = 0
	_run(VelocityRow, RefVelocityRow, "VelocityJacobianRow", 2541)
	check(_nonzero_cases >= 60, "the comparison must exercise nonzero physical and split impulses (got %d cases)" % _nonzero_cases)


func test_c_velocity_side_jacobian_is_observable() -> void:
	# Guards the test itself: with a velocity-side Jacobian different from the wrench one, VelocityJacobianRow and ConstraintRow must
	# differ on this input, so a wrong inlining (falling back to the wrench Jacobian) would be visible against the reference.
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = 7
	var spec: Dictionary = _spec(rng)
	var v: Dictionary = _rig(VelocityRow, spec, "none")
	var b: Dictionary = _rig(Row, spec, "none")
	for rig in [v, b]:
		rig["row"].prepare(MIN_DENOMINATOR)
		rig["row"].solve()
		rig["row"].solve_split()
	check(_state(v) != _state(b), "VelocityJacobianRow and ConstraintRow must behave differently when the velocity-side Jacobian differs")


func test_d_extension_contract_overridden_hooks_need_their_own_solve() -> void:
	# ConstraintRow.solve()/solve_split() inline compute_velocity(), apply_impulse(), compute_split_velocity() and apply_split_impulse().
	# A subclass that overrides one of them but not solve()/solve_split() is NOT dispatched to by the solver (documented contract in
	# ARCHITECTURE.md). This test pins that documented behaviour so that a change of it is a conscious decision.
	var probe = _ProbeRow.new(make_sphere(1.0, 0.5), make_sphere(1.0, 0.5))
	probe.linear_a = Vector3.RIGHT
	probe.effective_mass = 1.0
	probe.split_enabled = true
	probe.solve()
	probe.solve_split()
	check(probe.hook_calls == 0, "solve()/solve_split() do not call the overridable hooks (contract); %d calls seen" % probe.hook_calls)


class _ProbeRow extends "res://Simulation/Solver/constraint_row.gd":
	var hook_calls: int = 0

	func compute_velocity() -> float:
		hook_calls += 1
		return 0.0

	func apply_impulse(_magnitude: float) -> void:
		hook_calls += 1

	func compute_split_velocity() -> float:
		hook_calls += 1
		return 0.0

	func apply_split_impulse(_magnitude: float) -> void:
		hook_calls += 1
