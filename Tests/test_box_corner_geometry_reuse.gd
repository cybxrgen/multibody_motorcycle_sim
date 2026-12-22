extends "res://Tests/sim_test_case.gd"
## M2.5.4 Stage D3-3: BoxGroundContact.prepare() evaluates the corner geometry ONCE (the evaluation that re-seats the anchors, _refresh_geometry()) and uses
## it for the activation test, where the accepted contact evaluated it a second time for the same pose. The contact must stay EQUIVALENT to the frozen accepted
## contact (Tests/reference_box_ground_contact_d3.gd, a copy of the file at base commit e254796).
##
## COMPARISON RULE (used everywhere below): BYTE equality of `var_to_bytes` (exact float bit patterns: +0.0 and -0.0 differ, NaN equals the same NaN). No
## tolerance is used anywhere. Compared for the live and the reference contact built from the same specification: `contact_active`, `geometry_valid`,
## `refresh_count`, both local anchors, the local normal, the friction, the corner index, every field of every row (Jacobians, bias, softness, effective mass,
## physical and split accumulated impulses = the warm-start state, all bounds, split bias, split_enabled) and every other script variable of basic type of the
## contact (a generic sweep, so state added by a base class cannot escape); and, for worlds, every body's pose and physical and split velocities.
##
## What the optimisation can change, and what each group of tests is for: a different VALUE of the geometry (stale pose, drifted arithmetic) is caught by
## the boundary and trajectory comparisons; a different NUMBER of refreshes or a skipped re-seating (the rejected culling of D2) is caught by `refresh_count`
## and the anchors; a different activation set is caught by `contact_active` and the rows. The defect-injection tests prove that this oracle detects each of
## these classes, each with a passing control.

const LiveContact = preload("res://Simulation/Motorcycle/box_ground_contact.gd")
const RefContact = preload("res://Tests/reference_box_ground_contact_d3.gd")
const CollisionBox = preload("res://Simulation/Motorcycle/motorcycle_collision_box.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")

const DT: float = 1.0 / 120.0
const G: float = 9.81
const ACTIVATION: float = 0.05
const BASIC_TYPES: Array = [TYPE_BOOL, TYPE_INT, TYPE_FLOAT, TYPE_VECTOR3, TYPE_QUATERNION, TYPE_BASIS, TYPE_STRING]
const ROW_FIELDS: Array = ["linear_a", "angular_a", "linear_b", "angular_b", "bias", "softness", "effective_mass", "accumulated_impulse", "min_impulse",
	"max_impulse", "split_enabled", "split_bias", "split_min_impulse", "split_max_impulse", "split_accumulated_impulse", "velocity_angular_a", "velocity_angular_b"]


## Counts evaluations of the corner geometry (every evaluation goes through current_geometry()).
class LiveSpy extends "res://Simulation/Motorcycle/box_ground_contact.gd":
	var geometry_calls: int = 0

	func current_geometry() -> Dictionary:
		geometry_calls += 1
		return super()


class RefSpy extends "res://Tests/reference_box_ground_contact_d3.gd":
	var geometry_calls: int = 0

	func current_geometry() -> Dictionary:
		geometry_calls += 1
		return super()


## Defect: the geometry of the activation test is the one of the PREVIOUS prepare() (stale across steps); the anchors are still re-seated from the fresh pose.
class StaleStepContact extends "res://Simulation/Motorcycle/box_ground_contact.gd":
	var previous: Dictionary = {}

	func _refresh_geometry() -> Dictionary:
		var fresh: Dictionary = super()
		var used: Dictionary = fresh if previous.is_empty() else previous
		previous = fresh
		return used


## Defect: the rejected D2 culling: the refresh of a corner that is far above the plane is skipped (no counter, no re-seating, treated as inactive).
class CullingContact extends "res://Simulation/Motorcycle/box_ground_contact.gd":
	func _refresh_geometry() -> Dictionary:
		var probe: Dictionary = current_geometry()
		if probe.valid and probe.gap > 0.3:
			return {"valid": false}
		return super()


## Defect: the reused geometry is not bit-identical (a changed arithmetic): the gap is lower by 1e-7 m.
class DriftContact extends "res://Simulation/Motorcycle/box_ground_contact.gd":
	func _refresh_geometry() -> Dictionary:
		var geometry: Dictionary = super()
		if geometry.valid:
			geometry.gap = geometry.gap - 1.0e-7
		return geometry


## Defect: the geometry is reused but the approach term is taken from the ground point of a stale (zero) position: activation ignores the approach.
class NoApproachContact extends "res://Simulation/Motorcycle/box_ground_contact.gd":
	func _refresh_geometry() -> Dictionary:
		var geometry: Dictionary = super()
		if geometry.valid:
			geometry.corner_point = body_b.position  # velocity_at_point(COM) instead of at the corner: no angular contribution
		return geometry


class FaultInjector extends "res://Simulation/Solver/sim_constraint.gd":
	var victim = null
	var armed: bool = false

	func solve_iteration() -> void:
		if armed:
			armed = false
			victim.linear_velocity = Vector3(NAN, NAN, NAN)


# --- construction and comparison helpers ------------------------------------------------------------------------------------------------------------

## A contact of corner `k` built exactly as BoxGroundContact.create() builds it, but of the given script (live, reference, spy or mutant).
func _make(script, ground: SimRigidBody, body: SimRigidBody, box, k: int, plane_point: Vector3 = Vector3.ZERO, activation: float = ACTIVATION):
	var n: Vector3 = Vector3.UP
	var geometry: Dictionary = LiveContact.corner_geometry(box, k, body.position, body.orientation, plane_point, n)
	var inv_a: Quaternion = ground.orientation.inverse()
	var inv_b: Quaternion = body.orientation.inverse()
	var contact = script.new(ground, body, box, k, plane_point, n, activation, inv_a * (geometry.ground_point - ground.position), inv_b * (geometry.corner_point - body.position), inv_a * n)
	contact.geometry_valid = true
	return contact


## A world of its own: static ground, one dynamic box body and its eight corner contacts of `script`.
func _rig(script, spec: Dictionary) -> Dictionary:
	var world: SimWorld = make_world(Vector3(0.0, -G, 0.0))
	var ground: SimRigidBody = make_static()
	world.add_body(ground)
	var size: Vector3 = spec.get("size", Vector3(0.8, 0.3, 0.5))
	var mass: float = spec.get("mass", 20.0)
	var body: SimRigidBody = make_body(mass, SimMassProperties.box_inertia(mass, size), spec.get("pos", Vector3(0.0, 0.5, 0.0)), spec.get("rot", Quaternion.IDENTITY))
	body.linear_velocity = spec.get("vel", Vector3.ZERO)
	body.angular_velocity = spec.get("omega", Vector3.ZERO)
	world.add_body(body)
	var box = CollisionBox.new("chassis", size)
	box.friction = spec.get("friction", 0.7)
	var contacts: Array = []
	for k in 8:
		var contact = _make(script, ground, body, box, k)
		check(contact.is_valid() and world.add_constraint(contact) != null, "%s corner %d is built and registered" % [script.resource_path.get_file(), k])
		contacts.append(contact)
	var injector = FaultInjector.new(ground, body)
	injector.victim = body
	world.add_constraint(injector)
	return {"world": world, "ground": ground, "body": body, "box": box, "contacts": contacts, "injector": injector}


func _contact_bytes(c) -> PackedByteArray:
	var f: Array = [c.contact_active, c.geometry_valid, c.refresh_count, c.local_anchor_a, c.local_anchor_b, c.local_normal_a, c.friction, c.corner_index]
	for row in c.rows:
		var r: Array = []
		for name in ROW_FIELDS:
			r.append(row.get(name))
		f.append(r)
	for p in c.get_property_list():
		if (p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE) == 0:
			continue
		var value = c.get(p.name)
		if typeof(value) in BASIC_TYPES and p.name != "geometry_calls":
			f.append(p.name)
			f.append(value)
		elif value is PackedFloat32Array or value is PackedFloat64Array:
			f.append(p.name)
			f.append(value)
	return var_to_bytes(f)


func _body_bytes(body: SimRigidBody) -> PackedByteArray:
	return var_to_bytes([body.position, body.orientation, body.linear_velocity, body.angular_velocity, body.split_linear_velocity, body.split_angular_velocity])


func _active_mask(contacts: Array) -> int:
	var mask: int = 0
	for c in contacts:
		if c.contact_active:
			mask |= 1 << c.corner_index
	return mask


## Steps a live-script world and a reference world built from the same `spec` in lock-step and compares everything after every step. `hook` (optional)
## is called as hook.call(step, rig) on both rigs before each step. Returns {mismatches, first, steps, active_steps, transitions, aborted}.
func _trajectory(live_script, spec: Dictionary, steps: int, hook: Callable = Callable()) -> Dictionary:
	var a: Dictionary = _rig(live_script, spec)
	var b: Dictionary = _rig(RefContact, spec)
	var out: Dictionary = {"mismatches": 0, "first": "", "steps": steps, "active_steps": 0, "transitions": 0, "aborted": 0}
	var previous_mask: int = _active_mask(a.contacts)
	for i in steps:
		if hook.is_valid():
			hook.call(i, a)
			hook.call(i, b)
		var ok_a: bool = a.world.step()
		var ok_b: bool = b.world.step()
		if not ok_a:
			out.aborted += 1
			a.world.clear_numerical_fault()
		if not ok_b:
			b.world.clear_numerical_fault()
		var same: bool = ok_a == ok_b and _body_bytes(a.body) == _body_bytes(b.body)
		for k in 8:
			if _contact_bytes(a.contacts[k]) != _contact_bytes(b.contacts[k]):
				same = false
		if not same:
			out.mismatches += 1
			if out.first == "":
				out.first = "step %d" % i
		var mask: int = _active_mask(a.contacts)
		if mask != 0:
			out.active_steps += 1
		if mask != previous_mask:
			out.transitions += 1
		previous_mask = mask
	return out


const SCENARIOS: Dictionary = {
	"drop with spin": {"size": Vector3(0.8, 0.3, 0.5), "pos": Vector3(0.0, 0.6, 0.0), "rot": Quaternion(Vector3(0.0, 0.0, 1.0), 0.15), "vel": Vector3(0.5, 0.0, 0.2), "omega": Vector3(1.0, 2.0, 0.5)},
	"tumbling tall box": {"size": Vector3(0.3, 1.0, 0.4), "pos": Vector3(0.0, 0.62, 0.0), "rot": Quaternion(Vector3(0.0, 0.0, 1.0), 0.6), "omega": Vector3(0.3, 0.0, 0.1)},
	"resting inside the activation distance": {"size": Vector3(0.6, 0.2, 0.4), "pos": Vector3(0.0, 0.1 + 0.03, 0.0)},
	"fast approach": {"size": Vector3(0.6, 0.2, 0.4), "pos": Vector3(0.0, 0.5, 0.0), "vel": Vector3(0.0, -6.0, 1.0)},
	"sliding on an edge": {"size": Vector3(0.7, 0.25, 0.45), "pos": Vector3(0.0, 0.3, 0.0), "rot": Quaternion(Vector3(1.0, 0.0, 0.0), 0.7), "vel": Vector3(2.0, -1.0, 0.0), "omega": Vector3(0.0, 0.0, 3.0)},
	"fast spin": {"size": Vector3(0.5, 0.5, 0.5), "pos": Vector3(0.0, 0.8, 0.0), "omega": Vector3(0.0, 4.0, 8.0)},
}


# --- tests ---------------------------------------------------------------------------------------------------------------------------------------

func test_a1_the_corner_geometry_is_evaluated_once_per_prepare_where_the_reference_evaluates_it_twice() -> void:
	# The structural evidence of the optimisation: counted through current_geometry(), the single entry of the geometry computation.
	for label in ["valid and inactive", "valid and active", "invalid geometry", "invalid box"]:
		var counts: Array = []
		for script in [LiveSpy, RefSpy]:
			var rig: Dictionary = _rig(script, {"size": Vector3(0.6, 0.2, 0.4), "pos": Vector3(0.0, 0.1 + 0.02 if label == "valid and active" else 1.0, 0.0)})
			rig.body.update_world_inertia()
			if label == "invalid geometry":
				rig.body.position = Vector3(NAN, 0.0, 0.0)
			if label == "invalid box":
				rig.box.size = Vector3(NAN, 0.2, 0.4)
			var c = rig.contacts[0]
			var low = rig.contacts[0]
			var before: int = c.geometry_calls
			c.prepare(DT, rig.world.config)
			counts.append(c.geometry_calls - before)
			var refreshes: int = c.refresh_count
			check(refreshes == (0 if label == "invalid box" else 1), "%s, %s: refresh_count counts exactly one refresh per prepare() (%d)" % [script.resource_path.get_file(), label, refreshes])
			check(low.contact_active == (label == "valid and active"), "%s, %s: the activation outcome is the expected one" % [script.resource_path.get_file(), label])
		var expected_live: int = 0 if label == "invalid box" else 1
		var expected_ref: int = 0 if label == "invalid box" else (1 if label == "invalid geometry" else 2)
		check(counts[0] == expected_live, "%s: live prepare() evaluates the corner geometry %d time(s) (got %d)" % [label, expected_live, counts[0]])
		check(counts[1] == expected_ref, "%s: the frozen reference evaluates it %d time(s) (got %d): the duplicate that D3-3 removes" % [label, expected_ref, counts[1]])


func test_a2_single_pose_sweep_prepare_state_is_bytewise_equal_to_the_reference() -> void:
	# 300 fixed-seed random poses and velocities of a box at heights from deep penetration to 0.4 m above the plane; every corner (8) of both worlds is prepared directly
	# (no solve), then compared. Active and inactive outcomes both occur.
	var rng := RandomNumberGenerator.new()
	rng.seed = 20261221
	var a: Dictionary = _rig(LiveContact, {"size": Vector3(0.8, 0.3, 0.5)})
	var b: Dictionary = _rig(RefContact, {"size": Vector3(0.8, 0.3, 0.5)})
	var mismatches: int = 0
	var active: int = 0
	var inactive: int = 0
	for i in 300:
		var axis: Vector3 = Vector3(rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0)).normalized()
		var rot: Quaternion = Quaternion(axis, rng.randf_range(0.0, PI))
		var pos: Vector3 = Vector3(rng.randf_range(-2.0, 2.0), rng.randf_range(-0.05, 0.6), rng.randf_range(-2.0, 2.0))
		var vel: Vector3 = Vector3(rng.randf_range(-3.0, 3.0), rng.randf_range(-6.0, 3.0), rng.randf_range(-3.0, 3.0))
		var omega: Vector3 = Vector3(rng.randf_range(-5.0, 5.0), rng.randf_range(-5.0, 5.0), rng.randf_range(-5.0, 5.0))
		for rig in [a, b]:
			rig.body.position = pos
			rig.body.orientation = rot
			rig.body.linear_velocity = vel
			rig.body.angular_velocity = omega
			rig.body.update_world_inertia()
		for k in 8:
			a.contacts[k].prepare(DT, a.world.config)
			b.contacts[k].prepare(DT, b.world.config)
			if _contact_bytes(a.contacts[k]) != _contact_bytes(b.contacts[k]):
				mismatches += 1
			if a.contacts[k].contact_active:
				active += 1
			else:
				inactive += 1
	check(mismatches == 0, "all 2,400 corner preparations are bytewise equal to the reference (%d mismatches)" % mismatches)
	check(active > 200 and inactive > 200, "non-vacuity: both activation outcomes are exercised (%d active, %d inactive corner preparations)" % [active, inactive])


func _scan_boundary(live_script, velocity_y: float, label: String) -> Dictionary:
	# An upright box at rest on its lowest face: all four lowest corners have the same gap g = y - 0.1. The activation threshold is 0.05 + approach * dt with
	# approach = max(0, -vy). The height is scanned in steps of one float32 ulp around the threshold, so the comparison crosses the exact boundary.
	var size: Vector3 = Vector3(0.4, 0.2, 0.6)
	var a: Dictionary = _rig(live_script, {"size": size})
	var b: Dictionary = _rig(RefContact, {"size": size})
	var threshold_y: float = 0.1 + ACTIVATION + maxf(0.0, -velocity_y) * DT
	var out: Dictionary = {"mismatches": 0, "active": 0, "inactive": 0}
	for k in range(-40, 41):
		var y: float = threshold_y + k * 1.4901161e-8 * (1.0 if threshold_y < 0.5 else 8.0)
		for rig in [a, b]:
			rig.body.position = Vector3(0.0, y, 0.0)
			rig.body.orientation = Quaternion.IDENTITY
			rig.body.linear_velocity = Vector3(0.0, velocity_y, 0.0)
			rig.body.angular_velocity = Vector3.ZERO
			rig.body.update_world_inertia()
		for c in 8:
			a.contacts[c].prepare(DT, a.world.config)
			b.contacts[c].prepare(DT, b.world.config)
			if _contact_bytes(a.contacts[c]) != _contact_bytes(b.contacts[c]):
				out.mismatches += 1
		if a.contacts[0].contact_active:
			out.active += 1
		else:
			out.inactive += 1
	return out


func test_a3_corners_crossing_the_activation_boundary_at_float32_resolution() -> void:
	for velocity_y in [0.0, -0.5, -3.0, -12.0, 2.0]:
		var r: Dictionary = _scan_boundary(LiveContact, velocity_y, "v")
		var label: String = "vertical velocity %s m/s" % velocity_y
		check(r.mismatches == 0, "%s: 81 heights across the exact threshold, 8 corners each: bytewise equal to the reference (%d mismatches)" % [label, r.mismatches])
		check(r.active > 0 and r.inactive > 0, "%s: non-vacuity: the scan crosses the boundary (%d active, %d inactive heights)" % [label, r.active, r.inactive])


func test_a4_approach_velocity_decides_activation_identically() -> void:
	# The same height, three velocities: separating (inactive), at rest (inactive), approaching fast enough that approach * dt closes the distance (active).
	var results: Array = []
	for v in [3.0, 0.0, -9.0]:
		var spec: Dictionary = {"size": Vector3(0.4, 0.2, 0.6), "pos": Vector3(0.0, 0.1 + 0.07, 0.0), "vel": Vector3(0.0, v, 0.0)}
		var a: Dictionary = _rig(LiveContact, spec)
		var b: Dictionary = _rig(RefContact, spec)
		for rig in [a, b]:
			rig.body.update_world_inertia()
		var same: bool = true
		for k in 8:
			a.contacts[k].prepare(DT, a.world.config)
			b.contacts[k].prepare(DT, b.world.config)
			if _contact_bytes(a.contacts[k]) != _contact_bytes(b.contacts[k]):
				same = false
		check(same, "vertical velocity %s m/s: contacts bytewise equal to the reference" % v)
		results.append(a.contacts[0].contact_active)
	check(results == [false, false, true], "gap 0.07 m: separating and resting corners stay inactive, the fast approach (0.075 m per step) activates them %s" % str(results))


func test_a5_invalid_and_non_finite_geometry_matches_the_reference() -> void:
	# Direct prepare() on contacts whose geometry is invalid: non-finite pose, non-finite plane data, overflow of `corner - plane point`, an invalid box.
	# Expected in both: inactive, geometry_valid false, anchors untouched, rows disabled, refresh counted (not for the invalid box), identical bytes.
	for label in ["NaN position", "infinite position", "NaN orientation", "NaN plane point", "overflowing corner minus plane point", "invalid box"]:
		var a: Dictionary = _rig(LiveContact, {"size": Vector3(0.6, 0.2, 0.4), "pos": Vector3(0.0, 0.12, 0.0)})
		var b: Dictionary = _rig(RefContact, {"size": Vector3(0.6, 0.2, 0.4), "pos": Vector3(0.0, 0.12, 0.0)})
		for rig in [a, b]:
			rig.body.update_world_inertia()
			for k in 8:
				rig.contacts[k].prepare(DT, rig.world.config)  # a valid active start, so that there is carried state to discard
		check(a.contacts[0].contact_active and _active_mask(a.contacts) == _active_mask(b.contacts), "%s: valid start, corners active" % label)
		var anchors_before: Array = [a.contacts[0].local_anchor_a, a.contacts[0].local_anchor_b, a.contacts[0].local_normal_a]
		for rig in [a, b]:
			match label:
				"NaN position":
					rig.body.position = Vector3(NAN, 0.12, 0.0)
				"infinite position":
					rig.body.position = Vector3(INF, 0.12, 0.0)
				"NaN orientation":
					rig.body.orientation = Quaternion(NAN, 0.0, 0.0, 1.0)
				"NaN plane point":
					for c in rig.contacts:
						c.plane_point = Vector3(NAN, 0.0, 0.0)
				"overflowing corner minus plane point":
					rig.body.position = Vector3(0.0, 3.0e38, 0.0)
					for c in rig.contacts:
						c.plane_point = Vector3(0.0, -3.0e38, 0.0)
				"invalid box":
					rig.box.size = Vector3(NAN, 0.2, 0.4)
			for k in 8:
				rig.contacts[k].prepare(DT, rig.world.config)
		var same: bool = true
		for k in 8:
			if _contact_bytes(a.contacts[k]) != _contact_bytes(b.contacts[k]):
				same = false
		check(same, "%s: all 8 contacts bytewise equal to the reference after the invalid prepare" % label)
		check(not a.contacts[0].contact_active and _active_mask(a.contacts) == 0, "%s: no corner is active" % label)
		check(a.contacts[0].geometry_valid == (label == "invalid box"), "%s: geometry_valid is %s" % [label, "false" if label != "invalid box" else "left at its previous value (the refresh is skipped)"])
		check([a.contacts[0].local_anchor_a, a.contacts[0].local_anchor_b, a.contacts[0].local_normal_a] == anchors_before, "%s: the anchors were not touched" % label)
		check(a.contacts[0].refresh_count == (1 if label == "invalid box" else 2), "%s: refresh_count is %d" % [label, a.contacts[0].refresh_count])
		check(a.contacts[0].rows[0].accumulated_impulse == 0.0 and a.contacts[0].rows[0].effective_mass == 0.0, "%s: the carried impulse was discarded and the row disabled" % label)
		# Recovery: the geometry becomes valid again and the contacts continue identically.
		for rig in [a, b]:
			match label:
				"NaN position", "infinite position":
					rig.body.position = Vector3(0.0, 0.12, 0.0)
				"NaN orientation":
					rig.body.orientation = Quaternion.IDENTITY
				"NaN plane point", "overflowing corner minus plane point":
					rig.body.position = Vector3(0.0, 0.12, 0.0)
					for c in rig.contacts:
						c.plane_point = Vector3.ZERO
				"invalid box":
					rig.box.size = Vector3(0.6, 0.2, 0.4)
			rig.body.update_world_inertia()
			for k in 8:
				rig.contacts[k].prepare(DT, rig.world.config)
		var recovered: bool = true
		for k in 8:
			if _contact_bytes(a.contacts[k]) != _contact_bytes(b.contacts[k]):
				recovered = false
		check(recovered and a.contacts[0].contact_active, "%s: after the geometry is valid again the contacts are active and bytewise equal" % label)


func test_a6_refresh_keeps_its_public_behaviour() -> void:
	var a: Dictionary = _rig(LiveContact, {"size": Vector3(0.6, 0.2, 0.4), "pos": Vector3(0.0, 0.2, 0.0), "rot": Quaternion(Vector3(0.0, 0.0, 1.0), 0.3)})
	var b: Dictionary = _rig(RefContact, {"size": Vector3(0.6, 0.2, 0.4), "pos": Vector3(0.0, 0.2, 0.0), "rot": Quaternion(Vector3(0.0, 0.0, 1.0), 0.3)})
	var same: bool = true
	for k in 8:
		var ra: bool = a.contacts[k].refresh()
		var rb: bool = b.contacts[k].refresh()
		same = same and ra == rb and ra and _contact_bytes(a.contacts[k]) == _contact_bytes(b.contacts[k])
		check(a.contacts[k].refresh_count == 1 and b.contacts[k].refresh_count == 1, "corner %d: one refresh() call counts exactly once" % k)
	check(same, "refresh() on a valid pose returns true and leaves bytewise equal state (anchors, normal, friction, counter)")
	# Re-seating follows the pose: move the body and refresh again.
	for rig in [a, b]:
		rig.body.position = Vector3(0.3, 0.4, -0.2)
		rig.body.orientation = Quaternion(Vector3(1.0, 1.0, 0.0).normalized(), 0.9)
	for k in 8:
		a.contacts[k].refresh()
		b.contacts[k].refresh()
		check(_contact_bytes(a.contacts[k]) == _contact_bytes(b.contacts[k]) and a.contacts[k].refresh_count == 2, "corner %d: re-seated from the new pose, equal to the reference" % k)
	# Invalid pose: false, geometry_valid false, anchors untouched, counter incremented.
	var anchor: Vector3 = a.contacts[0].local_anchor_b
	for rig in [a, b]:
		rig.body.position = Vector3(NAN, 0.0, 0.0)
	check(not a.contacts[0].refresh() and not b.contacts[0].refresh(), "refresh() reports the invalid geometry")
	check(not a.contacts[0].geometry_valid and a.contacts[0].local_anchor_b == anchor and a.contacts[0].refresh_count == 3, "geometry_valid false, anchors untouched, counter incremented")
	check(_contact_bytes(a.contacts[0]) == _contact_bytes(b.contacts[0]), "equal to the reference after the invalid refresh")
	# refresh() does not change the activation state; prepare() does (one refresh each).
	for rig in [a, b]:
		rig.body.position = Vector3(0.0, 0.12, 0.0)
		rig.body.orientation = Quaternion.IDENTITY
		rig.body.update_world_inertia()
	var count: int = a.contacts[0].refresh_count
	a.contacts[0].prepare(DT, a.world.config)
	check(a.contacts[0].refresh_count == count + 1 and a.contacts[0].contact_active, "prepare() performs exactly one refresh and sets the activation")


func test_a7_trajectories_of_boxes_are_bytewise_equal_to_the_reference() -> void:
	var active_total: int = 0
	var transitions_total: int = 0
	for label in SCENARIOS:
		var r: Dictionary = _trajectory(LiveContact, SCENARIOS[label], 360)
		check(r.mismatches == 0, "%s: bodies and all 8 contacts equal to the reference after each of %d steps (%d mismatching, first %s)" % [label, r.steps, r.mismatches, r.first])
		active_total += r.active_steps
		transitions_total += r.transitions
		print("D3-3 trajectory %s: active steps %d, activation-set transitions %d" % [label, r.active_steps, r.transitions])
	check(active_total > 600 and transitions_total > 10, "non-vacuity: contacts were active in many steps and corners crossed the activation boundary (%d active steps, %d transitions)" % [active_total, transitions_total])


func test_a8_abort_warm_start_reset_and_feature_toggles_stay_equal() -> void:
	# Numerical fault (NaN injected into the box body in the solve of step 80: the step is aborted, every body restored), warm starting off/on, a manual
	# reset of every contact's carried state and a change of the friction coefficient, all applied identically to both worlds.
	var hook: Callable = func(i: int, rig: Dictionary) -> void:
		if i == 80:
			rig.injector.armed = true
		if i == 120:
			rig.world.config.warm_starting = false
		if i == 160:
			rig.world.config.warm_starting = true
		if i == 200:
			for c in rig.contacts:
				c.reset_warm_start()
		if i == 220:
			rig.box.friction = 0.2
	var r: Dictionary = _trajectory(LiveContact, SCENARIOS["drop with spin"], 300, hook)
	check(r.aborted == 1, "exactly one step was aborted by the injected fault in each world (%d)" % r.aborted)
	check(r.mismatches == 0, "equal to the reference after every step, including the aborted one, the warm-start toggles, the reset and the friction change (%d mismatching, first %s)" % [r.mismatches, r.first])
	check(r.active_steps > 100, "the contacts were active through the toggles (%d active steps)" % r.active_steps)


func _swap_box_contacts_for_reference(world) -> int:
	var count: int = 0
	for i in world.constraints.size():
		var c = world.constraints[i]
		if c.get_script().resource_path.ends_with("box_ground_contact.gd"):
			var r = RefContact.new(c.body_a, c.body_b, c.box, c.corner_index, c.plane_point, c.plane_normal, c.activation_distance, c.local_anchor_a, c.local_anchor_b, c.local_normal_a)
			r.geometry_valid = c.geometry_valid
			world.constraints[i] = r
			count += 1
	return count


func _box_contacts(world) -> Array:
	var out: Array = []
	for c in world.constraints:
		if "corner_index" in c and "contact_active" in c:
			out.append(c)
	return out


func test_a9_whole_motorcycle_trajectories_equal_the_reference_contacts() -> void:
	# The full prototype (4 boxes x 8 corners = 32 slots) against the same prototype whose 32 slots are the frozen reference. Scenarios: a bike that is
	# left to topple (corners of all four boxes reach the plane) and a hard-steered ride with a fault in the middle.
	for scenario in ["bike down", "hard steering and a fault"]:
		var wa: SimWorld = SimWorld.new()
		var wb: SimWorld = SimWorld.new()
		var aa = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), wa)
		var ab = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), wb)
		check(_swap_box_contacts_for_reference(wb) == 32 and _box_contacts(wa).size() == 32, "%s: 32 box slots in each world, all of them replaced by the reference in the second" % scenario)
		var steps: int = 1100 if scenario == "bike down" else 500
		var mismatches: int = 0
		var first: String = ""
		var active_steps: int = 0
		var max_active: int = 0
		var transitions: int = 0
		var previous: int = 0
		var inj_a = FaultInjector.new(aa.chassis, aa.swingarm)
		inj_a.victim = aa.chassis
		wa.add_constraint(inj_a)
		var inj_b = FaultInjector.new(ab.chassis, ab.swingarm)
		inj_b.victim = ab.chassis
		wb.add_constraint(inj_b)
		for i in steps:
			var th: float = 0.0
			var st: float = 0.0
			if scenario == "hard steering and a fault":
				th = 0.6
				st = 1.0 if (i / 90) % 2 == 0 else -1.0
			aa.controls.set_inputs(th, 0.0, st)
			ab.controls.set_inputs(th, 0.0, st)
			if scenario == "hard steering and a fault" and i == 250:
				inj_a.armed = true
				inj_b.armed = true
			var ok_a: bool = wa.step()
			var ok_b: bool = wb.step()
			if not ok_a:
				wa.clear_numerical_fault()
			if not ok_b:
				wb.clear_numerical_fault()
			var same: bool = ok_a == ok_b
			for k in wa.bodies.size():
				if _body_bytes(wa.bodies[k]) != _body_bytes(wb.bodies[k]):
					same = false
			var ca: Array = _box_contacts(wa)
			var cb: Array = _box_contacts(wb)
			for k in ca.size():
				if _contact_bytes(ca[k]) != _contact_bytes(cb[k]):
					same = false
			if not same:
				mismatches += 1
				if first == "":
					first = "step %d" % i
			var mask: int = 0
			var n_active: int = 0
			for k in ca.size():
				if ca[k].contact_active:
					mask |= 1 << k
					n_active += 1
			if n_active > 0:
				active_steps += 1
			max_active = maxi(max_active, n_active)
			if mask != previous:
				transitions += 1
			previous = mask
		check(mismatches == 0, "%s: every body and all 32 box contacts equal the reference after each of %d steps (%d mismatching, first %s)" % [scenario, steps, mismatches, first])
		print("D3-3 whole motorcycle %s: steps with an active box corner %d, most active corners %d, activation-set transitions %d" % [scenario, active_steps, max_active, transitions])
		if scenario == "bike down":
			check(active_steps > 100 and transitions > 3, "non-vacuity: box corners became active and the active set changed (%d active steps, %d transitions)" % [active_steps, transitions])


func test_a10_defect_injection_the_oracle_detects_stale_culled_and_drifted_geometry() -> void:
	# Each defect reuses or replaces the geometry wrongly; the same comparison that passes for the live contact (control) must fail for it.
	var control: Dictionary = _trajectory(LiveContact, SCENARIOS["drop with spin"], 300)
	check(control.mismatches == 0, "control: the live contact passes the comparison on this scenario")
	var stale: Dictionary = _trajectory(StaleStepContact, SCENARIOS["fast approach"], 300)
	check(stale.mismatches > 0, "DEFECT INJECTION: geometry of the previous step used for the activation test is detected by the trajectory comparison (%d mismatching steps, first %s)" % [stale.mismatches, stale.first])
	var stale_drop: Dictionary = _trajectory(StaleStepContact, SCENARIOS["drop with spin"], 300)
	check(stale_drop.mismatches > 0, "DEFECT INJECTION: the same stale geometry is detected on a second scenario (%d mismatching steps)" % stale_drop.mismatches)
	var culled: Dictionary = _trajectory(CullingContact, SCENARIOS["drop with spin"], 300)
	check(culled.mismatches > 0, "DEFECT INJECTION: culling the refresh of distant corners (rejected in D2) is detected through refresh_count and the anchors (%d mismatching steps, first %s)" % [culled.mismatches, culled.first])
	var drift: Dictionary = _scan_boundary(DriftContact, 0.0, "drift")
	check(drift.mismatches > 0, "DEFECT INJECTION: a reused geometry that is not bit-identical (gap lower by 1e-7 m) is detected at the activation boundary (%d mismatching preparations)" % drift.mismatches)
	var drift_control: Dictionary = _scan_boundary(LiveContact, 0.0, "control")
	check(drift_control.mismatches == 0, "control: the live contact passes the same boundary scan")
	var no_approach: Dictionary = _trajectory(NoApproachContact, SCENARIOS["fast spin"], 240)
	check(no_approach.mismatches > 0, "DEFECT INJECTION: an activation test that loses the corner velocity is detected (%d mismatching steps)" % no_approach.mismatches)
