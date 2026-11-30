extends "res://Tests/sim_test_case.gd"
## M2.5.4 Stage B: the optimised TirePatchSampler.sample() must be BIT-IDENTICAL to the frozen M2.5.3 reference
## (Tests/reference_tire_patch_sampler.gd). The whole result Dictionary (keys, key order, types, every float32/float64 value, invalid
## reasons) is compared through var_to_bytes, i.e. exact equality including floating-point bit patterns; no tolerance is used anywhere.
## Poses come from a fixed-seed generator, so the comparison is deterministic.

const TireGeometry = preload("res://Simulation/Motorcycle/tire_geometry.gd")
const TirePatchSampler = preload("res://Simulation/Motorcycle/tire_patch_sampler.gd")
const Reference = preload("res://Tests/reference_tire_patch_sampler.gd")


func _same(args: Array, message: String) -> bool:
	var a: Dictionary = TirePatchSampler.sample.callv(args)
	var b: Dictionary = Reference.sample.callv(args)
	var equal: bool = var_to_bytes(a) == var_to_bytes(b)
	check(equal, "%s: the result differs from the M2.5.3 reference" % message)
	check(a["samples"].size() == b["samples"].size(), "%s: sample count" % message)
	# E2: sample_compressed() = the reference result whose samples are filtered to gap < 0 (same order, same Dictionaries, same total_area).
	var expected: Dictionary = b.duplicate()
	var kept: Array = []
	for smp in b["samples"]:
		if smp["gap"] < 0.0:
			kept.append(smp)
	expected["samples"] = kept
	var c: Dictionary = TirePatchSampler.sample_compressed.callv(args)
	check(var_to_bytes(c) == var_to_bytes(expected), "%s: sample_compressed() differs from the filtered M2.5.3 reference" % message)
	check(c["samples"].size() == kept.size(), "%s: compressed sample count" % message)
	return equal


func _random_unit_quaternion(rng: RandomNumberGenerator) -> Quaternion:
	return Quaternion(Vector3(rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0), rng.randf_range(-1.0, 1.0)).normalized(), rng.randf_range(-PI, PI))


func test_a_poses_planes_geometries_and_grids_are_bit_identical() -> void:
	var rng: RandomNumberGenerator = RandomNumberGenerator.new()
	rng.seed = 253
	var geometries: Array = [[0.18, 0.10, 0.31], [0.18, 0.09, 0.31], [0.12, 0.30, 0.28], [0.20, 0.12, 0.33], [0.05, 0.025, 0.2]]
	var grids: Array = [[2, 3], [3, 4], [9, 48], [8, 7], [17, 96], [5, 200]]
	for g in geometries:
		var geometry = TireGeometry.new(g[0], g[1])
		for grid in grids:
			for k in 4:
				var q: Quaternion = _random_unit_quaternion(rng)
				var n: Vector3 = Vector3(rng.randf_range(-1.0, 1.0), rng.randf_range(0.2, 1.0), rng.randf_range(-1.0, 1.0)).normalized()
				var pos: Vector3 = Vector3(rng.randf_range(-2.0, 2.0), rng.randf_range(-0.1, 0.6), rng.randf_range(-2.0, 2.0))
				var plane_point: Vector3 = Vector3(rng.randf_range(-1.0, 1.0), rng.randf_range(-0.2, 0.2), rng.randf_range(-1.0, 1.0))
				_same([pos, q, geometry, g[2], plane_point, n, grid[0], grid[1]], "geometry %s grid %s pose %d" % [g, grid, k])


func test_b_canonical_poses_are_bit_identical() -> void:
	var geometry = TireGeometry.new(0.18, 0.10)
	var camber: Quaternion = Quaternion(Vector3(0.0, 0.0, 1.0), 0.3)
	var spin: Quaternion = Quaternion(Vector3(1.0, 0.0, 0.0), 0.7)
	var yaw: Quaternion = Quaternion(Vector3(0.0, 1.0, 0.0), 0.2)
	var poses: Array = [Quaternion.IDENTITY, camber, (yaw * camber * spin).normalized(), Quaternion(Vector3(0.0, 0.0, 1.0), PI * 0.5), Quaternion(Vector3(0.0, 1.0, 0.0), PI)]
	for q in poses:
		for height in [0.5, 0.31, 0.30, 0.2, -0.05, 0.0]:
			_same([Vector3(1.0, height, 3.0), q, geometry, 0.31, Vector3.ZERO, Vector3.UP, 9, 48], "canonical pose h=%s" % height)


func test_c_boundary_geometry_and_counts() -> void:
	# Semicircular tread (rho = w / 2), the smallest and the largest legal grids.
	_same([Vector3(0.0, 0.3, 0.0), Quaternion.IDENTITY, TireGeometry.new(0.18, 0.09), 0.31, Vector3.ZERO, Vector3.UP, 2, 3], "semicircular, minimum grid")
	_same([Vector3(0.0, 0.3, 0.0), Quaternion(Vector3.BACK, 0.4), TireGeometry.new(0.18, 0.09), 0.31, Vector3.ZERO, Vector3.UP, 64, 256], "semicircular, maximum grid")
	_same([Vector3(0.0, 0.3, 0.0), Quaternion.IDENTITY, TireGeometry.new(0.18, 0.10), 0.31, Vector3.ZERO, Vector3.UP, 1, 48], "lateral count below minimum")
	_same([Vector3(0.0, 0.3, 0.0), Quaternion.IDENTITY, TireGeometry.new(0.18, 0.10), 0.31, Vector3.ZERO, Vector3.UP, 9, 2], "circumferential count below minimum")
	_same([Vector3(0.0, 0.3, 0.0), Quaternion.IDENTITY, TireGeometry.new(0.18, 0.10), 0.31, Vector3.ZERO, Vector3.UP, 65, 257], "counts above maximum")


func test_d_invalid_and_non_finite_inputs_fail_identically() -> void:
	var g = TireGeometry.new(0.18, 0.10)
	var q: Quaternion = Quaternion.IDENTITY
	var p: Vector3 = Vector3(0.0, 0.3, 0.0)
	_same([p, q, null, 0.31, Vector3.ZERO, Vector3.UP, 9, 48], "null geometry")
	_same([p, q, TireGeometry.new(0.0, 0.10), 0.31, Vector3.ZERO, Vector3.UP, 9, 48], "zero width")
	_same([p, q, TireGeometry.new(0.18, 0.05), 0.31, Vector3.ZERO, Vector3.UP, 9, 48], "crown radius below half the width")
	_same([p, q, g, 0.0, Vector3.ZERO, Vector3.UP, 9, 48], "zero wheel radius")
	_same([p, q, g, NAN, Vector3.ZERO, Vector3.UP, 9, 48], "NaN wheel radius")
	_same([p, q, g, 0.05, Vector3.ZERO, Vector3.UP, 9, 48], "shoulder drop above the wheel radius")
	_same([Vector3(NAN, 0.3, 0.0), q, g, 0.31, Vector3.ZERO, Vector3.UP, 9, 48], "NaN position")
	_same([Vector3(INF, 0.3, 0.0), q, g, 0.31, Vector3.ZERO, Vector3.UP, 9, 48], "infinite position")
	_same([p, Quaternion(0.0, 0.0, 0.0, 2.0), g, 0.31, Vector3.ZERO, Vector3.UP, 9, 48], "non-unit quaternion")
	_same([p, q, g, 0.31, Vector3(NAN, 0.0, 0.0), Vector3.UP, 9, 48], "NaN plane point")
	_same([p, q, g, 0.31, Vector3.ZERO, Vector3(0.0, 2.0, 0.0), 9, 48], "non-unit plane normal")
	_same([p, q, g, 0.31, Vector3.ZERO, Vector3(0.0, NAN, 0.0), 9, 48], "NaN plane normal")
	# Finite inputs whose signed gap overflows float32 (the 'too large for a finite result' path).
	_same([Vector3(3.0e38, 3.0e38, 3.0e38), q, g, 0.31, Vector3(-3.0e38, -3.0e38, -3.0e38), Vector3(0.57735, 0.57735, 0.57735), 9, 48], "gap overflow")
	_same([Vector3(1.0e38, 0.3, 0.0), q, g, 0.31, Vector3.ZERO, Vector3.UP, 9, 48], "huge but finite position")
