extends "res://Simulation/Motorcycle/tire_patch_normal_support.gd"
## FROZEN REFERENCE (M2.5.4 Stage D3-2): the tyre patch support as it behaved at base commit ff8fa8d, where the normal rows were ALWAYS solved with the
## general two-body row update. It is the live support with ONE method pinned: _solve_normal_rows() runs the loop of SimConstraint.solve_iteration() at
## ff8fa8d (every row's solve(), registration order). Everything else (sampling, row building, prepare, warm start, aggregate, tangential response,
## split pass, finish, profiling) is the live code, which this change does not alter; the row's general solve() is compared with the frozen row by
## Tests/test_tire_one_sided_ground_row.gd. Test code only: never preload it from Simulation/, never edit it.

func _solve_normal_rows() -> void:
	for row in rows:
		row.solve()
