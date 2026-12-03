extends RefCounted
## Sequential impulse / projected Gauss-Seidel solver. Operates on generic constraints only.
##  1. prepare every active constraint (Jacobians, physical and split biases, effective mass, physical warm start)
##  2. PHYSICAL pass: iterate `config.solver_iterations` times over all active constraints (`SimConstraint.solve_iteration()`;
##     the default solves each row in order, coupled constraints may override). Changes the physical velocities.
##  3. SPLIT pass (positional correction, M1.3): zero the split velocities of the bodies involved, then iterate
##     `config.solver_iterations` times over all active constraints (`SimConstraint.solve_split_iteration()`). Changes only the
##     bodies' split velocities, never the physical ones, and nothing is warm started.
##  4. finish
## The two passes are independent (the split pass reads only split velocities and its own accumulated impulses; the physical
## pass never reads them), so the order only fixes determinism. Contact friction therefore keeps using the PHYSICAL normal impulse.
## Bodies are modified only through their velocities (physical or split); positions are integrated by SimWorld.

var last_iterations: int = 0
var last_split_iterations: int = 0
## Optional phase profiler (M2.5.4 Stage D1, diagnostics only; set by SimWorld.profiler). null, or a profiler without an open step, runs the code below
## unchanged. With an open step the solver runs _solve_profiled(), which makes exactly the same calls in exactly the same order and only reads a clock
## between runs of same-class constraints.
var profiler = null


func solve(constraints: Array, dt: float, config) -> void:
	var p = profiler
	if p != null and p.step_open:
		_solve_profiled(p, constraints, dt, config)
		return
	var active: Array = []
	for c in constraints:
		if c.enabled:
			c.prepare(dt, config)
			active.append(c)
	last_iterations = 0
	for iteration in config.solver_iterations:
		for c in active:
			c.solve_iteration()
		last_iterations += 1
	for c in active:
		c.body_a.clear_split_velocity()
		c.body_b.clear_split_velocity()
	last_split_iterations = 0
	for iteration in config.solver_iterations:
		for c in active:
			c.solve_split_iteration()
		last_split_iterations += 1
	for c in active:
		c.finish()


## The same solve as above, call for call: prepare each enabled constraint in registration order, `solver_iterations` physical iterations over the
## active list, the split-velocity clearing, `solver_iterations` split iterations, finish. The only addition is the clock. After prepare, the active list is
## cut ONCE into contiguous GROUPS of same-class constraints (a class RUN, in registration order, so concatenating the groups gives the active list back
## and every iteration calls the constraints in exactly the original order). The clock is read once per group per iteration, and the elapsed time since
## the previous reading is added to that group's class for the stage. The readings of a stage chain from the start of the solver phase to its end (the
## loop bookkeeping between two calls belongs to the group it falls into), so the class times of a stage add up exactly to the phase time.
func _solve_profiled(p, constraints: Array, dt: float, config) -> void:
	var class_count: int = p.CLASS_COUNT
	var active: Array = []
	var groups: Array = []  # Array of Array: contiguous same-class runs of `active`
	var group_class: PackedInt32Array = PackedInt32Array()
	# --- prepare ---
	var t_prev: int = p.last_mark_us
	var prev_k: int = -1
	var rows_total: int = 0
	var group: Array = []
	for c in constraints:
		if c.enabled:
			var k: int = p.classify(c)
			if k != prev_k:
				if prev_k >= 0:
					var t: int = p.now()
					p.class_us[p.ST_PREPARE * class_count + prev_k] += t - t_prev
					t_prev = t
				group = []
				groups.append(group)
				group_class.append(k)
				prev_k = k
			c.prepare(dt, config)
			active.append(c)
			group.append(c)
			var n_rows: int = c.rows.size()
			p.class_constraints[k] += 1
			p.class_rows[k] += n_rows
			rows_total += n_rows
	var t_end: int = p.now()
	if prev_k >= 0:
		p.class_us[p.ST_PREPARE * class_count + prev_k] += t_end - t_prev
	p.mark_at(p.PH_SOLVER_PREPARE, t_end)
	p.constraints_active = active.size()
	p.rows_total = rows_total
	var group_count: int = groups.size()
	# --- physical pass ---
	last_iterations = 0
	t_prev = p.last_mark_us
	var base: int = p.ST_PHYSICAL * class_count
	for iteration in config.solver_iterations:
		for g in group_count:
			for c in groups[g]:
				c.solve_iteration()
			var t: int = p.now()
			p.class_us[base + group_class[g]] += t - t_prev
			t_prev = t
		last_iterations += 1
	p.mark_at(p.PH_SOLVER_PHYSICAL, t_prev if group_count > 0 else p.now())
	p.physical_iterations = last_iterations
	# --- split velocity clearing (its own phase, so the split phase below is only iterations) ---
	for c in active:
		c.body_a.clear_split_velocity()
		c.body_b.clear_split_velocity()
	p.mark(p.PH_SOLVER_SPLIT_SETUP)
	# --- split pass ---
	last_split_iterations = 0
	t_prev = p.last_mark_us
	base = p.ST_SPLIT * class_count
	for iteration in config.solver_iterations:
		for g in group_count:
			for c in groups[g]:
				c.solve_split_iteration()
			var t: int = p.now()
			p.class_us[base + group_class[g]] += t - t_prev
			t_prev = t
		last_split_iterations += 1
	p.mark_at(p.PH_SOLVER_SPLIT, t_prev if group_count > 0 else p.now())
	p.split_iterations = last_split_iterations
	# --- finish ---
	t_prev = p.last_mark_us
	base = p.ST_FINISH * class_count
	for g in group_count:
		for c in groups[g]:
			c.finish()
		var t: int = p.now()
		p.class_us[base + group_class[g]] += t - t_prev
		t_prev = t
	p.mark_at(p.PH_SOLVER_FINISH, t_prev if group_count > 0 else p.now())
