extends SceneTree
## Whole-trajectory digest harness for Stage D3 (tool, not part of the suite). Runs ONE scenario on the tree given by --path and prints a per-step MD5 chain
## checkpoint every 200 steps and the final chain. Run the SAME script on the base tree and on the candidate tree and diff the outputs. Scenarios: ride, wheelie, idle, pid, hardsteer, random, fault (see TESTING.md, Stage D3 validation).
## Digest per step: every body (position, orientation, physical and split velocities), and for every constraint of the world every SCRIPT variable of
## basic type (bool/int/float/vectors/quaternion/basis/packed arrays), recursively through Arrays/Dictionaries, with the rows of the constraint serialised
## field by field. Excluded by name: the D3-1 selection lists (they do not exist in the base tree), object references and profilers.
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const SimConstraintScript = preload("res://Simulation/Solver/sim_constraint.gd")

const EXCLUDED: Array = ["_physical_rows", "_split_rows", "_ground_inert", "profiler", "body_a", "body_b"]
const ROW_FIELDS: Array = ["linear_a", "angular_a", "linear_b", "angular_b", "bias", "softness", "effective_mass", "accumulated_impulse", "min_impulse",
	"max_impulse", "split_enabled", "split_bias", "split_min_impulse", "split_max_impulse", "split_accumulated_impulse", "velocity_angular_a", "velocity_angular_b"]

class Injector extends "res://Simulation/Solver/sim_constraint.gd":
	var victim = null
	var armed: bool = false
	func solve_iteration() -> void:
		if armed:
			armed = false
			victim.linear_velocity = Vector3(NAN, NAN, NAN)

var hash_state: PackedByteArray = PackedByteArray()
var inactive_hinge_row_visits: int = 0
var hinge_row_visits: int = 0
var aborted_steps: int = 0
var box_active_slots: int = 0  # D3-3 coverage: slot-steps in which a box-ground corner was active
var box_active_steps: int = 0

func _is_basic(v) -> bool:
	match typeof(v):
		TYPE_BOOL, TYPE_INT, TYPE_FLOAT, TYPE_VECTOR2, TYPE_VECTOR3, TYPE_QUATERNION, TYPE_BASIS, TYPE_PACKED_FLOAT32_ARRAY, TYPE_PACKED_FLOAT64_ARRAY, TYPE_PACKED_INT32_ARRAY, TYPE_PACKED_VECTOR3_ARRAY, TYPE_STRING, TYPE_TRANSFORM3D, TYPE_NIL:
			return true
	return false

func _ser(v, out: Array, depth: int) -> void:
	if depth > 4:
		return
	if _is_basic(v):
		out.append(v)
	elif v is Array:
		var sub: Array = []
		for e in v:
			_ser(e, sub, depth + 1)
		out.append(sub)
	elif v is Dictionary:
		var sub: Array = []
		for k in v:
			sub.append(str(k))
			_ser(v[k], sub, depth + 1)
		out.append(sub)
	elif v is Object and v != null and "accumulated_impulse" in v:
		var f: Array = []
		for name in ROW_FIELDS:
			if name in v:
				f.append(v.get(name))
		out.append(f)

func _constraint_state(c) -> Array:
	var out: Array = []
	out.append(c.get_script().resource_path.get_file())
	for p in c.get_property_list():
		if (p.usage & PROPERTY_USAGE_SCRIPT_VARIABLE) == 0:
			continue
		var n: String = p.name
		if n in EXCLUDED:
			continue
		out.append(n)
		_ser(c.get(n), out, 0)
	return out

func _step_digest(world) -> PackedByteArray:
	var all: Array = []
	for b in world.bodies:
		all.append([b.position, b.orientation, b.linear_velocity, b.angular_velocity, b.split_linear_velocity, b.split_angular_velocity])
	for c in world.constraints:
		all.append(_constraint_state(c))
	return var_to_bytes(all)

func _chain(world) -> void:
	var ctx := HashingContext.new()
	ctx.start(HashingContext.HASH_MD5)
	ctx.update(hash_state)
	ctx.update(_step_digest(world))
	hash_state = ctx.finish()

func _count_hinge_rows(asm) -> void:
	for h in [asm.steering_joint, asm.swingarm_joint, asm.front_axle_joint, asm.rear_axle_joint]:
		for row in h.rows:
			hinge_row_visits += 1
			if row.min_impulse == 0.0 and row.max_impulse == 0.0:
				inactive_hinge_row_visits += 1

func _count_box_slots(world) -> void:
	var any: bool = false
	for c in world.constraints:
		if "corner_index" in c and "contact_active" in c and c.contact_active:
			box_active_slots += 1
			any = true
	if any:
		box_active_steps += 1

func _initialize() -> void:
	var scenario: String = "ride"
	var steps_override: int = -1
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--scenario="): scenario = a.trim_prefix("--scenario=")
		if a.begins_with("--steps="): steps_override = int(a.trim_prefix("--steps="))
	var world = SimWorld.new()
	var asm = MotorcycleBuilder.build(MotorcyclePrototype.config_with_patches(), world)
	var injector = Injector.new(asm.chassis, asm.swingarm)
	injector.victim = asm.chassis
	world.add_constraint(injector)
	var n: int = {"ride": 2400, "wheelie": 2400, "idle": 2400, "pid": 1800, "hardsteer": 1800, "random": 3000, "fault": 1500, "topple": 1500}.get(scenario, 1200)
	if steps_override > 0: n = steps_override
	var rng := RandomNumberGenerator.new()
	rng.seed = 20261204
	var th := 0.0; var br := 0.0; var st := 0.0
	var C = asm.controls
	var t0 := Time.get_ticks_msec()
	for i in n:
		match scenario:
			"ride":
				th = 1.0; br = 0.0
				var m := i % 480
				st = 0.08 if (m >= 120 and m < 240) else (-0.08 if m >= 360 else 0.0)
			"wheelie":
				th = 1.0; st = 0.0
				if i >= 300 and (i - 300) % 400 < 20:
					asm.chassis.apply_torque((asm.chassis.orientation * Vector3.RIGHT) * 3000.0)
			"idle":
				th = 0.0; st = 0.0
			"hardsteer":
				th = 0.6; st = 1.0 if (i / 90) % 2 == 0 else -1.0
			"pid":
				th = 0.5; st = 0.0
				if i == 100: C.set_mode(C.Mode.STEERING_ANGLE); C.set_pid_setpoint(0.2)
				elif i == 500: C.set_pid_setpoint(-0.15)
				elif i == 800: C.set_mode(C.Mode.MANUAL)
				elif i == 1000: C.set_mode(C.Mode.DISABLED)
				elif i == 1200: C.set_mode(C.Mode.STEERING_ANGLE); C.set_pid_setpoint(0.0)
				if i >= 800 and i < 1000: st = 0.4
			"random":
				if i % 37 == 0 or i == 0:
					th = rng.randf() if rng.randf() < 0.7 else 0.0
					br = rng.randf() * 0.6 if rng.randf() < 0.3 else 0.0
					st = rng.randf_range(-1.0, 1.0) if rng.randf() < 0.5 else 0.0
				if i % 331 == 0 and i > 0:
					C.set_mode([C.Mode.DISABLED, C.Mode.MANUAL, C.Mode.STEERING_ANGLE][rng.randi() % 3])
					C.set_pid_setpoint(rng.randf_range(-0.3, 0.3))
			"topple":
				th = 0.0; st = 0.0
			"fault":
				th = 0.4; st = 0.3 if (i / 100) % 2 == 1 else 0.0
				if i == 300 or i == 900:
					injector.armed = true
		C.set_inputs(th, br, st)
		var ok: bool = world.step()
		if not ok:
			aborted_steps += 1
			world.clear_numerical_fault()
		_count_hinge_rows(asm)
		_count_box_slots(world)
		_chain(world)
		if (i + 1) % 200 == 0:
			print("%s step %d chain %s pos=%s" % [scenario, i + 1, hash_state.hex_encode(), asm.chassis.position])
	print("%s FINAL chain %s steps=%d aborted=%d hinge_row_slots=%d inactive_hinge_row_slots=%d box_active_slots=%d box_active_steps=%d wall_ms=%d" % [scenario, hash_state.hex_encode(), n, aborted_steps, hinge_row_visits, inactive_hinge_row_visits, box_active_slots, box_active_steps, Time.get_ticks_msec() - t0])
	quit(0)
