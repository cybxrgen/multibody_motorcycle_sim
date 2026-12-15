extends "res://Simulation/Solver/constraint_row.gd"
## A ConstraintRow whose VELOCITY-SIDE angular Jacobian differs from its IMPULSE-SIDE (wrench) angular Jacobian.
## Opt-in: no existing constraint uses it, and ConstraintRow itself is unchanged, so every other row keeps its behaviour. The
## tyre patch (TirePatchNormalSupport) is its only user. Equations and rationale: PHYSICS_CONVENTIONS.md ("Velocity-side and
## impulse-side Jacobians").
##
## Two different maps share one scalar row:
##   impulse side (physical wrench, inherited fields linear_a/b, angular_a/b):  a scalar impulse lambda changes the bodies by
##       dv = M^-1 J_lin lambda,  domega = I_w^-1 J_ang lambda          (warm start, solve(), accumulated impulse)
##   velocity side (what the row measures and how stiff it is, fields linear_a/b and velocity_angular_a/b = J_v_ang):
##       Cdot   = J_lin . v + J_v_ang . omega                           (compute_velocity)
##       K      = J_lin M^-1 J_lin^T + J_v_ang I_w^-1 J_v_ang           (compute_k; effective mass = 1/(K + softness))
## The linear part is shared. A velocity-side angular Jacobian that differs from the wrench is not a mistake: the wrench is the real
## moment of the impulse (a force at the sample point), while Cdot must be a rate that the model defines to exclude a rigid
## motion that does not change the constrained quantity (for the tyre: the spin about the axle, which only slides the tread
## along itself).
## The effective mass uses J_v on both sides, J_v M^-1 J_v^T, as specified for the tyre. The exact response of Cdot to a unit impulse
## is J_v M^-1 J_i^T; the two agree whenever J_v I_w^-1 (J_i_ang - J_v_ang) = 0, which holds for the tyre because the axle u is a
## principal axis of the wheel inertia and J_v_ang is perpendicular to u (documented limitation otherwise).
## Split channel: the split impulse is a POSE correction, not a physical impulse, so it uses the velocity-side Jacobian on both
## sides (measure and apply). That is the gradient of the constrained quantity with respect to the pose: a rotation about the
## axle does not change the surface of revolution and the correction therefore never spins the wheel. The physical wrench never
## enters the split velocities, so the physical/split separation of the solver is preserved.
## Nothing here is cached: Cdot is evaluated from the CURRENT velocities in every iteration, so velocity changes made earlier in the
## same step (including the spin change caused by this row's own wrench) enter exactly through J_v.

## Velocity-side angular Jacobians of body A and body B. Owners must set them with every Jacobian update (they are not derived from
## angular_a/b); a row of this class that never receives them measures no angular velocity.
var velocity_angular_a: Vector3 = Vector3.ZERO
var velocity_angular_b: Vector3 = Vector3.ZERO


func compute_velocity() -> float:
	return linear_a.dot(body_a.linear_velocity) + velocity_angular_a.dot(body_a.angular_velocity) \
		+ linear_b.dot(body_b.linear_velocity) + velocity_angular_b.dot(body_b.angular_velocity)


## K = J_v M^-1 J_v^T (current world inverse inertia).
func compute_k() -> float:
	return body_a.inverse_mass * linear_a.dot(linear_a) \
		+ velocity_angular_a.dot(body_a.inverse_inertia_world * velocity_angular_a) \
		+ body_b.inverse_mass * linear_b.dot(linear_b) \
		+ velocity_angular_b.dot(body_b.inverse_inertia_world * velocity_angular_b)


func compute_split_velocity() -> float:
	return linear_a.dot(body_a.split_linear_velocity) + velocity_angular_a.dot(body_a.split_angular_velocity) \
		+ linear_b.dot(body_b.split_linear_velocity) + velocity_angular_b.dot(body_b.split_angular_velocity)


## Pose correction along the velocity-side Jacobian (never the physical wrench); changes only the split velocities.
func apply_split_impulse(magnitude: float) -> void:
	body_a.split_linear_velocity += linear_a * (body_a.inverse_mass * magnitude)
	body_a.split_angular_velocity += body_a.inverse_inertia_world * (velocity_angular_a * magnitude)
	body_b.split_linear_velocity += linear_b * (body_b.inverse_mass * magnitude)
	body_b.split_angular_velocity += body_b.inverse_inertia_world * (velocity_angular_b * magnitude)


## solve() of ConstraintRow with this class's compute_velocity() written out (same operands, same order; apply_impulse() is the
## inherited wrench-side one). Required because ConstraintRow.solve() inlines the base compute_velocity().
func solve() -> void:
	var ba: SimRigidBody = body_a
	var bb: SimRigidBody = body_b
	var cdot: float = linear_a.dot(ba.linear_velocity) + velocity_angular_a.dot(ba.angular_velocity) \
		+ linear_b.dot(bb.linear_velocity) + velocity_angular_b.dot(bb.angular_velocity)
	var delta: float = -effective_mass * (cdot + bias + softness * accumulated_impulse)
	var new_total: float = clampf(accumulated_impulse + delta, min_impulse, max_impulse)
	delta = new_total - accumulated_impulse
	accumulated_impulse = new_total
	ba.linear_velocity += linear_a * (ba.inverse_mass * delta)
	ba.angular_velocity += ba.inverse_inertia_world * (angular_a * delta)
	bb.linear_velocity += linear_b * (bb.inverse_mass * delta)
	bb.angular_velocity += bb.inverse_inertia_world * (angular_b * delta)


## solve_split() of ConstraintRow with this class's compute_split_velocity() and apply_split_impulse() written out (same operands,
## same order): the velocity-side angular Jacobian is used for both measuring and applying the split correction.
func solve_split() -> void:
	if not split_enabled:
		return
	var ba: SimRigidBody = body_a
	var bb: SimRigidBody = body_b
	var cdot: float = linear_a.dot(ba.split_linear_velocity) + velocity_angular_a.dot(ba.split_angular_velocity) \
		+ linear_b.dot(bb.split_linear_velocity) + velocity_angular_b.dot(bb.split_angular_velocity)
	var delta: float = -effective_mass * (cdot + split_bias + softness * split_accumulated_impulse)
	var new_total: float = clampf(split_accumulated_impulse + delta, split_min_impulse, split_max_impulse)
	delta = new_total - split_accumulated_impulse
	split_accumulated_impulse = new_total
	ba.split_linear_velocity += linear_a * (ba.inverse_mass * delta)
	ba.split_angular_velocity += ba.inverse_inertia_world * (velocity_angular_a * delta)
	bb.split_linear_velocity += linear_b * (bb.inverse_mass * delta)
	bb.split_angular_velocity += bb.inverse_inertia_world * (velocity_angular_b * delta)


## M2.5.4 Stage D3-2: solve() for a row whose body A is INERT (zero inverse mass, zero world inverse inertia, exactly zero linear and angular
## velocity), so that every A-side term of solve() is an exact zero: the two A dot products of cdot are +-0 and the two A velocity updates add
## +-0 (an inverse mass of 0 times delta, and a zero Basis times a vector). This method omits those terms and keeps every B-side expression, its
## operands and its operand order, the bound clamp, the accumulated impulse update and the separation between velocity_angular_b (measured)
## and angular_b (the wrench that is applied) exactly as in solve(). Values equal solve()'s except possibly the SIGN of an exact zero (a
## sum ((+-0) + B1) + B2 equals B1 + B2 in value). It must NEVER be called for a body A that has not been verified inert: the caller owns the guard
## (TirePatchNormalSupport._ground_inert: the ground is inert AND linear_a, angular_a and velocity_angular_a are finite, evaluated in every prepare(); a non-finite
## omitted Jacobian must run the general solve(), whose 0 * inf = NaN is a numerical fault the omission would hide). Not used by any other constraint.
func solve_one_sided() -> void:
	var bb: SimRigidBody = body_b
	var cdot: float = linear_b.dot(bb.linear_velocity) + velocity_angular_b.dot(bb.angular_velocity)
	var delta: float = -effective_mass * (cdot + bias + softness * accumulated_impulse)
	var new_total: float = clampf(accumulated_impulse + delta, min_impulse, max_impulse)
	delta = new_total - accumulated_impulse
	accumulated_impulse = new_total
	bb.linear_velocity += linear_b * (bb.inverse_mass * delta)
	bb.angular_velocity += bb.inverse_inertia_world * (angular_b * delta)
