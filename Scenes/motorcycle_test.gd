extends Node3D
## Motorcycle demonstration and diagnostic scene (M2.4.2, patch contact since M2.5.3 Stage D): the motorcycle assembly (six rigid bodies, four free
## hinges, the fork's prismatic joint with a spring-damper and finite travel, the rear spring-damper) under GRAVITY on a flat static ground plane
## (y = 0), built by MotorcycleBuilder from the ILLUSTRATIVE prototype parameters (not a real motorcycle) with
## MotorcyclePrototype.config_with_patches(). Each wheel carries its OWN distributed finite-width contact patch (TirePatchNormalSupport, one
## aggregate constraint per wheel, registered by the builder INSTEAD of a one-point contact): TireGeometry (per-tyre width and crown radius)
## supplies the finite-width physical surface, the normal support is spread over the physically compressed tread samples (compliant, area
## weighted), and the existing tyre model (longitudinal and lateral slip, combined-slip friction ellipse, rolling resistance) stays the ONLY owner
## of the aggregate tangential traction and rolling resistance of that wheel (no generic Coulomb friction, no per-sample traction).
## Tyre and patch values are illustrative prototype parameters, NOT measured tyre data. Nothing is positioned by hand: the scene only advances the
## world with the fixed-step accumulator and renders PUBLISHED state; it never writes physical state.
## A wheel WITHOUT a patch specification (not the case in this scene's configuration, but supported by the assembly and by this scene's reporting
## code) keeps the legacy one-point contact (TireGroundContact / WheelGroundContact) and its one-point reporting, selected per wheel.
##
## PHYSICAL MODEL vs USER INPUT (M2.5.2). The physical model is everything the world integrates by itself: bodies, joints, suspension, the
## tyre contact patches and the PHYSICAL COLLISION BOXES of the four structural bodies (chassis, steering assembly, fork slider, swingarm), which
## touch the ground through eight corner contacts each (generic ContactConstraint); the wheels have none (the tyre patch is their only
## ground contact). The only input is the basic direct control component (MotorcycleControls, a force provider evaluated at every fixed
## step) that this scene feeds with normalized inputs read from the keyboard: W / Up throttle (axle torque on the rear wheel), S / Down
## brake (opposing torque on both wheels), A / Left and D / Right steering (steering-hinge motor, limited torque and angle). Releasing a
## key returns that input to zero (no torque; at zero steering the steering motor is released and the hinge is free). It is NOT an engine, clutch,
## gearbox, drivetrain, brake system or rider: no balancing, no countersteering. The manual path has no controller; the only closed-loop facility is the
## optional TEMPORARY steering-angle PID test mode of M2.5.4.4 (off by default, F3/F4 below), which is not a rider model and does not balance.
##
## NOT a ride, NOT self-balancing, NOT a complete tyre model: the patch is a compliant rigid-wheel contact model, not a deformable or empirical tyre,
## and it is not a roll-stability model (it only gives the contact its finite-width lateral lever arm); a riderless motorcycle has no rider, controller
## or stabilizer, and no sustained upright behaviour is claimed. If it topples it falls onto its structural boxes, which can touch the ground. That is
## expected behaviour, not a defect.
##
## Colors: chassis blue-grey, steering assembly orange, fork slider cyan, swingarm green, front wheel red, rear wheel yellow; wheels carry
## a contrasting spoke bar and valve marker so their rotation is visible; the large grid floor (minor 1 m / major 10 m lines, X axis reddish, Z axis bluish; visual only) lies on the ground plane y = 0. Contact markers (spheres at
## each wheel's lowest point, derived from the interpolated published pose): for a PATCHED wheel the finite-width lowest point
## (TireGeometry.lowest_point with the patch's configured geometry), GREEN only while the patch is in AGGREGATE PHYSICAL contact, ORANGE otherwise
## (geometric proximity alone is not contact); for a wheel without a patch the circular lowest point, GREEN = touching (|gap| < 0.1 mm or
## penetrating), ORANGE = separated.
## Overlay: magenta/cyan crosses are the two anchors of each constraint (hinges and contacts). The label lists, per tyre, the signed gap,
## the normal load (last step's normal impulse / dt, read-only), the tyre slips (patched wheel: at the patch's centre of pressure, only while the aggregate contact is valid; otherwise "slip n/a"), the longitudinal and lateral tyre force, the
## friction-ellipse utilisation and the rolling-resistance moment, and the number of active box-ground corner contacts per body.
## Keys: W/Up throttle, S/Down brake, A/Left steer left, D/Right steer right, Space pause/resume, N single step (paused), R reset,
## L local axes, C COM markers, J anchors, F9 start / F10 stop the runtime performance recording (M2.5.4.2, JSON Lines under user://logs/; a
## status line is added to the label; observability only, no physics effect), G wireframe (off by default): the PHYSICAL collision boxes (the same MotorcycleCollisionBox objects that generate the
## box-ground contacts) in white, plus the finite-width tyre surfaces (front green, rear violet; geometry only, no wheel box), P contact-patch samples (candidates dim, active bright; read-only), F1 show/hide ALL diagnostics (the HUD panel with rendered FPS and frame time AND the detailed telemetry text; hidden by default, only the compact help line stays), F2 HUD compact/expanded (only while the diagnostics are shown),
## F3 PID enable/disable, F4 PID mode (MANUAL / STEERING_ANGLE), F5 select the parameter (setpoint, Kp, Ki, Kd), = / - increase / decrease it, F6 reset the PID state
## (M2.5.4.4: a TEMPORARY interactive test controller on the existing steering hinge motor; not a rider, not balancing; see MotorcycleControls),
## mouse drag orbit, wheel zoom, Home reset the orbit-follow camera (M2.5.4.3; the camera follows the interpolated published chassis pose, presentation only).

const TireGeometry = preload("res://Simulation/Motorcycle/tire_geometry.gd")
const SimWorld = preload("res://Simulation/Core/sim_world.gd")
const SimBodyState = preload("res://Simulation/Core/sim_body_state.gd")
const MotorcycleBuilder = preload("res://Simulation/Motorcycle/motorcycle_builder.gd")
const MotorcyclePrototype = preload("res://Simulation/Motorcycle/motorcycle_prototype.gd")
const WheelGroundContact = preload("res://Simulation/Motorcycle/wheel_ground_contact.gd")
const SimulationRenderer = preload("res://Simulation/Presentation/simulation_renderer.gd")
const SimulationDebug = preload("res://Simulation/Debug/simulation_debug.gd")
const TireModel = preload("res://Simulation/Motorcycle/tire_model.gd")
const GeometryWireframe = preload("res://Simulation/Debug/geometry_wireframe.gd")
const TirePatchDebug = preload("res://Simulation/Debug/tire_patch_debug.gd")
const RuntimeRecorder = preload("res://Simulation/Debug/runtime_recorder.gd")
const TelemetryProbe = preload("res://Simulation/Debug/motorcycle_telemetry_probe.gd")
const OrbitFollowCamera = preload("res://Simulation/Presentation/orbit_follow_camera.gd")
const GridFloor = preload("res://Simulation/Presentation/grid_floor.gd")
const DebugHud = preload("res://Simulation/Debug/debug_hud.gd")

## Keyboard state -> normalized control inputs (throttle, brake, steering). Pure function of the pressed keys so it can be tested; physics code
## never polls the keyboard. `is_down` is a Callable(int keycode) -> bool. Steering: +1 = steer LEFT (the positive steering-hinge angle).
static func inputs_from_keys(is_down: Callable) -> Vector3:
	var throttle: float = 1.0 if (is_down.call(KEY_W) or is_down.call(KEY_UP)) else 0.0
	var brake: float = 1.0 if (is_down.call(KEY_S) or is_down.call(KEY_DOWN)) else 0.0
	var steering: float = 0.0
	if is_down.call(KEY_A) or is_down.call(KEY_LEFT):
		steering += 1.0
	if is_down.call(KEY_D) or is_down.call(KEY_RIGHT):
		steering -= 1.0
	return Vector3(throttle, brake, steering)


var world: SimWorld
var assembly = null
var renderer: SimulationRenderer = SimulationRenderer.new()
var debug_overlay: SimulationDebug = SimulationDebug.new()
var wireframe: GeometryWireframe = GeometryWireframe.new()
var patch_view: TirePatchDebug = TirePatchDebug.new()
var paused: bool = false
## M2.5.4.2 runtime performance recorder (F9 start, F10 stop). The probe is attached to the world only while a recording is active.
var recorder: RuntimeRecorder = RuntimeRecorder.new()
var telemetry: TelemetryProbe = TelemetryProbe.new()

## M2.5.4.3 presentation components (none of them touches the simulation): the orbit-follow camera (follows the interpolated published chassis
## pose), the large visual grid floor (the physical ground is still the infinite plane y = 0 of the ground body) and the debug HUD (F1 / F2).
var _camera: OrbitFollowCamera = OrbitFollowCamera.new()
var grid_floor: GridFloor = GridFloor.new()
var hud: DebugHud = DebugHud.new()
var _label: Label = Label.new()  # compact help / status text, always visible
var _diag_label: Label = Label.new()  # detailed telemetry text, shown with the HUD (F1)
## Fixed steps executed by the N key since the last rendered frame (reported with the automatic ones in the HUD's steps/frame, then cleared).
var _manual_steps: int = 0
var _markers: Array = []

## M2.5.4.4 interactive PID test controller (steering angle). Pure UI state: the controller itself lives in assembly.controls (a force provider that
## updates it once per fixed step); the scene only selects the mode, edits the configuration and reads telemetry. The configuration survives a
## reset (R); the controller STATE does not.
const PID_PARAMETERS: Array = ["setpoint", "Kp", "Ki", "Kd"]
const PID_STEPS: Array = [0.01, 1.0, 0.5, 0.05]  # rad, 1/s, 1/s^2, -
var pid_parameter: int = 0
var _pid_last_mode: int = 2  # MotorcycleControls.Mode.STEERING_ANGLE: what F3 re-enables
var _pid_saved: Dictionary = {}


func _ready() -> void:
	add_child(renderer)
	add_child(debug_overlay)
	add_child(wireframe)
	add_child(patch_view)
	add_child(grid_floor)
	add_child(_camera)
	var light: DirectionalLight3D = DirectionalLight3D.new()
	light.rotation_degrees = Vector3(-50, -30, 0)
	add_child(light)
	var env: WorldEnvironment = WorldEnvironment.new()
	env.environment = Environment.new()
	env.environment.background_mode = Environment.BG_COLOR
	env.environment.background_color = Color(0.12, 0.13, 0.16)
	env.environment.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.environment.ambient_light_color = Color(0.6, 0.6, 0.65)
	add_child(env)
	var layer: CanvasLayer = CanvasLayer.new()
	var texts: VBoxContainer = VBoxContainer.new()
	texts.position = Vector2(12, 8)
	texts.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_diag_label.visible = false  # diagnostics are hidden at startup (F1)
	texts.add_child(_label)
	texts.add_child(_diag_label)
	layer.add_child(texts)
	add_child(layer)
	add_child(hud)
	_build_scenario()
	_snap_camera()


func _build_scenario() -> void:
	_manual_steps = 0  # a new world: steps executed on the old one are not reported against it
	telemetry.detach()  # the previous world (if any) stops reporting; a running recording continues on the new one below
	renderer.clear()
	for marker in _markers:
		marker.queue_free()
	_markers.clear()
	world = SimWorld.new()  # default SimConfig: gravity (0, -9.81, 0)
	# M2.5.3 Stage D: the wheels carry one distributed contact patch each (illustrative tread sections and patch parameters of the prototype);
	# the tyre surfaces are drawn by the G wireframe, the patches' candidate / active samples by the P view.
	var config = MotorcyclePrototype.config_with_patches()
	if assembly != null and assembly.controls != null:
		_pid_saved = {"mode": assembly.controls.mode, "kp": assembly.controls.pid.kp, "ki": assembly.controls.pid.ki, "kd": assembly.controls.pid.kd, "setpoint": assembly.controls.pid.setpoint}
	assembly = MotorcycleBuilder.build(config, world)
	if assembly == null:
		push_error("motorcycle_test: the assembly could not be built.")
		return
	if not _pid_saved.is_empty() and assembly.controls != null:  # the configuration survives a reset, the controller state does not
		assembly.controls.pid.set_gains(_pid_saved.kp, _pid_saved.ki, _pid_saved.kd)
		assembly.controls.set_pid_setpoint(_pid_saved.setpoint)
		assembly.controls.set_mode(_pid_saved.mode)
	renderer.world = world
	debug_overlay.world = world
	wireframe.setup(assembly)
	patch_view.setup(assembly)
	if recorder.is_recording():
		telemetry.epoch += 1
		telemetry.attach(world, assembly, recorder)
		recorder.record_event("reset", {"epoch": telemetry.epoch})

	renderer.add_box(assembly.chassis, config.chassis.visual_size, Color(0.45, 0.55, 0.75))
	renderer.add_box(assembly.steering, config.steering.visual_size, Color(0.95, 0.55, 0.15))
	renderer.add_box(assembly.swingarm, config.swingarm.visual_size, Color(0.3, 0.75, 0.35))
	renderer.add_box(assembly.fork_slider, config.fork_slider.visual_size, Color(0.25, 0.8, 0.85))
	_add_wheel(assembly.front_wheel, config.front_wheel_radius, config.front_wheel_width, Color(0.85, 0.2, 0.2))
	_add_wheel(assembly.rear_wheel, config.rear_wheel_radius, config.rear_wheel_width, Color(0.9, 0.8, 0.2))

	# The ground is visualised by the persistent GridFloor node (created once in _ready; a visual on the plane y = 0 of the ground body, which
	# stays the only physical ground). Nothing is added to the renderer for it.
	for k in 2:
		var marker: MeshInstance3D = MeshInstance3D.new()
		var sphere: SphereMesh = SphereMesh.new()
		sphere.radius = 0.03
		sphere.height = 0.06
		marker.mesh = sphere
		marker.material_override = StandardMaterial3D.new()
		add_child(marker)
		_markers.append(marker)
	_snap_camera()  # a new world: the camera focus jumps to the new motorcycle (the orbit angles and distance are kept)


## Wheel proxy: a cylinder with its axis along the body-local X axle, a diametral spoke bar and an off-centre valve marker.
func _add_wheel(body, radius: float, width: float, color: Color) -> void:
	var cylinder: CylinderMesh = CylinderMesh.new()
	cylinder.top_radius = radius
	cylinder.bottom_radius = radius
	cylinder.height = width
	renderer.add_mesh(body, cylinder, color, Transform3D(Basis(Vector3.BACK, -PI / 2.0), Vector3.ZERO))
	var spoke: BoxMesh = BoxMesh.new()
	spoke.size = Vector3(width * 1.15, radius * 2.0 * 0.97, 0.035)
	renderer.add_mesh(body, spoke, Color(0.1, 0.1, 0.12))
	var valve: BoxMesh = BoxMesh.new()
	valve.size = Vector3(width * 1.3, 0.05, 0.05)
	renderer.add_mesh(body, valve, Color(1.0, 1.0, 1.0), Transform3D(Basis.IDENTITY, Vector3(0.0, radius * 0.88, 0.0)))


func _process(delta: float) -> void:
	if world == null or assembly == null:
		return
	if recorder.is_failed() and telemetry.world != null:
		telemetry.detach()  # a failed recording no longer observes anything
	var recording: bool = recorder.is_recording()
	var advanced: Variant = null
	if recording:
		telemetry.frame_begin()
	if not paused:
		_apply_keyboard()
		advanced = world.advance(delta)
	if recording:
		telemetry.frame_end(delta, paused, advanced)
	var alpha: float = world.interpolation_alpha() if not paused else 1.0
	renderer.render(alpha)
	_update_camera_follow(delta, alpha)
	# Every fixed step executed since the previous rendered frame: those of advance() (0 when paused) plus the successful manual N steps.
	hud.steps_last_frame = (int(advanced) if advanced != null else 0) + _manual_steps
	_manual_steps = 0
	hud.physics_timestep = world.config.fixed_timestep
	debug_overlay.update_overlay(alpha)
	wireframe.update_wireframe(alpha)
	patch_view.update_patch_view(alpha)
	_update_contact_markers(alpha)
	# Compact help / status label: always visible (essential controls and the recorder status only).
	_label.text = "%s  [W/Up] throttle  [S/Down] brake  [A/Left] steer left  [D/Right] steer right  [Space] pause/resume  [N] step (paused)  [R] reset\n[L] local axes  [C] COM  [J] anchors  [G] collision-box + tyre wireframe: %s  [P] contact-patch samples: %s\n[F9] start recording  [F10] stop recording  -  %s  |  %s\n[F1] diagnostics (HUD panel and telemetry text): %s  [F2] HUD compact/expanded  [Home] reset camera  mouse drag orbit, wheel zoom (camera follows the chassis)" % [
		"PAUSED" if paused else "running", "ON" if wireframe.enabled else "off", "ON" if patch_view.enabled else "off", recorder.status_text(), pid_status_line(),
		"ON" if hud.hud_visible else "off"]
	# Telemetry text: shown and built only while the diagnostics are enabled (F1), compact or expanded (F2) exactly like the HUD panel.
	_diag_label.visible = hud.hud_visible
	if hud.hud_visible:
		_diag_label.text = debug_overlay.build_report()  # compact: the simulation summary
		_diag_label.text += "\n" + pid_report(hud.expanded)
		if hud.expanded:  # expanded (F2): everything else, the same state as the HUD panel
			_diag_label.text += "\n%s\n%s\n%s\n%s\n[P] samples: candidates dim, active bright, tick length = relative normal support; front cyan, rear orange.\nCONTROLS (direct inputs, not an engine or rider): throttle %.2f (rear axle torque up to %.0f N m), brake %.2f (up to %.0f / %.0f N m front / rear, opposing the wheel spin), steering %+.2f (motor, up to %.1f rad/s, %.0f N m, limit +-%.2f rad).\nPhysical model: gravity, free hinges, suspension, tyre contacts on the wheels, box-ground contacts on the four structural bodies. Not a ride, not self-balancing: without a rider it falls over.\nGreen marker = touching (patched wheel: aggregate physical patch contact), orange = separated (patched wheel: no physical contact; the marker is then the finite-width geometric lowest point)." % [
				_joint_report(), _fork_report(), _contact_report(), _box_contact_report(),
				assembly.controls.throttle, assembly.controls.spec.max_drive_torque, assembly.controls.brake,
				assembly.controls.spec.max_front_brake_torque, assembly.controls.spec.max_rear_brake_torque, assembly.controls.steering,
				assembly.controls.spec.max_steering_rate, assembly.controls.spec.max_steering_torque, assembly.controls.spec.steering_limit]


## Translates the keyboard into the control inputs (zero when nothing is pressed). Called once per frame; the control component reads the
## latest inputs at every fixed step.
func _apply_keyboard() -> void:
	if assembly == null or assembly.controls == null:
		return
	var inputs: Vector3 = inputs_from_keys(func(keycode: int) -> bool: return Input.is_key_pressed(keycode))
	assembly.controls.set_inputs(inputs.x, inputs.y, inputs.z)


## Number of active box-ground corner contacts per structural body, for the label.
func _box_contact_report() -> String:
	var text: String = "box-ground corner contacts (active / touching):"
	for body_name in ["chassis", "steering", "fork_slider", "swingarm"]:
		var touching: int = 0
		for contact in assembly.box_contacts.get(body_name, []):
			if contact.contact_active and contact.is_touching():
				touching += 1
		text += "  %s %d / %d" % [body_name, assembly.active_box_contacts(body_name).size(), touching]
	return text


## Pose of a body for rendering (interpolated PUBLISHED state; read-only).
func _pose(body, alpha: float) -> Transform3D:
	return SimBodyState.interpolate_transform(body.previous_state, body.published_state, alpha)


## The patch of wheel `k` (0 front, 1 rear), or null when that wheel has no patch specification (the one-point fallback).
func _patch_of(k: int):
	return assembly.front_tire_patch if k == 0 else assembly.rear_tire_patch


## Diagnostics of wheel `k` from the interpolated PUBLISHED pose (read-only). Two EXPLICIT, mutually exclusive paths per wheel:
##  - patched wheel: the geometric gap and lowest point are TireGeometry.lowest_point of the patch's configured finite-width geometry;
##    `physical_contact` is the patch's AGGREGATE physical state (has_aggregate_contact), never the circular gap or a sample's proximity;
##    the slip is TireModel.slip at the patch's centre_of_pressure() and exists only while that aggregate state is valid (no stale slip);
##  - wheel without a patch: the legacy WheelGroundContact geometry (circular lowest point, gap <= TOUCH_TOLERANCE) and the TireModel.slip
##    call with its default contact point, exactly as before.
## Keys: patched, valid, gap (m, geometric), wheel_point, lateral_offset (m, patched only), physical_contact (patched: aggregate patch
## contact; legacy: gap-based touching), slip (TireModel.slip Dictionary, or {valid = false, reason}).
func _wheel_report(k: int, alpha: float) -> Dictionary:
	var contact = assembly.ground_contacts()[k]
	var pose: Transform3D = _pose(contact.body_b, alpha)
	var pub = contact.body_b.published_state
	var patch = _patch_of(k)
	if patch != null:
		var lowest: Dictionary = TireGeometry.lowest_point(pose.origin, pose.basis.get_rotation_quaternion(), patch.geometry, patch.wheel_radius,
			patch.plane_point, patch.plane_normal)
		var physical: bool = patch.has_aggregate_contact()
		var slip: Dictionary = {"valid": false, "reason": "no aggregate physical contact"}
		var cop: Vector3 = patch.centre_of_pressure()
		if physical and cop.is_finite() and patch.tire != null:
			slip = TireModel.slip(pub.position, pub.orientation, pub.linear_velocity, pub.angular_velocity, patch.wheel_radius,
				patch.tire.rolling_radius, patch.plane_point, patch.plane_normal, patch.tire.low_speed_reference, cop)
		return {"patched": true, "valid": lowest.valid, "gap": lowest.gap, "wheel_point": lowest.wheel_point,
			"lateral_offset": lowest.lateral_offset, "physical_contact": physical, "slip": slip}
	var geometry: Dictionary = WheelGroundContact.compute_geometry(pose.origin, pose.basis.get_rotation_quaternion(), contact.wheel_radius,
		contact.plane_point, contact.plane_normal)
	var legacy_slip: Dictionary = TireModel.slip(pub.position, pub.orientation, pub.linear_velocity, pub.angular_velocity, contact.wheel_radius,
		contact.tire.rolling_radius, contact.plane_point, contact.plane_normal, contact.tire.low_speed_reference)
	return {"patched": false, "valid": geometry.valid, "gap": geometry.gap, "wheel_point": geometry.wheel_point, "lateral_offset": 0.0,
		"physical_contact": geometry.valid and geometry.gap <= WheelGroundContact.TOUCH_TOLERANCE, "slip": legacy_slip}


## One sphere per wheel at its lowest point. Patched wheel: the finite-width geometric lowest point, green only while the patch is in
## AGGREGATE PHYSICAL contact, orange otherwise (geometric proximity alone is not contact). Wheel without a patch: the circular lowest point,
## green while touching (gap < 0.1 mm, including penetration), orange while separated.
func _update_contact_markers(alpha: float) -> void:
	var count: int = assembly.ground_contacts().size()
	for k in count:
		var report: Dictionary = _wheel_report(k, alpha)
		var marker: MeshInstance3D = _markers[k]
		marker.visible = report.valid
		if report.valid:
			marker.position = report.wheel_point
			marker.material_override.albedo_color = Color(0.1, 0.9, 0.2) if report.physical_contact else Color(1.0, 0.55, 0.0)


## Per tyre: signed gap and the contact state (from the published pose), the normal load, the tyre force, the friction utilisation and
## the rolling-resistance moment (last solved step, read-only queries of the solver's results), and the slips evaluated from the PUBLISHED
## state with TireModel.slip (read-only), all through _wheel_report. A patched wheel reports its finite-width GEOMETRIC gap apart from its
## PHYSICAL contact state, and shows slip only while the aggregate contact is valid. Nothing is written.
func _contact_report() -> String:
	var text: String = "tyre contacts (surface mu = %.2f, illustrative tyre parameters):" % (assembly.front_tire_patch.surface_friction if assembly.front_tire_patch != null else assembly.front_wheel_contact.friction)
	var names: Array = ["front", "rear"]
	var contacts: Array = assembly.ground_contacts()
	for k in contacts.size():
		var contact = contacts[k]
		var report: Dictionary = _wheel_report(k, 1.0)
		var gap_text: String = "%+.2f mm" % (report.gap * 1000.0) if report.valid else "n/a (degenerate)"
		if report.patched and report.valid:
			gap_text += " (geometric, at %+.1f mm across the tread)" % (report.lateral_offset * 1000.0)
		var state: String = "TOUCHING" if report.physical_contact else "SEPARATED"
		if report.patched:
			state = "PHYSICAL CONTACT" if report.physical_contact else "NO PHYSICAL CONTACT"
		var slip: Dictionary = report.slip
		var slip_text: String = "slip x %+.3f y %+.3f" % [slip.slip_x, slip.slip_y] if slip.valid else "slip n/a"
		text += "\n  %s: gap %s  %s   normal %.0f N   Fx %+.0f N  Fy %+.0f N  (limits %.0f / %.0f N, utilisation %.2f)   rolling resistance %+.2f N m   %s" % [names[k], gap_text, slip_text,
			contact.normal_load(), contact.longitudinal_force(), contact.lateral_force(), contact.longitudinal_force_limit(), contact.lateral_force_limit(),
			contact.friction_utilization(), contact.rolling_resistance_torque(), state]
	return text


## Relative angular velocity about each hinge axis, from PUBLISHED state only (read-only; no constraint or body is touched).
func _joint_report() -> String:
	var names: Array = ["steering", "swingarm", "front wheel", "rear wheel"]
	var text: String = "relative rate [rad/s]:"
	var joints: Array = assembly.joints()
	for k in 4:
		var j = joints[k]
		var axis: Vector3 = j.body_a.published_state.orientation * j.local_axis_a
		var rate: float = (j.body_b.published_state.angular_velocity - j.body_a.published_state.angular_velocity).dot(axis)
		text += "  %s %.2f" % [names[k], rate]
	return text


## Fork displacement (m, + = extension, - = compression) and axial velocity (m/s) of the spring seats, computed ONLY from the
## published (render-side) body states with the same formula as FrontSuspension (read-only; no body, joint or force is touched).
func _fork_report() -> String:
	var susp = assembly.front_suspension
	var a = assembly.steering.published_state
	var b = assembly.fork_slider.published_state
	var axis: Vector3 = a.orientation * assembly.fork_joint.local_axis_a
	var offset_a: Vector3 = a.orientation * susp.local_attachment_a
	var offset_b: Vector3 = b.orientation * susp.local_attachment_b
	var separation: Vector3 = (b.position + offset_b) - (a.position + offset_a)
	var v_a: Vector3 = a.linear_velocity + a.angular_velocity.cross(offset_a)
	var v_b: Vector3 = b.linear_velocity + b.angular_velocity.cross(offset_b)
	var displacement: float = separation.dot(axis) - susp.reference_separation
	var travel: String = "travel %.3f..%.3f m" % [assembly.fork_joint.lower_limit, assembly.fork_joint.upper_limit]
	return "fork: displacement %+.4f m  axial velocity %+.3f m/s  (%s)" % [displacement, (v_b - v_a).dot(axis), travel]


## Starts a runtime performance recording of the current world (no effect when one is already active or the world is missing). Returns true
## when a recording is active afterwards because of THIS call; a failure is in recorder.last_error and shown in the label.
func start_recording() -> bool:
	if world == null or assembly == null or recorder.is_recording():
		return false
	telemetry.attach(world, assembly, recorder)  # the metadata reads the world's configuration
	var meta: Dictionary = telemetry.session_metadata("res://Scenes/motorcycle_test.tscn", "MotorcyclePrototype.config_with_patches()")
	if not recorder.start(meta):
		telemetry.detach()
		return false
	return true


## Stops the active recording (harmless when none is active): the observer is detached first, then the file is flushed and closed.
func stop_recording() -> bool:
	telemetry.detach()
	return recorder.stop()


## ---- M2.5.4.4 PID test controller: interactive controls and telemetry (UI only; the controller is updated by the world, once per fixed step) ----

func _controls():
	return assembly.controls if assembly != null else null


## F3: switches the PID facility off (DISABLED, motor released) or back on to the last selected mode.
func pid_toggle() -> void:
	var c = _controls()
	if c == null:
		return
	if c.mode == c.Mode.DISABLED:
		c.set_mode(_pid_last_mode)
	else:
		_pid_last_mode = c.mode
		c.set_mode(c.Mode.DISABLED)


## F4: MANUAL <-> STEERING_ANGLE (from DISABLED: MANUAL). Every change clears the PID state; leaving the PID mode releases the steering motor.
func pid_cycle_mode() -> void:
	var c = _controls()
	if c == null:
		return
	var next: int = c.Mode.STEERING_ANGLE if c.mode == c.Mode.MANUAL else c.Mode.MANUAL
	c.set_mode(next)
	_pid_last_mode = next


func pid_select_next_parameter() -> void:
	pid_parameter = (pid_parameter + 1) % PID_PARAMETERS.size()


## = / -: changes the selected parameter by its step. Gains never go below 0; the setpoint stays inside the steering limit (a request outside is refused by the controls).
func pid_adjust(direction: float) -> void:
	var c = _controls()
	if c == null:
		return
	var step: float = PID_STEPS[pid_parameter] * direction
	match pid_parameter:
		0:
			var limit: float = c.spec.steering_limit
			var value: float = c.pid.setpoint + step
			if limit > 0.0:
				value = clampf(value, -limit, limit)
			c.set_pid_setpoint(value)
		1:
			c.set_pid_gains(maxf(c.pid.kp + step, 0.0), c.pid.ki, c.pid.kd)
		2:
			c.set_pid_gains(c.pid.kp, maxf(c.pid.ki + step, 0.0), c.pid.kd)
		3:
			c.set_pid_gains(c.pid.kp, c.pid.ki, maxf(c.pid.kd + step, 0.0))


func pid_reset() -> void:
	var c = _controls()
	if c != null:
		c.reset_pid()


## One short segment of the always-visible help line (kept inside its 4 lines): who has steering authority and the PID keys.
func pid_status_line() -> String:
	var c = _controls()
	if c == null:
		return ""
	match c.mode:
		c.Mode.DISABLED:
			return "PID: DISABLED, steering MANUAL [F3 on, F4 mode]"
		c.Mode.MANUAL:
			return "PID mode: MANUAL (idle), steering MANUAL [F3 off, F4 mode]"
		_:
			return "PID mode: STEERING ANGLE, steering PID-CONTROLLED (A/D ignored) [F3 off, F4 mode, F5 param: %s, =/- edit, F6 reset]" % PID_PARAMETERS[pid_parameter]


## PID block of the diagnostics text (read-only). Compact: mode, setpoint, measurement, output. Expanded: gains, error, integral, terms, limits.
func pid_report(expanded: bool) -> String:
	var c = _controls()
	if c == null:
		return ""
	var p = c.pid
	if not c.is_pid_active():
		return "PID test controller (temporary, not a rider model): %s, steering authority = MANUAL. Setpoint %+.3f rad, Kp %.2f 1/s, Ki %.2f 1/s^2, Kd %.2f (edited with [F5] and [=/-]; takes effect in STEERING ANGLE mode)." % [
			"DISABLED" if c.mode == c.Mode.DISABLED else "MANUAL", p.setpoint, p.kp, p.ki, p.kd]
	var sat: String = "SATURATED at the +rate limit" if p.saturation > 0 else ("SATURATED at the -rate limit" if p.saturation < 0 else "not limited")
	var text: String = "PID test controller (temporary, not a rider model): STEERING ANGLE  setpoint %+.3f rad (%+.1f deg)  measured %+.3f rad  output (motor rate) %+.3f rad/s  [%s]" % [
		p.setpoint, rad_to_deg(p.setpoint), p.measurement, p.output, sat]
	if not p.valid_last:
		text += "  INVALID INPUT (%s): motor released" % p.last_reason
	if expanded:
		text += "\n  Kp %.2f 1/s  Ki %.2f 1/s^2  Kd %.2f  |  error %+.4f rad  integral %+.4f rad s  terms P %+.3f  I %+.3f  D %+.3f rad/s  unsaturated %+.3f  limit +-%.2f rad/s  torque cap %.0f N m  updates %d" % [
			p.kp, p.ki, p.kd, p.error, p.integral, p.p_term, p.i_term, p.d_term, p.unsaturated_output, p.output_max, c.spec.max_steering_torque, p.update_count]
	return text


func _exit_tree() -> void:
	stop_recording()


func _notification(what: int) -> void:
	if what == NOTIFICATION_WM_CLOSE_REQUEST:
		stop_recording()


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and not event.echo:
		match event.keycode:
			KEY_SPACE:
				paused = not paused
				recorder.record_event("pause" if paused else "resume")
			KEY_F9:
				start_recording()
			KEY_F10:
				stop_recording()
			KEY_F1:
				hud.toggle()
				_diag_label.visible = hud.hud_visible  # one state for the HUD panel and the telemetry text
			KEY_F2:
				hud.toggle_expanded()
			OrbitFollowCamera.RESET_KEY:
				_camera.reset_view()
			KEY_F3:
				pid_toggle()
			KEY_F4:
				pid_cycle_mode()
			KEY_F5:
				pid_select_next_parameter()
			KEY_EQUAL, KEY_KP_ADD:
				pid_adjust(1.0)
			KEY_MINUS, KEY_KP_SUBTRACT:
				pid_adjust(-1.0)
			KEY_F6:
				pid_reset()
			KEY_N:
				if paused and world != null and world.step():
					_manual_steps += 1
			KEY_R:
				_build_scenario()
			KEY_L:
				debug_overlay.show_local_axes = not debug_overlay.show_local_axes
			KEY_C:
				debug_overlay.show_com = not debug_overlay.show_com
			KEY_J:
				debug_overlay.show_anchors = not debug_overlay.show_anchors
			KEY_G:
				wireframe.toggle()
			KEY_P:
				patch_view.toggle()
	elif _camera.handle_input(event):
		pass


## Target of the camera: the interpolated PUBLISHED pose of the chassis (read-only; the camera never writes physical state).
func _camera_target(alpha: float) -> Vector3:
	return _pose(assembly.chassis, alpha).origin


func _snap_camera() -> void:
	if assembly != null and assembly.chassis != null:
		_camera.snap_to(_camera_target(1.0))


func _update_camera_follow(delta: float, alpha: float) -> void:
	_camera.update_follow(delta, _camera_target(alpha))
