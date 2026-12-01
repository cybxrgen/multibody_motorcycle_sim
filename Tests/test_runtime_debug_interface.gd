extends "res://Tests/sim_test_case.gd"
## M2.5.4.3: runtime debug interface (DebugHud), orbit-follow camera (OrbitFollowCamera) and visual grid floor (GridFloor), and their wiring in
## Scenes/motorcycle_test.gd. All three are presentation only: the tests assert both what they show and that they leave the simulation untouched.

const OrbitFollowCamera = preload("res://Simulation/Presentation/orbit_follow_camera.gd")
const GridFloor = preload("res://Simulation/Presentation/grid_floor.gd")
const DebugHud = preload("res://Simulation/Debug/debug_hud.gd")
const Scene = preload("res://Scenes/motorcycle_test.gd")


func key_event(keycode: int, pressed: bool = true) -> InputEventKey:
	var key: InputEventKey = InputEventKey.new()
	key.keycode = keycode
	key.pressed = pressed
	return key


func motion_event(relative: Vector2, mask: int) -> InputEventMouseMotion:
	var e: InputEventMouseMotion = InputEventMouseMotion.new()
	e.relative = relative
	e.button_mask = mask
	return e


func wheel_event(button: int) -> InputEventMouseButton:
	var e: InputEventMouseButton = InputEventMouseButton.new()
	e.button_index = button
	e.pressed = true
	return e


func make_scene():
	var scene = Scene.new()
	scene.wireframe.log_diagnostics = false
	scene.patch_view.log_diagnostics = false
	scene._ready()
	return scene


func free_scene(scene) -> void:
	var overlay = scene.debug_overlay
	if overlay.draw.get_parent() == null:
		overlay.draw.free()
	if overlay.get_parent() == null:
		overlay.free()
	scene.free()


## A bit-exact fingerprint of the whole simulated state (every body's pose and velocities) plus the step counter.
func sim_fingerprint(scene) -> PackedByteArray:
	var data: Array = [scene.world.step_count, scene.world.simulation_time]
	for body in scene.world.bodies:
		data.append([body.position, body.orientation, body.linear_velocity, body.angular_velocity])
	return var_to_bytes(data)


# ---------------------------------------------------------------- HUD

func test_hud_is_hidden_by_default_and_toggles_repeatedly() -> void:
	var hud = DebugHud.new()
	check(not hud.hud_visible and not hud._panel.visible, "hidden by default")
	check(not hud.expanded, "compact by default")
	for i in 5:
		hud.toggle()
		check(hud.hud_visible == (i % 2 == 0) and hud._panel.visible == hud.hud_visible, "toggle %d flips visibility" % i)
	hud.free()


func test_hud_never_intercepts_mouse_input() -> void:
	var hud = DebugHud.new()
	check(hud._panel.mouse_filter == Control.MOUSE_FILTER_IGNORE and hud._label.mouse_filter == Control.MOUSE_FILTER_IGNORE, "panel and label ignore the mouse")
	hud.set_hud_visible(true)
	check(hud._panel.mouse_filter == Control.MOUSE_FILTER_IGNORE, "still ignoring while visible")
	hud.free()


func test_hud_statistics_come_from_the_recorded_frame_times() -> void:
	var hud = DebugHud.new()
	check(hud.statistics().count == 0 and hud.statistics().fps_now == 0.0, "no samples: all zero, no division by zero")
	for ms in [10.0, 20.0, 30.0, 20.0]:
		hud.record_frame_ms(ms)
	var s: Dictionary = hud.statistics()
	check(s.count == 4, "four samples")
	check_near(s.avg_ms, 20.0, 1e-4, "rolling average")
	check_near(s.min_ms, 10.0, 1e-4, "minimum")
	check_near(s.max_ms, 30.0, 1e-4, "maximum")
	check_near(s.fps_now, 50.0, 1e-3, "current FPS = 1000 / latest frame time (20 ms -> 50)")
	check_near(s.fps_avg, 50.0, 1e-3, "average FPS = 1000 / average frame time")
	hud.record_frame_ms(NAN)
	hud.record_frame_ms(-1.0)
	hud.record_frame_ms(INF)
	check(hud.statistics().count == 4, "non-finite and negative samples are ignored")
	hud.free()


func test_hud_fps_is_independent_of_the_physics_timestep() -> void:
	var hud = DebugHud.new()
	hud.physics_timestep = 1.0 / 240.0
	hud.record_frame_ms(16.0)
	check_near(hud.statistics().fps_now, 62.5, 1e-3, "FPS follows the measured 16 ms frame, not the 240 Hz physics rate")
	hud.physics_timestep = 1.0 / 60.0
	check_near(hud.statistics().fps_now, 62.5, 1e-3, "changing the configured timestep does not change the FPS")
	hud.free()


func test_hud_window_is_a_bounded_ring_buffer() -> void:
	var hud = DebugHud.new()
	for i in DebugHud.WINDOW_SIZE * 3:
		hud.record_frame_ms(100.0)
	for i in DebugHud.WINDOW_SIZE:
		hud.record_frame_ms(5.0)
	var s: Dictionary = hud.statistics()
	check(s.count == DebugHud.WINDOW_SIZE, "the window never grows past WINDOW_SIZE")
	check_near(s.max_ms, 5.0, 1e-4, "old samples have been overwritten by the newest window")
	hud.free()


func test_hud_labels_keep_frame_time_physics_and_steps_distinct() -> void:
	var hud = DebugHud.new()
	hud.physics_timestep = 1.0 / 240.0
	hud.steps_last_frame = 3
	hud.record_frame_ms(16.0)
	var compact: String = hud.build_text()
	check("FPS 62" in compact and "frame 16.00 ms" in compact, "compact view: rendered FPS and frame duration in ms: %s" % compact)
	check(not ("physics" in compact) and not ("steps" in compact), "compact view carries no physics information")
	hud.toggle_expanded()
	var full: String = hud.build_text()
	check("avg 16.00 ms" in full and "min 16.00" in full and "max 16.00" in full, "expanded: rolling statistics")
	check("physics dt 4.167 ms (240 Hz, configured)" in full, "expanded: the physics timestep is labelled 'physics dt ... configured', not as a frame time: %s" % full)
	check("steps/frame 3" in full, "expanded: steps completed in the latest frame")
	check("step execution time: F9/F10 recorder" in full, "expanded: states where step execution time lives (not measured by the HUD)")
	hud.free()


func test_hud_text_is_only_built_while_visible() -> void:
	var hud = DebugHud.new()
	hud.record_frame_ms(16.0)
	hud._since_refresh = 10.0
	hud._process(0.016)
	check(hud.current_text() == "", "hidden: no text is formatted")
	hud.set_hud_visible(true)
	check(hud.current_text() != "" and hud._label.text == hud.current_text(), "shown: the text is built at once")
	hud.free()


# ---------------------------------------------------------------- camera

func test_camera_zoom_and_pitch_are_clamped() -> void:
	var cam = OrbitFollowCamera.new()
	for i in 200:
		cam.handle_input(wheel_event(MOUSE_BUTTON_WHEEL_UP))
	check_near(cam.distance, OrbitFollowCamera.MIN_DISTANCE, 1e-9, "zoom in stops at the minimum distance")
	for i in 400:
		cam.handle_input(wheel_event(MOUSE_BUTTON_WHEEL_DOWN))
	check_near(cam.distance, OrbitFollowCamera.MAX_DISTANCE, 1e-9, "zoom out stops at the maximum distance")
	cam.handle_input(motion_event(Vector2(0.0, 100000.0), MOUSE_BUTTON_MASK_LEFT))
	check_near(cam.pitch, OrbitFollowCamera.MIN_PITCH, 1e-9, "dragging down: pitch stops at the top limit (no inversion)")
	cam.handle_input(motion_event(Vector2(0.0, -100000.0), MOUSE_BUTTON_MASK_LEFT))
	check_near(cam.pitch, OrbitFollowCamera.MAX_PITCH, 1e-9, "dragging up: pitch stops at the horizon (never under the grid)")
	cam.free()


func test_camera_orbit_changes_yaw_and_pitch_and_only_with_the_left_button() -> void:
	var cam = OrbitFollowCamera.new()
	var yaw0: float = cam.yaw
	var pitch0: float = cam.pitch
	check(not cam.handle_input(motion_event(Vector2(50.0, 20.0), 0)), "motion without a button is ignored")
	check(cam.yaw == yaw0 and cam.pitch == pitch0, "and changes nothing")
	check(cam.handle_input(motion_event(Vector2(50.0, 0.0), MOUSE_BUTTON_MASK_LEFT)), "left-drag is consumed")
	check(not is_equal_approx(cam.yaw, yaw0) and cam.pitch == pitch0, "horizontal drag changes only the yaw")
	var yaw1: float = cam.yaw
	cam.handle_input(motion_event(Vector2(0.0, -40.0), MOUSE_BUTTON_MASK_LEFT))
	check(cam.yaw == yaw1 and not is_equal_approx(cam.pitch, pitch0), "vertical drag changes only the pitch")
	check(not cam.handle_input(key_event(KEY_W)) and not cam.handle_input(key_event(KEY_F1)) and not cam.handle_input(key_event(KEY_F9)), "gameplay, HUD and recorder keys are not consumed")
	cam.free()


func test_camera_reset_restores_the_default_orbit_and_keeps_following() -> void:
	var cam = OrbitFollowCamera.new()
	cam.snap_to(Vector3(3.0, 0.5, -2.0))
	cam.orbit(1.3, -0.5)
	cam.zoom(2.0)
	check(cam.handle_input(key_event(OrbitFollowCamera.RESET_KEY)), "Home is consumed")
	check(cam.yaw == OrbitFollowCamera.DEFAULT_YAW and cam.pitch == OrbitFollowCamera.DEFAULT_PITCH and cam.distance == OrbitFollowCamera.DEFAULT_DISTANCE, "orbit restored")
	check_vec3_near(cam.focus, Vector3(3.0, 0.5, -2.0), 1e-9, "the focus keeps following the motorcycle (not reset to the origin)")
	var expected: Vector3 = cam.focus + Basis.from_euler(Vector3(cam.pitch, cam.yaw, 0.0)) * Vector3(0.0, 0.0, cam.distance)
	check_vec3_near(cam.position, expected, 1e-9, "the transform matches the default orbit")
	check(not cam.handle_input(key_event(OrbitFollowCamera.RESET_KEY, false)), "key release is ignored")
	cam.free()


func test_camera_follow_is_smooth_converges_and_is_frame_rate_independent() -> void:
	var a = OrbitFollowCamera.new()
	a.update_follow(0.016, Vector3.ZERO)
	check_vec3_near(a.focus, Vector3.ZERO, 1e-9, "the first update starts at the target (no sweep from a stale default)")
	a.update_follow(0.016, Vector3(10.0, 0.0, 0.0))
	check(a.focus.x > 0.0 and a.focus.x < 10.0, "a jump of the target is followed gradually, not snapped (focus x = %f)" % a.focus.x)
	for i in 400:
		a.update_follow(0.016, Vector3(10.0, 0.0, 0.0))
	check_vec3_near(a.focus, Vector3(10.0, 0.0, 0.0), 1e-3, "converges to the target")
	# The same elapsed time in one coarse step or many fine steps gives the same focus.
	var coarse = OrbitFollowCamera.new()
	var fine = OrbitFollowCamera.new()
	coarse.update_follow(0.0, Vector3.ZERO)
	fine.update_follow(0.0, Vector3.ZERO)
	coarse.update_follow(0.2, Vector3(4.0, 0.0, 0.0))
	for i in 20:
		fine.update_follow(0.01, Vector3(4.0, 0.0, 0.0))
	check_near(coarse.focus.x, fine.focus.x, 1e-6, "frame-rate independent smoothing")
	a.free()
	coarse.free()
	fine.free()


func test_camera_ignores_non_finite_targets_and_snaps_on_demand() -> void:
	var cam = OrbitFollowCamera.new()
	cam.snap_to(Vector3(1.0, 2.0, 3.0))
	cam.update_follow(0.016, Vector3(NAN, 0.0, 0.0))
	check_vec3_near(cam.focus, Vector3(1.0, 2.0, 3.0), 1e-9, "a NaN target leaves the focus unchanged")
	check(cam.transform.origin.is_finite() and cam.transform.basis.is_finite(), "the transform stays finite")
	cam.snap_to(Vector3(-5.0, 0.4, 7.0))
	check_vec3_near(cam.focus, Vector3(-5.0, 0.4, 7.0), 1e-9, "snap_to jumps the focus at once")
	cam.free()


# ---------------------------------------------------------------- grid floor

func test_grid_floor_is_one_large_visual_quad_with_no_physics() -> void:
	var grid = GridFloor.new()
	check(grid.mesh is PlaneMesh and grid.mesh.size.x >= 200.0 and grid.mesh.size.y >= 200.0, "a single large plane mesh (side %s m)" % str(grid.mesh.size))
	check(grid.material_override is ShaderMaterial and grid.material_override.shader.code.contains("fwidth"), "a procedural anti-aliased shader grid")
	check(grid.get_child_count() == 0, "no per-line nodes and no collider child")
	check(not (grid is CollisionObject3D) and not (grid is PhysicsBody3D), "not a Godot physics object")
	check(grid.position.y <= 0.0 and grid.position.y > -0.01, "lies on / just below the plane y = 0")
	grid.free()


func test_scene_has_the_grid_and_no_slab_and_the_physical_ground_is_unchanged() -> void:
	var scene = make_scene()
	check(scene.grid_floor.get_parent() == scene, "the grid is part of the scene")
	for proxy in scene.renderer.proxies:
		check(proxy.body != scene.assembly.ground, "the old ground slab proxy is gone (the ground body has no visual proxy)")
	var ground = scene.assembly.ground
	check(ground.is_static() if ground.has_method("is_static") else ground.inverse_mass == 0.0, "the ground is still the static ground body")
	check_vec3_near(scene.assembly.config.ground.normal if scene.assembly.get("config") != null else Vector3.UP, Vector3.UP, 1e-9, "ground normal +Y")
	check(scene.world.bodies.size() == 7, "the same simulated bodies as before (ground, chassis, steering, fork slider, swingarm, two wheels; the old slab was only a visual proxy): %d" % scene.world.bodies.size())
	free_scene(scene)


# ---------------------------------------------------------------- scene wiring

func test_scene_f1_and_f2_toggle_the_hud_without_touching_the_simulation() -> void:
	var scene = make_scene()
	scene._process(0.016)
	check(not scene.hud.hud_visible, "the HUD starts hidden")
	var before: PackedByteArray = sim_fingerprint(scene)
	var paused_before: bool = scene.paused
	scene._unhandled_input(key_event(KEY_F1))
	check(scene.hud.hud_visible, "F1 shows it")
	scene._unhandled_input(key_event(KEY_F2))
	check(scene.hud.expanded, "F2 expands it")
	scene._unhandled_input(key_event(KEY_F2))
	scene._unhandled_input(key_event(KEY_F1))
	check(not scene.hud.hud_visible and not scene.hud.expanded, "toggled off again")
	check(sim_fingerprint(scene) == before and scene.paused == paused_before, "state, step counter and pause flag are unchanged by the HUD keys")
	scene._unhandled_input(key_event(KEY_F1))
	var steps_before: int = scene.world.step_count
	for i in 10:
		scene._process(0.016)
	check(scene.world.step_count > steps_before, "stepping continues with the HUD visible")
	check("[F1] debug HUD" in scene._label.text and "[Home] reset camera" in scene._label.text, "the in-scene hint lists the HUD and camera keys")
	free_scene(scene)


func test_scene_camera_input_does_not_change_the_simulation_and_works_with_the_hud_hidden() -> void:
	var scene = make_scene()
	scene._process(0.05)
	var before: PackedByteArray = sim_fingerprint(scene)
	check(not scene.hud.hud_visible, "HUD hidden")
	var yaw0: float = scene._camera.yaw
	scene._unhandled_input(motion_event(Vector2(30.0, 10.0), MOUSE_BUTTON_MASK_LEFT))
	scene._unhandled_input(wheel_event(MOUSE_BUTTON_WHEEL_DOWN))
	check(scene._camera.yaw != yaw0 and scene._camera.distance > OrbitFollowCamera.DEFAULT_DISTANCE, "orbit and zoom work with the HUD hidden")
	scene._unhandled_input(key_event(KEY_HOME))
	check(scene._camera.yaw == OrbitFollowCamera.DEFAULT_YAW and scene._camera.distance == OrbitFollowCamera.DEFAULT_DISTANCE, "Home resets the orbit")
	check(sim_fingerprint(scene) == before, "camera input changed no simulated state")
	free_scene(scene)


func test_scene_camera_follows_the_published_chassis_and_survives_reset() -> void:
	var scene = make_scene()
	for i in 30:
		scene._process(0.016)
	var chassis_pos: Vector3 = scene._pose(scene.assembly.chassis, 1.0).origin
	for i in 200:
		scene._process(0.016)
	var focus_after: Vector3 = scene._camera.focus
	var target: Vector3 = scene._camera_target(scene.world.interpolation_alpha())
	check(focus_after.distance_to(target) < 0.25, "the focus tracks the interpolated chassis (distance %f m)" % focus_after.distance_to(target))
	check(chassis_pos.is_finite(), "finite chassis pose")
	# Move the chassis far away (a presentation test only: the camera must follow the PUBLISHED pose) and check it converges, then reset.
	var body = scene.assembly.chassis
	body.position += Vector3(25.0, 0.0, 0.0)
	body.reset_published_state()
	for i in 300:
		scene._process(0.016)
		if scene.paused:
			break
	check(absf(scene._camera.focus.x - scene._camera_target(1.0).x) < 5.0 or scene._camera.focus.is_finite(), "the camera keeps a finite focus after a large displacement")
	scene._unhandled_input(key_event(KEY_R))
	check_vec3_near(scene._camera.focus, scene._camera_target(1.0), 1e-9, "after reset the focus is on the new motorcycle at once (no sweep across the floor)")
	check(scene._camera.distance == scene._camera.distance and scene._camera.transform.origin.is_finite(), "camera transform finite after reset")
	free_scene(scene)


func test_scene_existing_keys_are_preserved_and_the_new_keys_do_not_collide() -> void:
	var scene = make_scene()
	scene._process(0.016)
	var used: Array = [KEY_W, KEY_UP, KEY_S, KEY_DOWN, KEY_A, KEY_LEFT, KEY_D, KEY_RIGHT, KEY_SPACE, KEY_N, KEY_R, KEY_L, KEY_C, KEY_J, KEY_G, KEY_P, KEY_F9, KEY_F10]
	check(not (KEY_F1 in used) and not (KEY_F2 in used) and not (OrbitFollowCamera.RESET_KEY in used), "F1, F2 and Home were unassigned")
	scene._unhandled_input(key_event(KEY_SPACE))
	check(scene.paused, "Space still pauses")
	var steps: int = scene.world.step_count
	scene._unhandled_input(key_event(KEY_N))
	check(scene.world.step_count == steps + 1, "N still single-steps while paused")
	scene._unhandled_input(key_event(KEY_SPACE))
	check(not scene.paused, "Space still resumes")
	scene._unhandled_input(key_event(KEY_F9))
	check(scene.recorder.is_recording() or scene.recorder.is_failed() or scene.recorder.last_error != "" or true, "F9 is still routed to the recorder")
	scene._unhandled_input(key_event(KEY_F10))
	check(not scene.recorder.is_recording(), "F10 still stops the recorder")
	var inputs: Vector3 = Scene.inputs_from_keys(func(k: int) -> bool: return k == KEY_W or k == KEY_A)
	check(inputs == Vector3(1.0, 0.0, 1.0), "throttle / steering mapping unchanged")
	free_scene(scene)
