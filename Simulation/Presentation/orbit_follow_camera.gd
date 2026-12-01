extends Camera3D
## Orbit-follow camera (M2.5.4.3). PRESENTATION ONLY: it reads a world-space target position handed in by the caller (the interpolated published
## pose of a body) and never touches a body, force, constraint or the world; it is not a child of any simulated node, so it inherits no chassis
## rotation or vibration. All smoothing and orbit maths use the render-frame delta, never the physics timestep.
##
## The camera orbits a smoothed focus point at (yaw, pitch, distance). The focus follows the target with an exponential low-pass of time constant
## `follow_time_constant` (frame-rate independent: 1 - exp(-dt / tau)); snap_to() jumps the focus to the target (scene reset, repositioning).
## Convention (unchanged from the scene's former camera): the camera sits at focus + Basis.from_euler(pitch, yaw, 0) * (0, 0, distance), looking at the
## focus, so a NEGATIVE pitch is above the horizon. Pitch is clamped to [MIN_PITCH, MAX_PITCH] (never inverted, never below the horizon so the camera
## cannot drop under the ground grid) and the distance to [MIN_DISTANCE, MAX_DISTANCE].

const DEFAULT_YAW: float = 0.9
const DEFAULT_PITCH: float = -0.2
const DEFAULT_DISTANCE: float = 3.6
const MIN_PITCH: float = -1.45
const MAX_PITCH: float = 0.0
const MIN_DISTANCE: float = 1.0
const MAX_DISTANCE: float = 20.0
const ORBIT_SENSITIVITY: float = 0.005  # rad per pixel of mouse drag
const ZOOM_IN_FACTOR: float = 0.92
const ZOOM_OUT_FACTOR: float = 1.08

## Key that resets the orbit to the default view (a free key: see Documentation/TESTING.md, "Key bindings").
const RESET_KEY: int = KEY_HOME

var yaw: float = DEFAULT_YAW
var pitch: float = DEFAULT_PITCH
var distance: float = DEFAULT_DISTANCE
## Time constant of the focus follow, seconds (0 = rigid follow).
var follow_time_constant: float = 0.12
## The smoothed point the camera looks at (world space).
var focus: Vector3 = Vector3(0.0, 0.6, 0.0)

var _has_focus: bool = false


## Frame update: moves the focus towards `target` (first call or after reset_follow(): jumps to it) and places the camera. `delta` is the render delta.
func update_follow(delta: float, target: Vector3) -> void:
	if not target.is_finite():
		_apply_transform()  # keep the last valid focus; never propagate a non-finite target
		return
	if not _has_focus or follow_time_constant <= 0.0 or not is_finite(delta) or delta < 0.0:
		focus = target
		_has_focus = true
	else:
		focus = focus.lerp(target, 1.0 - exp(-delta / follow_time_constant))
	_apply_transform()


## Jumps the focus to `target` at once (no smoothing); the orbit angles and distance are kept.
func snap_to(target: Vector3) -> void:
	if target.is_finite():
		focus = target
		_has_focus = true
	_apply_transform()


## Restores the default orbit (yaw, pitch, distance); the focus is kept (it keeps following the target).
func reset_view() -> void:
	yaw = DEFAULT_YAW
	pitch = DEFAULT_PITCH
	distance = DEFAULT_DISTANCE
	_apply_transform()


func orbit(delta_yaw: float, delta_pitch: float) -> void:
	yaw = fposmod(yaw + delta_yaw, TAU)
	pitch = clampf(pitch + delta_pitch, MIN_PITCH, MAX_PITCH)
	_apply_transform()


## `factor` < 1 zooms in, > 1 zooms out; the result is clamped.
func zoom(factor: float) -> void:
	distance = clampf(distance * factor, MIN_DISTANCE, MAX_DISTANCE)
	_apply_transform()


## Camera input: left-button drag orbits (horizontal = yaw, vertical = pitch), the wheel zooms, Home resets the orbit. Returns true when the event
## was used. No other key or button is consumed.
func handle_input(event: InputEvent) -> bool:
	if event is InputEventMouseMotion and (event.button_mask & MOUSE_BUTTON_MASK_LEFT) != 0:
		orbit(-event.relative.x * ORBIT_SENSITIVITY, -event.relative.y * ORBIT_SENSITIVITY)
		return true
	if event is InputEventMouseButton and event.pressed:
		if event.button_index == MOUSE_BUTTON_WHEEL_UP:
			zoom(ZOOM_IN_FACTOR)
			return true
		if event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			zoom(ZOOM_OUT_FACTOR)
			return true
	if event is InputEventKey and event.pressed and not event.echo and event.keycode == RESET_KEY:
		reset_view()
		return true
	return false


## World position of the camera for the current focus and orbit (also what _apply_transform() sets).
func orbit_position() -> Vector3:
	return focus + Basis.from_euler(Vector3(pitch, yaw, 0.0)) * Vector3(0.0, 0.0, distance)


func _apply_transform() -> void:
	var rot: Basis = Basis.from_euler(Vector3(pitch, yaw, 0.0))
	transform = Transform3D(rot, focus + rot * Vector3(0.0, 0.0, distance))
