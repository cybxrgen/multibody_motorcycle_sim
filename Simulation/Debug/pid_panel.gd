extends CanvasLayer
## Window-like panel for the TEMPORARY steering test facility (M2.5.4.4): mode selector (Disabled, Manual, Steering angle), SLIDERS for the
## steering-angle PID (setpoint, Kp, Ki, Kd; no number / text fields), reset button and live readouts of the mode, the PID and the hinge motor.
## Presentation and input only. It owns no simulation state: widgets call the validated API of MotorcycleControls (set_mode, set_pid_setpoint,
## set_pid_gains, reset_pid) and refresh() READS the controller's diagnostics; it never touches a body, a joint or the world. Hidden by default;
## the scene toggles it with F3. The title bar drags the window, the X button closes it. Not a rider model and not the control architecture.

## Index = MotorcycleControls.Mode value (DISABLED, MANUAL, STEERING_ANGLE).
const MODE_NAMES: Array = ["Disabled", "Manual", "Steering angle (PID)"]
const WIDTH: float = 330.0

var panel: PanelContainer = PanelContainer.new()
var mode_option: OptionButton = OptionButton.new()
var setpoint_slider: HSlider = HSlider.new()
var kp_slider: HSlider = HSlider.new()
var ki_slider: HSlider = HSlider.new()
var kd_slider: HSlider = HSlider.new()
## Rows (caption + slider + value label) by slider, so a mode can show or hide whole rows.
var _rows: Dictionary = {}
var _value_labels: Dictionary = {}
var _units: Dictionary = {}
var reset_button: Button = Button.new()
var close_button: Button = Button.new()
var authority_label: Label = Label.new()
var readout_label: Label = Label.new()
var title_bar: Label = Label.new()
var controls = null
var _built: bool = false
var _dragging: bool = false


func _init() -> void:
	layer = 5
	visible = false


func _ensure_built() -> void:
	if _built:
		return
	_built = true
	panel.custom_minimum_size = Vector2(WIDTH, 0.0)
	panel.mouse_filter = Control.MOUSE_FILTER_STOP
	var style: StyleBoxFlat = StyleBoxFlat.new()
	style.bg_color = Color(0.09, 0.10, 0.13, 0.92)
	style.border_color = Color(0.35, 0.40, 0.50)
	style.set_border_width_all(1)
	style.set_corner_radius_all(6)
	style.set_content_margin_all(10)
	panel.add_theme_stylebox_override("panel", style)
	var box: VBoxContainer = VBoxContainer.new()
	box.add_theme_constant_override("separation", 6)
	panel.add_child(box)
	# Title bar (drag handle) with the close button.
	var bar: HBoxContainer = HBoxContainer.new()
	title_bar.text = "PID test controller"
	title_bar.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	title_bar.mouse_filter = Control.MOUSE_FILTER_STOP
	title_bar.add_theme_color_override("font_color", Color(0.85, 0.9, 1.0))
	title_bar.gui_input.connect(_on_title_input)
	close_button.text = "x"
	close_button.focus_mode = Control.FOCUS_NONE
	close_button.pressed.connect(close)
	bar.add_child(title_bar)
	bar.add_child(close_button)
	box.add_child(bar)
	var note: Label = Label.new()
	note.text = "Temporary steering test facility: not a rider model, does not balance. Every mode acts only through the steering hinge motor."
	note.add_theme_font_size_override("font_size", 11)
	note.modulate = Color(1, 1, 1, 0.6)
	box.add_child(note)
	box.add_child(HSeparator.new())
	# Mode.
	var mode_row: HBoxContainer = HBoxContainer.new()
	var mode_caption: Label = Label.new()
	mode_caption.text = "Mode"
	mode_caption.custom_minimum_size = Vector2(90, 0)
	mode_row.add_child(mode_caption)
	for name in MODE_NAMES:
		mode_option.add_item(name)
	mode_option.focus_mode = Control.FOCUS_NONE
	mode_option.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mode_option.item_selected.connect(_on_mode_selected)
	mode_row.add_child(mode_option)
	box.add_child(mode_row)
	authority_label.add_theme_font_size_override("font_size", 12)
	box.add_child(authority_label)
	box.add_child(HSeparator.new())
	# Parameters (sliders; which ones are visible depends on the mode, see _update_rows).
	_add_slider(box, "Setpoint [deg]", setpoint_slider, -30.0, 30.0, 0.5, _on_setpoint_changed, "%+.1f")
	_add_slider(box, "Kp", kp_slider, 0.0, 50.0, 0.5, _on_gain_changed, "%.1f")
	_add_slider(box, "Ki", ki_slider, 0.0, 50.0, 0.5, _on_gain_changed, "%.1f")
	_add_slider(box, "Kd", kd_slider, 0.0, 5.0, 0.05, _on_gain_changed, "%.2f")
	reset_button.text = "Reset controller state"
	reset_button.focus_mode = Control.FOCUS_NONE
	reset_button.pressed.connect(_on_reset_pressed)
	box.add_child(reset_button)
	box.add_child(HSeparator.new())
	readout_label.add_theme_font_size_override("font_size", 12)
	box.add_child(readout_label)
	panel.position = Vector2(12.0, 118.0)  # below the four help lines
	add_child(panel)
	_update_rows()


func _add_slider(parent: Control, caption: String, slider: HSlider, lo: float, hi: float, step: float, handler: Callable, format: String) -> void:
	var row: HBoxContainer = HBoxContainer.new()
	var label: Label = Label.new()
	label.text = caption
	label.custom_minimum_size = Vector2(120, 0)
	row.add_child(label)
	slider.min_value = lo
	slider.max_value = hi
	slider.step = step
	slider.focus_mode = Control.FOCUS_NONE
	slider.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	slider.size_flags_vertical = Control.SIZE_SHRINK_CENTER
	slider.custom_minimum_size = Vector2(110, 18)
	slider.value_changed.connect(handler)
	slider.value_changed.connect(_on_any_slider.bind(slider))
	row.add_child(slider)
	var value_label: Label = Label.new()
	value_label.custom_minimum_size = Vector2(48, 0)
	value_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	row.add_child(value_label)
	parent.add_child(row)
	_rows[slider] = row
	_value_labels[slider] = value_label
	_units[slider] = format


func _on_any_slider(value: float, slider: HSlider) -> void:
	_show_value(slider, value)


func _show_value(slider: HSlider, value: float) -> void:
	_value_labels[slider].text = _units[slider] % value


## Shows the PID rows (setpoint, Kp, Ki, Kd) only while the Steering angle mode is selected; Disabled and Manual have no PID parameters.
func _update_rows() -> void:
	var angle: bool = controls != null and controls.mode == controls.Mode.STEERING_ANGLE
	for s in [setpoint_slider, kp_slider, ki_slider, kd_slider]:
		_rows[s].visible = angle
	_keep_on_screen()


## Binds the panel to a controls object (a new one after a scene reset) and mirrors its current configuration into the widgets without
## emitting their signals (so binding changes nothing in the controller).
func bind(p_controls) -> void:
	_ensure_built()
	controls = p_controls
	if controls != null:
		# Slider snapping is relative to min_value, so the limits are rounded DOWN onto the step grid (symmetric): 0 stays reachable and the slider
		# never offers a value beyond the steering limit.
		var limit: float = rad_to_deg(controls.spec.steering_limit)
		var bound: float = floorf(limit / setpoint_slider.step) * setpoint_slider.step if limit > 0.0 else 180.0
		setpoint_slider.min_value = -bound
		setpoint_slider.max_value = bound
	sync_widgets()
	refresh()


## Mirrors the controller's configuration into the widgets (no signals). Values are the controller's real ones (a value outside a slider range
## is shown by the label, the slider handle then sits at its end).
func sync_widgets() -> void:
	if controls == null:
		return
	mode_option.select(controls.mode)
	_update_rows()
	_set_slider(setpoint_slider, rad_to_deg(controls.pid.setpoint))
	_set_slider(kp_slider, controls.pid.kp)
	_set_slider(ki_slider, controls.pid.ki)
	_set_slider(kd_slider, controls.pid.kd)


func _set_slider(slider: HSlider, value: float) -> void:
	slider.set_value_no_signal(value)
	_show_value(slider, value)


func toggle() -> void:
	_ensure_built()
	visible = not visible
	if visible:
		sync_widgets()
		refresh()
		_keep_on_screen()


## Moves the window back inside the viewport (only when it is in a running tree).
func _keep_on_screen() -> void:
	if not is_inside_tree():
		return
	var area: Vector2 = get_viewport().get_visible_rect().size
	var size: Vector2 = panel.get_combined_minimum_size()
	panel.position = Vector2(clampf(panel.position.x, 0.0, maxf(area.x - size.x, 0.0)), clampf(panel.position.y, 0.0, maxf(area.y - size.y, 0.0)))


func close() -> void:
	visible = false


func is_open() -> bool:
	return visible


## Read-only update of the labels from the controller's diagnostics. Called by the scene once per rendered frame while the panel is open.
func refresh() -> void:
	if controls == null or not _built:
		return
	var m: int = controls.mode
	if m == controls.Mode.STEERING_ANGLE:
		authority_label.text = "Steering is PID-CONTROLLED (keys A/D ignored)"
		authority_label.modulate = Color(1.0, 0.8, 0.3)
	elif m == controls.Mode.MANUAL:
		authority_label.text = "Steering is MANUAL (keys A/D drive the hinge motor)"
		authority_label.modulate = Color(0.6, 0.9, 0.6)
	else:
		authority_label.text = "Steering is DISABLED (no steering command, keys A/D ignored)"
		authority_label.modulate = Color(0.75, 0.75, 0.75)
	var motor: String = _motor_text()
	if m == controls.Mode.DISABLED:
		readout_label.text = "Facility disabled: the PID is off and the steering motor is released.\n%s" % motor
		return
	if m == controls.Mode.MANUAL:
		readout_label.text = "Manual steering input %+.2f (A/D)\nThe PID is idle; select Steering angle to close the loop.\n%s" % [controls.steering, motor]
		return
	var pid = controls.pid
	var limit_text: String = "not limited"
	if pid.saturation > 0:
		limit_text = "LIMITED at +%.2f rad/s" % pid.output_max
	elif pid.saturation < 0:
		limit_text = "LIMITED at %.2f rad/s" % pid.output_min
	var text: String = "Setpoint  %+.3f rad (%+.1f deg)\nMeasured  %+.3f rad (%+.1f deg)\nError     %+.4f rad\nIntegral  %+.4f rad s\nOutput    %+.3f rad/s (motor rate)  %s\nTerms     P %+.3f  I %+.3f  D %+.3f rad/s\nTorque cap %.0f N m   updates %d\n%s" % [
		pid.setpoint, rad_to_deg(pid.setpoint), pid.measurement, rad_to_deg(pid.measurement), pid.error, pid.integral, pid.output, limit_text,
		pid.p_term, pid.i_term, pid.d_term, controls.spec.max_steering_torque, pid.update_count, motor]
	if not pid.valid_last:
		text += "\nINVALID INPUT: %s (motor released)" % pid.last_reason
	readout_label.text = text


## State of the steering hinge motor (the only steering actuator), read from the joint.
func _motor_text() -> String:
	var j = controls.steering_joint
	if not j.motor_enabled:
		return "Hinge motor: RELEASED (free hinge)"
	return "Hinge motor: ENABLED, target %+.3f rad/s, cap %.0f N m" % [j.motor_target_speed, j.motor_max_torque]


func _on_mode_selected(index: int) -> void:
	if controls != null:
		controls.set_mode(index)
		sync_widgets()
		refresh()


func _on_setpoint_changed(value_deg: float) -> void:
	if controls != null and not controls.set_pid_setpoint(deg_to_rad(value_deg)):
		sync_widgets()  # refused (outside the steering limit): show the real value


func _on_gain_changed(_value: float) -> void:
	if controls != null and not controls.set_pid_gains(kp_slider.value, ki_slider.value, kd_slider.value):
		sync_widgets()


func _on_reset_pressed() -> void:
	if controls != null:
		controls.reset_pid()
		refresh()


func _on_title_input(event: InputEvent) -> void:
	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_LEFT:
		_dragging = event.pressed
	elif event is InputEventMouseMotion and _dragging:
		panel.position += event.relative
