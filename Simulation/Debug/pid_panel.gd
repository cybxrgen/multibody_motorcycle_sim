extends CanvasLayer
## Window-like panel for the TEMPORARY PID test controller (M2.5.4.4 / M2.5.4.5): mode selector (Disabled, Steering angle, Target lean), SLIDERS for the
## parameters of the selected mode (no number / text fields), reset button and live readouts.
## Presentation and input only. It owns no simulation state: widgets call the validated API of MotorcycleControls (set_mode, set_pid_setpoint,
## set_pid_gains, set_lean_*, reset_pid) and refresh() READS the controller's diagnostics; it never touches a body, a joint or the world. Hidden by default;
## the scene toggles it with F3. The title bar drags the window, the X button closes it. Not a rider model and not the control architecture.

const MODE_NAMES: Array = ["Disabled", "Steering angle (PID)", "Target lean (PID)"]
const WIDTH: float = 330.0

var panel: PanelContainer = PanelContainer.new()
var mode_option: OptionButton = OptionButton.new()
var setpoint_slider: HSlider = HSlider.new()
var kp_slider: HSlider = HSlider.new()
var ki_slider: HSlider = HSlider.new()
var kd_slider: HSlider = HSlider.new()
var lean_max_slider: HSlider = HSlider.new()
var lean_rate_slider: HSlider = HSlider.new()
var torque_slider: HSlider = HSlider.new()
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
	note.text = "Temporary test facility: not a rider model, does not balance (lean mode only steers)."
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
	_add_slider(box, "Max lean [deg]", lean_max_slider, 5.0, 60.0, 1.0, _on_lean_max_changed, "%.0f")
	_add_slider(box, "Lean rate [deg/s]", lean_rate_slider, 5.0, 180.0, 1.0, _on_lean_rate_changed, "%.0f")
	_add_slider(box, "Kp", kp_slider, 0.0, 50.0, 0.5, _on_gain_changed, "%.1f")
	_add_slider(box, "Ki", ki_slider, 0.0, 50.0, 0.5, _on_gain_changed, "%.1f")
	_add_slider(box, "Kd", kd_slider, 0.0, 5.0, 0.05, _on_gain_changed, "%.2f")
	_add_slider(box, "Torque limit [N m]", torque_slider, 1.0, 40.0, 0.5, _on_torque_limit_changed, "%.1f")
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


## Shows only the rows that belong to the selected mode and sets the slider ranges of the gains for that mode.
func _update_rows() -> void:
	var m: int = controls.mode if controls != null else 0
	var angle: bool = m == 1  # STEERING_ANGLE
	var lean: bool = m == 2  # TARGET_LEAN
	for s in [setpoint_slider]:
		_rows[s].visible = angle
	for s in [lean_max_slider, lean_rate_slider, torque_slider]:
		_rows[s].visible = lean
	for s in [kp_slider, ki_slider, kd_slider]:
		_rows[s].visible = angle or lean
	# Changing a range clamps the value and would EMIT value_changed (rewriting the other mode's gains): block the signals here.
	for g in [kp_slider, ki_slider, kd_slider, torque_slider]:
		g.set_block_signals(true)
	if lean:  # torque gains: N m / rad, N m / (rad s), N m s / rad
		kp_slider.max_value = 400.0
		ki_slider.max_value = 200.0
		kd_slider.max_value = 60.0
		kp_slider.step = 1.0
		ki_slider.step = 1.0
		kd_slider.step = 0.5
		if controls != null:
			torque_slider.max_value = controls.spec.max_steering_torque
	else:  # rate gains: 1/s, 1/s^2, dimensionless
		kp_slider.max_value = 50.0
		ki_slider.max_value = 50.0
		kd_slider.max_value = 5.0
		kp_slider.step = 0.5
		ki_slider.step = 0.5
		kd_slider.step = 0.05
	for g in [kp_slider, ki_slider, kd_slider, torque_slider]:
		g.set_block_signals(false)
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
	var p = controls.active_pid()
	_set_slider(setpoint_slider, rad_to_deg(controls.pid.setpoint))
	_set_slider(kp_slider, p.kp)
	_set_slider(ki_slider, p.ki)
	_set_slider(kd_slider, p.kd)
	_set_slider(lean_max_slider, rad_to_deg(controls.lean_max_angle))
	_set_slider(lean_rate_slider, rad_to_deg(controls.lean_rate))
	_set_slider(torque_slider, controls.lean_torque_limit)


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
	var active: bool = controls.is_pid_active()
	var lean: bool = controls.is_lean_active()
	if lean:
		authority_label.text = "Steering is PID TORQUE on the hinge: A/D set the TARGET LEAN (countersteering)"
	elif active:
		authority_label.text = "Steering is PID-CONTROLLED (keys A/D ignored)"
	else:
		authority_label.text = "Steering is MANUAL (keys A/D)"
	authority_label.modulate = Color(1.0, 0.8, 0.3) if active else Color(0.6, 0.9, 0.6)
	if not active:
		readout_label.text = "PID disabled. Select a PID mode to close the loop."
		return
	if lean:
		_refresh_lean()
		return
	var pid = controls.pid
	var limit_text: String = "not limited"
	if pid.saturation > 0:
		limit_text = "LIMITED at +%.2f rad/s" % pid.output_max
	elif pid.saturation < 0:
		limit_text = "LIMITED at %.2f rad/s" % pid.output_min
	var text: String = "Setpoint  %+.3f rad (%+.1f deg)\nMeasured  %+.3f rad (%+.1f deg)\nError     %+.4f rad\nIntegral  %+.4f rad s\nOutput    %+.3f rad/s (motor rate)  %s\nTerms     P %+.3f  I %+.3f  D %+.3f rad/s\nTorque cap %.0f N m   updates %d" % [
		pid.setpoint, rad_to_deg(pid.setpoint), pid.measurement, rad_to_deg(pid.measurement), pid.error, pid.integral, pid.output, limit_text,
		pid.p_term, pid.i_term, pid.d_term, controls.spec.max_steering_torque, pid.update_count]
	if not pid.valid_last:
		text += "\nINVALID INPUT: %s (motor released)" % pid.last_reason
	readout_label.text = text


func _refresh_lean() -> void:
	var pid = controls.lean_pid
	var limit_text: String = "not limited"
	if pid.saturation > 0:
		limit_text = "LIMITED at +%.1f N m" % pid.output_max
	elif pid.saturation < 0:
		limit_text = "LIMITED at %.1f N m" % pid.output_min
	var text: String = "Target lean %+.1f deg (+ = left)\nLean        %+.1f deg\nError       %+.2f deg\nPID output  %+.2f N m  %s\nHinge torque %+.2f N m (steer left +)  steering %+.1f deg\nTerms       P %+.2f  I %+.2f  D %+.2f N m   updates %d" % [
		rad_to_deg(controls.lean_target), rad_to_deg(controls.lean_measured), rad_to_deg(pid.error), pid.output, limit_text,
		controls.last_steering_torque, rad_to_deg(controls.steering_joint.angle()), pid.p_term, pid.i_term, pid.d_term, pid.update_count]
	if not pid.valid_last:
		text += "\nINVALID INPUT: %s (no torque applied)" % pid.last_reason
	readout_label.text = text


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


func _on_lean_max_changed(value_deg: float) -> void:
	if controls != null and not controls.set_lean_max_angle(deg_to_rad(value_deg)):
		sync_widgets()


func _on_lean_rate_changed(value_deg: float) -> void:
	if controls != null and not controls.set_lean_rate(deg_to_rad(value_deg)):
		sync_widgets()


func _on_torque_limit_changed(value: float) -> void:
	if controls != null and not controls.set_lean_torque_limit(value):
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
