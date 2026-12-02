extends CanvasLayer
## Window-like panel for the TEMPORARY PID test controller (M2.5.4.4): mode selector, setpoint and gain fields, reset button and live readouts.
## Presentation and input only. It owns no simulation state: widgets call the validated API of MotorcycleControls (set_mode, set_pid_setpoint,
## set_pid_gains, reset_pid) and refresh() READS the controller's diagnostics; it never touches a body, a joint or the world. Hidden by default;
## the scene toggles it with F3. The title bar drags the window, the X button closes it. Not a rider model and not the control architecture.

const MODE_NAMES: Array = ["Disabled", "Manual", "Steering angle (PID)"]
const WIDTH: float = 330.0

var panel: PanelContainer = PanelContainer.new()
var mode_option: OptionButton = OptionButton.new()
var setpoint_spin: SpinBox = SpinBox.new()
var kp_spin: SpinBox = SpinBox.new()
var ki_spin: SpinBox = SpinBox.new()
var kd_spin: SpinBox = SpinBox.new()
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
	note.text = "Temporary test facility: not a rider model, does not balance."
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
	# Parameters.
	_add_spin(box, "Setpoint [rad]", setpoint_spin, -0.5, 0.5, 0.01, _on_setpoint_changed)
	_add_spin(box, "Kp [1/s]", kp_spin, 0.0, 1000.0, 0.5, _on_gain_changed)
	_add_spin(box, "Ki [1/s^2]", ki_spin, 0.0, 1000.0, 0.5, _on_gain_changed)
	_add_spin(box, "Kd [-]", kd_spin, 0.0, 100.0, 0.05, _on_gain_changed)
	reset_button.text = "Reset controller state"
	reset_button.focus_mode = Control.FOCUS_NONE
	reset_button.pressed.connect(_on_reset_pressed)
	box.add_child(reset_button)
	box.add_child(HSeparator.new())
	readout_label.add_theme_font_size_override("font_size", 12)
	box.add_child(readout_label)
	panel.position = Vector2(12.0, 118.0)  # below the four help lines
	add_child(panel)


func _add_spin(parent: Control, caption: String, spin: SpinBox, lo: float, hi: float, step: float, handler: Callable) -> void:
	var row: HBoxContainer = HBoxContainer.new()
	var label: Label = Label.new()
	label.text = caption
	label.custom_minimum_size = Vector2(90, 0)
	row.add_child(label)
	spin.min_value = lo
	spin.max_value = hi
	spin.step = step
	spin.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	spin.value_changed.connect(handler)
	row.add_child(spin)
	parent.add_child(row)


## Binds the panel to a controls object (a new one after a scene reset) and mirrors its current configuration into the widgets without
## emitting their signals (so binding changes nothing in the controller).
func bind(p_controls) -> void:
	_ensure_built()
	controls = p_controls
	if controls != null:
		var limit: float = controls.spec.steering_limit
		setpoint_spin.min_value = -limit if limit > 0.0 else -PI
		setpoint_spin.max_value = limit if limit > 0.0 else PI
	sync_widgets()
	refresh()


## Mirrors the controller's configuration into the widgets (no signals).
func sync_widgets() -> void:
	if controls == null:
		return
	mode_option.select(controls.mode)
	setpoint_spin.set_value_no_signal(controls.pid.setpoint)
	kp_spin.set_value_no_signal(controls.pid.kp)
	ki_spin.set_value_no_signal(controls.pid.ki)
	kd_spin.set_value_no_signal(controls.pid.kd)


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
	var pid = controls.pid
	var active: bool = controls.is_pid_active()
	authority_label.text = "Steering is PID-CONTROLLED (keys A/D ignored)" if active else "Steering is MANUAL (keys A/D)"
	authority_label.modulate = Color(1.0, 0.8, 0.3) if active else Color(0.6, 0.9, 0.6)
	if not active:
		readout_label.text = "PID idle. Select \"Steering angle (PID)\" to close the loop."
		return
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


func _on_mode_selected(index: int) -> void:
	if controls != null:
		controls.set_mode(index)
		sync_widgets()
		refresh()


func _on_setpoint_changed(value: float) -> void:
	if controls != null and not controls.set_pid_setpoint(value):
		sync_widgets()  # refused (outside the steering limit): show the real value


func _on_gain_changed(_value: float) -> void:
	if controls != null and not controls.set_pid_gains(kp_spin.value, ki_spin.value, kd_spin.value):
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
