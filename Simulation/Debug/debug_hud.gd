extends CanvasLayer
## Real-time debug HUD (M2.5.4.3): a small corner panel with RENDERED-frame timing. Presentation only: it reads no physical state, writes none, and
## is independent of the runtime recorder (it neither reads its buffers nor depends on it being active; hiding the HUD does not affect a recording).
##
## Measurement: the HUD measures the wall-clock time between its own consecutive _process calls with Time.get_ticks_usec() (monotonic), i.e. the
## real rendered-frame interval. FPS is derived from that interval (1 / frame time) - never from the configured physics rate. A ring buffer of
## WINDOW_SIZE frame times gives the rolling average, minimum and maximum without per-frame allocation. The text is rebuilt only every
## REFRESH_INTERVAL_S seconds and only while visible (at most 4 string formats per second); the samples are always collected, so the statistics are
## valid the moment the panel is shown.
##
## Three different quantities are labelled separately, never mixed:
##   - "frame": the rendered-frame interval (ms) and the FPS derived from it (this HUD's measurement);
##   - "physics dt": the CONFIGURED fixed simulation timestep (and its rate) - a setting, not a measurement;
##   - "steps/frame": fixed simulation steps that COMPLETED in the latest rendered frame (reported by the scene from SimWorld.advance()).
## Simulation-step EXECUTION time is not measured here (that is the runtime recorder's job, F9 / F10); the expanded view says so.
##
## Keys are handled by the scene (F1 show/hide, F2 compact/expanded); this node only exposes toggle() / toggle_expanded(). The panel ignores the
## mouse (MOUSE_FILTER_IGNORE) so it can never intercept camera or gameplay input, hidden or visible.

const WINDOW_SIZE: int = 120
const REFRESH_INTERVAL_S: float = 0.25
const REFERENCE_HEIGHT: float = 1080.0  # the project's viewport height; the font scales with the actual viewport height
const BASE_FONT_SIZE: int = 16

## Presentation state only. Hidden by default: the screen stays uncluttered.
var hud_visible: bool = false
var expanded: bool = false

## Set by the scene: configured fixed timestep (s) and the steps completed in the latest rendered frame. Informational.
var physics_timestep: float = 0.0
var steps_last_frame: int = 0

var _panel: PanelContainer = PanelContainer.new()
var _label: Label = Label.new()
var _samples: PackedFloat32Array = PackedFloat32Array()  # frame times, ms (ring buffer)
var _count: int = 0
var _head: int = 0
var _last_usec: int = 0
var _since_refresh: float = 0.0
var _font_size: int = 0
var _last_ms: float = 0.0
var _text: String = ""


func _init() -> void:
	name = "DebugHud"
	layer = 10
	_samples.resize(WINDOW_SIZE)
	_panel.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_label.add_theme_color_override("font_color", Color(0.92, 0.95, 1.0))
	var style: StyleBoxFlat = StyleBoxFlat.new()
	style.bg_color = Color(0.04, 0.05, 0.07, 0.72)
	style.set_content_margin_all(8.0)
	style.set_corner_radius_all(4)
	_panel.add_theme_stylebox_override("panel", style)
	_panel.set_anchors_and_offsets_preset(Control.PRESET_TOP_RIGHT, Control.PRESET_MODE_MINSIZE, 12)
	_panel.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	_panel.add_child(_label)
	add_child(_panel)
	_panel.visible = false


## Shows / hides the panel (presentation only).
func toggle() -> void:
	set_hud_visible(not hud_visible)


func set_hud_visible(value: bool) -> void:
	hud_visible = value
	_panel.visible = value
	if value:
		_refresh_text()


## Compact (FPS and frame time) / expanded (adds the rolling statistics and the physics information). Ignored while the HUD is hidden (F2 can
## never change what a hidden display shows); the preference is kept across hide / show.
func toggle_expanded() -> void:
	if not hud_visible:
		return
	expanded = not expanded
	_refresh_text()


func _process(delta: float) -> void:
	var now: int = Time.get_ticks_usec()
	if _last_usec != 0:
		record_frame_ms(float(now - _last_usec) * 0.001)
	_last_usec = now
	_since_refresh += delta
	if hud_visible and _since_refresh >= REFRESH_INTERVAL_S:
		_since_refresh = 0.0
		_refresh_text()


## Adds one rendered-frame time (ms) to the rolling window. Public so tests can feed known values; non-finite or negative values are ignored.
func record_frame_ms(ms: float) -> void:
	if not is_finite(ms) or ms < 0.0:
		return
	_samples[_head] = ms
	_head = (_head + 1) % WINDOW_SIZE
	_count = mini(_count + 1, WINDOW_SIZE)
	_last_ms = ms


func sample_count() -> int:
	return _count


func last_frame_ms() -> float:
	return _last_ms


## Rolling statistics over the window: {count, avg_ms, min_ms, max_ms, fps_now, fps_avg}. All zero before the first sample.
func statistics() -> Dictionary:
	if _count == 0:
		return {"count": 0, "avg_ms": 0.0, "min_ms": 0.0, "max_ms": 0.0, "fps_now": 0.0, "fps_avg": 0.0}
	var total: float = 0.0
	var lo: float = INF
	var hi: float = 0.0
	for i in _count:
		var v: float = _samples[i]
		total += v
		lo = minf(lo, v)
		hi = maxf(hi, v)
	var avg: float = total / float(_count)
	return {"count": _count, "avg_ms": avg, "min_ms": lo, "max_ms": hi,
		"fps_now": 1000.0 / _last_ms if _last_ms > 0.0 else 0.0, "fps_avg": 1000.0 / avg if avg > 0.0 else 0.0}


## The HUD text for the current mode (also what the label shows; a pure function of the collected samples and the informational fields).
func build_text() -> String:
	var s: Dictionary = statistics()
	var text: String = "FPS %.0f   frame %.2f ms" % [s.fps_now, _last_ms]
	if expanded:
		text += "\navg %.2f ms (%.0f FPS)   min %.2f   max %.2f   [%d frames]" % [s.avg_ms, s.fps_avg, s.min_ms, s.max_ms, s.count]
		if physics_timestep > 0.0:
			text += "\nphysics dt %.3f ms (%.0f Hz, configured)   steps/frame %d" % [physics_timestep * 1000.0, 1.0 / physics_timestep, steps_last_frame]
		text += "\nstep execution time: F9/F10 recorder"
	return text


func current_text() -> String:
	return _text


func _refresh_text() -> void:
	_text = build_text()
	_label.text = _text
	_apply_font_scale()


## Scales the font with the viewport height (never below the base size / above 2x); applied only when the size actually changes.
func _apply_font_scale() -> void:
	var height: float = REFERENCE_HEIGHT
	if is_inside_tree() and get_viewport() != null:
		height = float(get_viewport().get_visible_rect().size.y)
	var size: int = roundi(BASE_FONT_SIZE * clampf(height / REFERENCE_HEIGHT, 0.85, 2.0))
	if size != _font_size:
		_font_size = size
		_label.add_theme_font_size_override("font_size", size)
