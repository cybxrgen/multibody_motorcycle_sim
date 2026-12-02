extends MeshInstance3D
## Large visual grid floor (M2.5.4.3). VISUAL ONLY: it owns no body, collider or constraint. The physical ground stays what it always was: the
## static ground body with the infinite plane y = 0 (MotorcycleGroundSpec, normal +Y) used by the tyre patches and the box-ground contacts; this
## mesh merely lies on that plane (a hair below it, so it never hides the contact markers or the tyre lowest points). Nothing here depends on the
## ground's extent, so no collider or contact parameter changed.
##
## One PlaneMesh quad (2 triangles, one draw call) with a spatial shader that draws the grid procedurally in the fragment stage (screen-space
## anti-aliased lines via fwidth, so the lines stay a constant ~1 px wide and the grid is stable at every camera distance): minor lines every
## `minor_spacing` m, a major line every `major_every` minor cells, and two subtle axis lines through the world origin (X axis reddish, Z axis
## bluish). Lines fade into the base colour with the distance to the camera. Nothing is regenerated per frame.

const EXTENT: float = 400.0  # side of the square quad, m (the grid reaches +-200 m from the origin)
const Y_OFFSET: float = -0.002  # m, below the physical plane y = 0 (render-only)

const SHADER_CODE: String = """
shader_type spatial;
render_mode unshaded, cull_disabled;

uniform vec4 base_color : source_color = vec4(0.15, 0.16, 0.19, 1.0);
uniform vec4 minor_color : source_color = vec4(0.21, 0.22, 0.26, 1.0);
uniform vec4 major_color : source_color = vec4(0.31, 0.33, 0.39, 1.0);
uniform vec4 axis_x_color : source_color = vec4(0.52, 0.22, 0.22, 1.0);
uniform vec4 axis_z_color : source_color = vec4(0.22, 0.32, 0.55, 1.0);
uniform float minor_spacing = 1.0;
uniform float major_every = 10.0;
uniform float fade_start = 40.0;
uniform float fade_end = 160.0;

varying vec3 world_pos;

void vertex() {
	world_pos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

// 1 on a grid line of the given spacing (m), 0 between lines; ~1 px wide.
float grid_line(vec2 p, float spacing) {
	vec2 c = p / spacing;
	vec2 g = abs(fract(c - 0.5) - 0.5) / max(fwidth(c), vec2(1e-6));
	return 1.0 - clamp(min(g.x, g.y), 0.0, 1.0);
}

// 1 on the line coordinate == 0, ~1.5 px wide.
float axis_line(float coord) {
	float w = max(fwidth(coord), 1e-6);
	return 1.0 - clamp(abs(coord) / (w * 1.5), 0.0, 1.0);
}

void fragment() {
	vec2 p = world_pos.xz;
	float minor_l = grid_line(p, minor_spacing);
	float major_l = grid_line(p, minor_spacing * major_every);
	float d = length(p - CAMERA_POSITION_WORLD.xz);
	float fade = 1.0 - smoothstep(fade_start, fade_end, d);
	vec3 col = base_color.rgb;
	col = mix(col, minor_color.rgb, minor_l * fade * 0.8);
	col = mix(col, major_color.rgb, major_l * fade);
	col = mix(col, axis_x_color.rgb, axis_line(p.y) * fade);  // the world X axis (z = 0)
	col = mix(col, axis_z_color.rgb, axis_line(p.x) * fade);  // the world Z axis (x = 0)
	ALBEDO = col;
}
"""

var minor_spacing: float = 1.0
var major_every: float = 10.0


func _init() -> void:
	name = "GridFloor"
	var plane: PlaneMesh = PlaneMesh.new()
	plane.size = Vector2(EXTENT, EXTENT)  # facing +Y, centred on the origin
	mesh = plane
	var shader: Shader = Shader.new()
	shader.code = SHADER_CODE
	var material: ShaderMaterial = ShaderMaterial.new()
	material.shader = shader
	material.set_shader_parameter("minor_spacing", minor_spacing)
	material.set_shader_parameter("major_every", major_every)
	material_override = material
	cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	position = Vector3(0.0, Y_OFFSET, 0.0)
