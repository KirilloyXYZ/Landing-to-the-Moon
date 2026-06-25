from __future__ import annotations

from dataclasses import dataclass

import moderngl
import numpy as np


def mat4_uniform_bytes(matrix: np.ndarray) -> bytes:
    return np.asarray(matrix, dtype=np.float32).T.tobytes()


def mat3_uniform_bytes(matrix: np.ndarray) -> bytes:
    return np.asarray(matrix, dtype=np.float32).T.tobytes()


MESH_VERTEX_SHADER = """
#version 330

in vec3 in_position;
in vec3 in_normal;

uniform mat4 mvp;
uniform mat4 model;
uniform mat3 normal_matrix;
uniform mat4 light_mvp;

out vec3 v_world_position;
out vec3 v_normal;
out vec4 v_shadow_position;

void main() {
    vec4 world_position = model * vec4(in_position, 1.0);
    gl_Position = mvp * vec4(in_position, 1.0);
    v_world_position = world_position.xyz;
    v_normal = normalize(normal_matrix * in_normal);
    v_shadow_position = light_mvp * vec4(in_position, 1.0);
}
"""

MESH_FRAGMENT_SHADER = """
#version 330

in vec3 v_world_position;
in vec3 v_normal;
in vec4 v_shadow_position;

uniform vec4 color;
uniform vec3 light_dir;
uniform vec3 light_color;
uniform vec3 ambient_color;
uniform vec3 camera_pos;
uniform int material_id;
uniform float emissive;
uniform sampler2D shadow_map;
uniform int shadows_enabled;
uniform float shadow_bias;
uniform float shadow_strength;

out vec4 fragColor;

float hash_noise(vec3 p) {
    return fract(sin(dot(p, vec3(12.9898, 78.233, 37.719))) * 43758.5453);
}

float hash21(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

float value_noise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);

    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));

    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

float crater_layer(vec2 p, float cell_size, float probability, float min_radius, float max_radius, float seed) {
    vec2 g = p / cell_size;
    vec2 base_cell = floor(g);
    float shade = 0.0;

    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            vec2 cell = base_cell + vec2(float(x), float(y));
            float occupied = hash21(cell + vec2(seed, seed * 1.73));
            if (occupied > probability) {
                continue;
            }

            vec2 jitter = vec2(
                hash21(cell + vec2(seed + 7.0, seed + 19.0)),
                hash21(cell + vec2(seed + 23.0, seed + 31.0))
            ) - 0.5;
            vec2 center = (cell + 0.5 + jitter * 0.76) * cell_size;
            float radius = mix(min_radius, max_radius, hash21(cell + vec2(seed + 41.0, seed + 53.0)));
            vec2 delta = p - center;
            float distance = length(delta);
            float angle = atan(delta.y, delta.x);
            float wobble = 1.0 + 0.055 * sin(angle * 5.0 + seed + center.x * 0.013);
            float t = distance / max(radius * wobble, 0.001);

            if (t < 0.72) {
                float bowl = 1.0 - smoothstep(0.0, 0.72, t);
                shade -= 0.19 * bowl;
            } else if (t < 1.03) {
                float wall = 1.0 - smoothstep(0.72, 1.03, t);
                shade -= 0.10 * wall;
            } else if (t < 1.30) {
                float rim = sin(3.14159265 * (t - 1.03) / 0.27);
                shade += 0.18 * rim * rim;
            } else if (t < 1.76) {
                float ejecta = 1.0 - smoothstep(1.30, 1.76, t);
                shade += 0.035 * ejecta * (0.72 + 0.28 * sin(angle * 17.0 + seed));
            }
        }
    }

    return shade;
}

float crater_texture(vec2 p) {
    float shade = 0.0;
    shade += crater_layer(p, 18.0, 0.62, 1.2, 5.8, 11.0);
    shade += crater_layer(p, 46.0, 0.58, 4.0, 16.0, 37.0);
    shade += crater_layer(p, 125.0, 0.46, 13.0, 44.0, 83.0);
    shade += crater_layer(p, 360.0, 0.34, 42.0, 135.0, 131.0);
    return clamp(shade, -0.42, 0.42);
}

float shadow_visibility(vec4 shadow_position, float ndotl) {
    if (shadows_enabled == 0) {
        return 1.0;
    }
    if (abs(shadow_position.w) <= 1.0e-6) {
        return 1.0;
    }

    vec3 projected = shadow_position.xyz / shadow_position.w;
    projected = projected * 0.5 + 0.5;
    if (
        projected.x <= 0.0 || projected.x >= 1.0 ||
        projected.y <= 0.0 || projected.y >= 1.0 ||
        projected.z <= 0.0 || projected.z >= 1.0
    ) {
        return 1.0;
    }

    vec2 texel = 1.0 / vec2(textureSize(shadow_map, 0));
    float receiver_bias = max(shadow_bias * (1.0 - ndotl), shadow_bias * 0.30);
    float occlusion = 0.0;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            float closest_depth = texture(shadow_map, projected.xy + vec2(x, y) * texel).r;
            occlusion += projected.z - receiver_bias > closest_depth ? 1.0 : 0.0;
        }
    }

    float shadow = occlusion / 9.0;
    return mix(1.0, 1.0 - shadow_strength, shadow);
}

void main() {
    vec3 normal = normalize(v_normal);
    float specular_power = 32.0;
    float specular_strength = 0.18;
    float ambient = 0.24;
    float diffuse_strength = 0.78;
    float rim_strength = 0.12;

    vec3 base_color = color.rgb;

    if (material_id == 1) {
        vec2 p = v_world_position.xz;
        float broad = value_noise(p * 0.012);
        float mottled = value_noise(p * 0.070 + vec2(13.7, 4.1));
        float fine = value_noise(p * 0.310 + vec2(2.4, 19.8));
        float grit = value_noise(p * 1.250 + vec2(31.0, 9.0));
        float grain = hash21(floor(p * 2.15));
        float craters = crater_texture(p);
        float dust = mix(0.84, 1.15, broad) * mix(0.88, 1.11, mottled) * mix(0.95, 1.05, fine);
        float slope = 1.0 - clamp(normal.y, 0.0, 1.0);
        vec2 nudge = vec2(
            value_noise(p * 0.58 + vec2(5.0, 37.0)) - 0.5,
            value_noise(p * 0.67 + vec2(41.0, 11.0)) - 0.5
        );
        normal = normalize(normal + vec3(nudge.x, 0.0, nudge.y) * (0.12 + abs(craters) * 0.28));
        base_color *= dust * mix(0.94, 1.055, grain) * mix(0.90, 1.075, grit);
        base_color *= 1.0 + craters;
        base_color *= 1.0 - slope * 0.34;
        base_color = mix(vec3(dot(base_color, vec3(0.3333))), base_color, 0.16);
        specular_strength = 0.035;
        specular_power = 18.0;
        ambient = 0.16;
        diffuse_strength = 0.96;
        rim_strength = 0.06;
    } else if (material_id == 2) {
        specular_strength = 0.03;
        specular_power = 8.0;
    } else if (material_id == 3) {
        specular_strength = 0.02;
        specular_power = 10.0;
    } else if (material_id == 4) {
        specular_strength = 0.035;
        specular_power = 12.0;
        ambient = 0.30;
        diffuse_strength = 0.70;
        rim_strength = 0.035;
    } else if (material_id == 5) {
        vec2 p = v_world_position.xz;
        float chip = value_noise(p * 1.7 + normal.xz * 6.0);
        float grain = hash21(floor(p * 4.6));
        base_color *= mix(0.62, 1.22, chip) * mix(0.78, 1.10, grain);
        normal = normalize(normal + vec3(
            value_noise(p * 2.3 + vec2(3.0, 7.0)) - 0.5,
            0.0,
            value_noise(p * 2.7 + vec2(11.0, 5.0)) - 0.5
        ) * 0.22);
        specular_strength = 0.020;
        specular_power = 9.0;
        ambient = 0.22;
        diffuse_strength = 0.82;
        rim_strength = 0.055;
    }

    vec3 light = normalize(light_dir);
    vec3 view_dir = normalize(camera_pos - v_world_position);
    vec3 half_dir = normalize(light + view_dir);

    float diffuse = max(dot(normal, light), 0.0);
    float visibility = shadow_visibility(v_shadow_position, diffuse);
    float rim = pow(1.0 - max(dot(normal, view_dir), 0.0), 2.2);
    float specular = pow(max(dot(normal, half_dir), 0.0), specular_power) * specular_strength;
    vec3 lighting =
        ambient_color * ambient +
        light_color * diffuse * diffuse_strength * visibility +
        mix(ambient_color, light_color, 0.40) * rim * rim_strength;

    vec3 final_color = base_color * lighting + light_color * specular * visibility + base_color * emissive;
    fragColor = vec4(final_color, color.a);
}
"""

LINE_VERTEX_SHADER = """
#version 330

in vec3 in_position;
uniform mat4 mvp;

void main() {
    gl_Position = mvp * vec4(in_position, 1.0);
}
"""

LINE_FRAGMENT_SHADER = """
#version 330

uniform vec4 color;
out vec4 fragColor;

void main() {
    fragColor = color;
}
"""

PARTICLE_VERTEX_SHADER = """
#version 330

in vec3 in_position;
in float in_size;
in float in_alpha;
in float in_shade;

uniform mat4 mvp;

out float v_alpha;
out float v_shade;

void main() {
    gl_Position = mvp * vec4(in_position, 1.0);
    gl_PointSize = in_size;
    v_alpha = in_alpha;
    v_shade = in_shade;
}
"""

PARTICLE_FRAGMENT_SHADER = """
#version 330

in float v_alpha;
in float v_shade;

uniform vec4 color;
uniform int particle_style;

out vec4 fragColor;

float particle_hash(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

void main() {
    vec2 p = gl_PointCoord * 2.0 - 1.0;
    float r2 = dot(p, p);
    if (r2 > 1.0) {
        discard;
    }

    if (particle_style == 1) {
        vec2 cell = floor(gl_PointCoord * 13.0 + vec2(v_shade * 19.0, v_shade * 31.0));
        float grain = particle_hash(cell);
        float fine = particle_hash(floor(gl_PointCoord * 31.0 + vec2(v_shade * 7.0, v_shade * 13.0)));
        float ragged = 0.60 + 0.34 * grain;
        if (r2 > ragged) {
            discard;
        }

        float veil = smoothstep(ragged, 0.05, r2);
        float center_lift = smoothstep(1.0, 0.0, r2);
        float density = mix(0.52, 1.0, fine) * mix(0.64, 1.0, center_lift);
        float alpha = color.a * v_alpha * veil * density;
        if (alpha < 0.0015) {
            discard;
        }

        vec3 particle_color = color.rgb * mix(0.72, 1.08, v_shade) * mix(0.82, 1.12, grain);
        fragColor = vec4(particle_color, alpha);
        return;
    }

    if (particle_style == 2) {
        vec2 cell = floor(gl_PointCoord * 5.0 + vec2(v_shade * 23.0, v_shade * 17.0));
        float chip = particle_hash(cell);
        float edge = mix(0.72, 0.98, chip);
        if (r2 > edge) {
            discard;
        }

        float hard = 1.0 - smoothstep(edge * 0.72, edge, r2);
        float alpha = color.a * v_alpha * hard;
        if (alpha < 0.01) {
            discard;
        }

        vec3 particle_color = color.rgb * mix(0.58, 1.16, v_shade) * mix(0.70, 1.12, chip);
        fragColor = vec4(particle_color, alpha);
        return;
    }

    float soft = smoothstep(1.0, 0.12, r2);
    float core = smoothstep(0.72, 0.0, r2);
    vec3 particle_color = color.rgb * mix(0.72, 1.14, v_shade);
    fragColor = vec4(particle_color, color.a * v_alpha * (0.30 * soft + 0.70 * core));
}
"""

DUST_SHEET_VERTEX_SHADER = """
#version 330

in vec3 in_position;
in float in_alpha;
in vec2 in_noise;

uniform mat4 mvp;

out float v_alpha;
out vec2 v_noise;

void main() {
    gl_Position = mvp * vec4(in_position, 1.0);
    v_alpha = in_alpha;
    v_noise = in_noise;
}
"""

DUST_SHEET_FRAGMENT_SHADER = """
#version 330

in float v_alpha;
in vec2 v_noise;

uniform vec4 color;
uniform float time;

out vec4 fragColor;

float hash21(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

float value_noise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);

    float a = hash21(i);
    float b = hash21(i + vec2(1.0, 0.0));
    float c = hash21(i + vec2(0.0, 1.0));
    float d = hash21(i + vec2(1.0, 1.0));

    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

void main() {
    float broad = value_noise(v_noise * 0.38 + vec2(time * 0.14, -time * 0.050));
    float streak = value_noise(vec2(v_noise.x * 2.35 - time * 0.58, v_noise.y * 0.30 + time * 0.15));
    float curl = value_noise(vec2(v_noise.y * 0.72 + time * 0.35, v_noise.x * 0.42 - time * 0.20));
    float fine = hash21(floor(v_noise * 10.0 + time * 19.0));
    float density = mix(0.78, 1.58, broad) * mix(0.88, 1.62, streak) * mix(0.92, 1.32, fine);
    float alpha = color.a * v_alpha * density;
    if (alpha < 0.002) {
        discard;
    }

    vec3 dust_color = color.rgb * mix(0.52, 1.10, broad) * mix(0.70, 1.05, fine);
    dust_color = mix(dust_color * 0.62, dust_color * 1.06, curl);
    fragColor = vec4(dust_color, clamp(alpha, 0.0, 0.94));
}
"""


@dataclass
class Mesh:
    ctx: moderngl.Context
    vertices: np.ndarray
    indices: np.ndarray

    def __post_init__(self) -> None:
        self.program = self.ctx.program(
            vertex_shader=MESH_VERTEX_SHADER,
            fragment_shader=MESH_FRAGMENT_SHADER,
        )
        self.vbo = self.ctx.buffer(np.asarray(self.vertices, dtype=np.float32).tobytes())
        self.ibo = self.ctx.buffer(np.asarray(self.indices, dtype=np.uint32).tobytes())
        self.vao = self.ctx.vertex_array(
            self.program,
            [(self.vbo, "3f 3f", "in_position", "in_normal")],
            self.ibo,
        )
        self._depth_vaos: dict[int, moderngl.VertexArray] = {}

    def render(
        self,
        model: np.ndarray,
        view_projection: np.ndarray,
        color: tuple[float, float, float, float],
        camera_position: np.ndarray | tuple[float, float, float] | None = None,
        *,
        material_id: int = 0,
        emissive: float = 0.0,
        light_direction: np.ndarray | tuple[float, float, float] | None = None,
        light_mvp: np.ndarray | None = None,
        shadow_map: moderngl.Texture | None = None,
        shadows_enabled: bool = False,
        shadow_bias: float = 0.0,
        shadow_strength: float = 0.0,
    ) -> None:
        model = np.asarray(model, dtype=np.float32)
        view_projection = np.asarray(view_projection, dtype=np.float32)
        mvp = view_projection @ model

        normal_matrix = np.linalg.inv(model[:3, :3]).T.astype(np.float32)

        if camera_position is None:
            raise RuntimeError("Mesh rendering requires an explicit camera position.")
        camera = np.asarray(camera_position, dtype=np.float32)
        if camera.shape != (3,) or not np.isfinite(camera).all():
            raise RuntimeError("Mesh rendering received an invalid camera position.")

        self.program["mvp"].write(mat4_uniform_bytes(mvp))
        self.program["model"].write(mat4_uniform_bytes(model))
        self.program["normal_matrix"].write(mat3_uniform_bytes(normal_matrix))
        if shadows_enabled:
            if light_mvp is None or shadow_map is None:
                raise RuntimeError("Mesh shadow rendering requires a light matrix and shadow map texture.")
            shadow_matrix = np.asarray(light_mvp, dtype=np.float32)
            if shadow_matrix.shape != (4, 4) or not np.isfinite(shadow_matrix).all():
                raise RuntimeError("Mesh shadow rendering received an invalid light matrix.")
            shadow_map.use(location=3)
            self.program["shadow_map"].value = 3
            self.program["shadows_enabled"].value = 1
            self.program["shadow_bias"].value = float(shadow_bias)
            self.program["shadow_strength"].value = float(shadow_strength)
        else:
            shadow_matrix = np.eye(4, dtype=np.float32)
            self.program["shadow_map"].value = 3
            self.program["shadows_enabled"].value = 0
            self.program["shadow_bias"].value = 0.0
            self.program["shadow_strength"].value = 0.0
        self.program["light_mvp"].write(mat4_uniform_bytes(shadow_matrix))
        self.program["color"].value = color
        if light_direction is None:
            raise RuntimeError("Mesh rendering requires a C++ Sun light direction.")
        light = np.asarray(light_direction, dtype=np.float32)
        if light.shape != (3,) or not np.isfinite(light).all() or float(np.linalg.norm(light)) <= 1.0e-9:
            raise RuntimeError("Mesh rendering received an invalid Sun light direction.")
        light = light / max(float(np.linalg.norm(light)), 1.0e-9)

        self.program["light_dir"].value = (float(light[0]), float(light[1]), float(light[2]))
        self.program["light_color"].value = (1.0, 0.98, 0.92)
        self.program["ambient_color"].value = (0.36, 0.37, 0.40)
        self.program["camera_pos"].value = (float(camera[0]), float(camera[1]), float(camera[2]))
        self.program["material_id"].value = int(material_id)
        self.program["emissive"].value = float(emissive)
        self.vao.render(moderngl.TRIANGLES)

    def render_depth(
        self,
        model: np.ndarray,
        view_projection: np.ndarray,
        depth_program: moderngl.Program,
    ) -> None:
        model = np.asarray(model, dtype=np.float32)
        view_projection = np.asarray(view_projection, dtype=np.float32)
        if model.shape != (4, 4) or view_projection.shape != (4, 4):
            raise RuntimeError("Depth mesh rendering requires 4x4 matrices.")

        program_id = id(depth_program)
        vao = self._depth_vaos.get(program_id)
        if vao is None:
            vao = self.ctx.vertex_array(
                depth_program,
                [(self.vbo, "3f 3f", "in_position", "in_normal")],
                self.ibo,
            )
            self._depth_vaos[program_id] = vao

        depth_program["mvp"].write(mat4_uniform_bytes(view_projection @ model))
        if "normal_offset" in depth_program:
            depth_program["normal_offset"].value = 0.0
        vao.render(moderngl.TRIANGLES)


class DynamicLineRenderer:
    def __init__(self, ctx: moderngl.Context, initial_vertex_capacity: int = 4096) -> None:
        self.ctx = ctx
        self.program = self.ctx.program(
            vertex_shader=LINE_VERTEX_SHADER,
            fragment_shader=LINE_FRAGMENT_SHADER,
        )
        self.vertex_capacity = max(2, int(initial_vertex_capacity))
        self.vbo = self.ctx.buffer(reserve=self.vertex_capacity * 3 * 4, dynamic=True)
        self.vao = self.ctx.vertex_array(self.program, [(self.vbo, "3f", "in_position")])
        self.static_line_cache: dict[str, dict[str, object]] = {}

    def _grow(self, required_vertices: int) -> None:
        new_capacity = self.vertex_capacity
        while new_capacity < required_vertices:
            new_capacity *= 2

        self.vao.release()
        self.vbo.release()
        self.vertex_capacity = new_capacity
        self.vbo = self.ctx.buffer(reserve=self.vertex_capacity * 3 * 4, dynamic=True)
        self.vao = self.ctx.vertex_array(self.program, [(self.vbo, "3f", "in_position")])

    def render(
        self,
        points: np.ndarray,
        view_projection: np.ndarray,
        color: tuple[float, float, float, float],
        mode: int = moderngl.LINES,
    ) -> None:
        if points is None:
            return

        data = np.asarray(points, dtype=np.float32).reshape((-1, 3))
        if len(data) < 2:
            return

        if len(data) > self.vertex_capacity:
            self._grow(len(data))

        self.vbo.write(data.tobytes())
        self.program["mvp"].write(mat4_uniform_bytes(view_projection))
        self.program["color"].value = color
        self.vao.render(mode, vertices=len(data))

    def render_cached(
        self,
        cache_key: str,
        points: np.ndarray,
        view_projection: np.ndarray,
        color: tuple[float, float, float, float],
        mode: int = moderngl.LINES,
    ) -> None:
        if points is None:
            return

        data = np.asarray(points, dtype=np.float32).reshape((-1, 3))
        if len(data) < 2:
            return

        entry = self.static_line_cache.get(cache_key)
        if entry is None or entry["vertex_count"] != len(data) or entry["mode"] != mode:
            vbo = self.ctx.buffer(data.tobytes())
            vao = self.ctx.vertex_array(self.program, [(vbo, "3f", "in_position")])
            old_entry = self.static_line_cache.get(cache_key)
            if old_entry is not None:
                old_entry["vao"].release()
                old_entry["vbo"].release()
            entry = {
                "vertex_count": len(data),
                "mode": mode,
                "vbo": vbo,
                "vao": vao,
            }
            self.static_line_cache[cache_key] = entry

        self.program["mvp"].write(mat4_uniform_bytes(view_projection))
        self.program["color"].value = color
        entry["vao"].render(mode, vertices=entry["vertex_count"])


class ParticleRenderer:
    """Renderer for dynamic point sprites.

    The CPU owns particle physics; the GPU only shades sprite coverage.
    """

    def __init__(self, ctx: moderngl.Context, initial_particle_capacity: int = 512) -> None:
        self.ctx = ctx
        self.program = self.ctx.program(
            vertex_shader=PARTICLE_VERTEX_SHADER,
            fragment_shader=PARTICLE_FRAGMENT_SHADER,
        )
        self.ctx.enable(moderngl.PROGRAM_POINT_SIZE)
        self.particle_capacity = max(16, int(initial_particle_capacity))
        self.vbo = self.ctx.buffer(reserve=self.particle_capacity * 6 * 4, dynamic=True)
        self.vao = self.ctx.vertex_array(
            self.program,
            [(self.vbo, "3f 1f 1f 1f", "in_position", "in_size", "in_alpha", "in_shade")],
        )

    def _grow(self, required_particles: int) -> None:
        new_capacity = self.particle_capacity
        while new_capacity < required_particles:
            new_capacity *= 2

        self.vao.release()
        self.vbo.release()
        self.particle_capacity = new_capacity
        self.vbo = self.ctx.buffer(reserve=self.particle_capacity * 6 * 4, dynamic=True)
        self.vao = self.ctx.vertex_array(
            self.program,
            [(self.vbo, "3f 1f 1f 1f", "in_position", "in_size", "in_alpha", "in_shade")],
        )

    def render(
        self,
        particles: np.ndarray,
        view_projection: np.ndarray,
        color: tuple[float, float, float, float],
        *,
        additive: bool = False,
        particle_style: int = 0,
    ) -> None:
        data = np.asarray(particles, dtype=np.float32).reshape((-1, 6))
        if len(data) == 0:
            return

        if len(data) > self.particle_capacity:
            self._grow(len(data))

        self.vbo.write(data.tobytes())
        self.program["mvp"].write(mat4_uniform_bytes(view_projection))
        self.program["color"].value = color
        self.program["particle_style"].value = int(particle_style)

        self.ctx.enable(moderngl.DEPTH_TEST | moderngl.BLEND)
        dst_blend = moderngl.ONE if additive else moderngl.ONE_MINUS_SRC_ALPHA
        self.ctx.blend_func = moderngl.SRC_ALPHA, dst_blend
        self.ctx.depth_mask = False
        try:
            self.vao.render(moderngl.POINTS, vertices=len(data))
        finally:
            self.ctx.depth_mask = True
            self.ctx.blend_func = moderngl.SRC_ALPHA, moderngl.ONE_MINUS_SRC_ALPHA
            self.ctx.enable(moderngl.DEPTH_TEST)


class DustSheetMeshRenderer:
    """Renderer for dynamic low-lying dust sheets."""

    def __init__(
        self,
        ctx: moderngl.Context,
        initial_vertex_capacity: int = 8192,
        initial_index_capacity: int = 24576,
    ) -> None:
        self.ctx = ctx
        self.program = self.ctx.program(
            vertex_shader=DUST_SHEET_VERTEX_SHADER,
            fragment_shader=DUST_SHEET_FRAGMENT_SHADER,
        )
        self.vertex_capacity = max(16, int(initial_vertex_capacity))
        self.index_capacity = max(48, int(initial_index_capacity))
        self.vbo = self.ctx.buffer(reserve=self.vertex_capacity * 6 * 4, dynamic=True)
        self.ibo = self.ctx.buffer(reserve=self.index_capacity * 4, dynamic=True)
        self.vao = self.ctx.vertex_array(
            self.program,
            [(self.vbo, "3f 1f 2f", "in_position", "in_alpha", "in_noise")],
            self.ibo,
        )

    def _grow(self, required_vertices: int, required_indices: int) -> None:
        new_vertex_capacity = self.vertex_capacity
        while new_vertex_capacity < required_vertices:
            new_vertex_capacity *= 2

        new_index_capacity = self.index_capacity
        while new_index_capacity < required_indices:
            new_index_capacity *= 2

        self.vao.release()
        self.vbo.release()
        self.ibo.release()
        self.vertex_capacity = new_vertex_capacity
        self.index_capacity = new_index_capacity
        self.vbo = self.ctx.buffer(reserve=self.vertex_capacity * 6 * 4, dynamic=True)
        self.ibo = self.ctx.buffer(reserve=self.index_capacity * 4, dynamic=True)
        self.vao = self.ctx.vertex_array(
            self.program,
            [(self.vbo, "3f 1f 2f", "in_position", "in_alpha", "in_noise")],
            self.ibo,
        )

    def render(
        self,
        vertices: np.ndarray,
        indices: np.ndarray,
        view_projection: np.ndarray,
        color: tuple[float, float, float, float],
        *,
        time_s: float,
    ) -> None:
        vertex_data = np.asarray(vertices, dtype=np.float32).reshape((-1, 6))
        index_data = np.asarray(indices, dtype=np.uint32).reshape((-1,))
        if len(vertex_data) == 0 or len(index_data) == 0:
            return

        if len(vertex_data) > self.vertex_capacity or len(index_data) > self.index_capacity:
            self._grow(len(vertex_data), len(index_data))

        self.vbo.write(vertex_data.tobytes())
        self.ibo.write(index_data.tobytes())
        self.program["mvp"].write(mat4_uniform_bytes(np.asarray(view_projection, dtype=np.float32)))
        self.program["color"].value = color
        self.program["time"].value = float(time_s)

        self.ctx.enable(moderngl.DEPTH_TEST | moderngl.BLEND)
        self.ctx.blend_func = moderngl.SRC_ALPHA, moderngl.ONE_MINUS_SRC_ALPHA
        self.ctx.depth_mask = False
        try:
            self.vao.render(moderngl.TRIANGLES, vertices=len(index_data))
        finally:
            self.ctx.depth_mask = True
            self.ctx.blend_func = moderngl.SRC_ALPHA, moderngl.ONE_MINUS_SRC_ALPHA
            self.ctx.enable(moderngl.DEPTH_TEST)


class Renderer:
    def __init__(self, ctx: moderngl.Context) -> None:
        self.ctx = ctx
        self.ctx.enable(moderngl.DEPTH_TEST | moderngl.BLEND)
        self.ctx.blend_func = moderngl.SRC_ALPHA, moderngl.ONE_MINUS_SRC_ALPHA

    def clear(self, color: tuple[float, float, float, float]) -> None:
        self.ctx.clear(*color)
