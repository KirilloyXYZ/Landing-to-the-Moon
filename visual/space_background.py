from __future__ import annotations

import moderngl
import numpy as np

MAX_SKY_BODIES = 8


def _mat4_uniform_bytes(matrix: np.ndarray) -> bytes:
    return np.asarray(matrix, dtype=np.float32).T.tobytes()


def _inverse_matrix(matrix: np.ndarray) -> np.ndarray:
    return np.linalg.inv(np.asarray(matrix, dtype=np.float32)).astype(np.float32)


BACKGROUND_VERTEX_SHADER = """
#version 330

in vec2 in_position;
out vec2 v_uv;

void main() {
    v_uv = in_position * 0.5 + 0.5;
    gl_Position = vec4(in_position, 0.0, 1.0);
}
"""

BACKGROUND_FRAGMENT_SHADER = """
#version 330

in vec2 v_uv;

uniform float time;
uniform mat4 inv_projection;
uniform mat4 inv_view;
uniform int body_count;
uniform vec3 body_dirs[8];
uniform float body_angular_radii[8];
uniform vec3 body_colors[8];
uniform float body_emissive[8];

out vec4 fragColor;

const float PI = 3.14159265359;
const float TAU = 6.28318530718;

float hash(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float starMask(vec2 uv, float scale, float threshold, float radius) {
    vec2 p = uv * scale;
    vec2 cell = floor(p);
    vec2 local = fract(p) - 0.5;

    float value = hash(cell);
    float star = smoothstep(threshold, 1.0, value);
    float shape = smoothstep(radius, 0.0, length(local));
    float twinkle = 0.86 + 0.14 * sin(time * 0.85 + value * 31.0);

    return star * shape * twinkle;
}

vec3 starLayer(vec2 uv, float scale, float threshold, float radius, float strength) {
    vec2 cell = floor(uv * scale);
    float tint_seed = hash(cell + vec2(17.0, 43.0));
    vec3 cool = vec3(0.72, 0.82, 1.0);
    vec3 warm = vec3(1.0, 0.84, 0.58);
    vec3 neutral = vec3(0.92, 0.95, 1.0);
    vec3 tint = mix(cool, warm, smoothstep(0.18, 0.92, tint_seed));
    tint = mix(tint, neutral, 0.56);
    return tint * starMask(uv, scale, threshold, radius) * strength;
}

vec3 worldRayFromUv(vec2 uv) {
    vec2 ndc = uv * 2.0 - 1.0;

    vec4 view_pos = inv_projection * vec4(ndc, 1.0, 1.0);
    view_pos /= max(abs(view_pos.w), 1.0e-6);

    // OpenGL camera looks along -Z.
    // w = 0 means camera translation is ignored:
    // the sky is infinitely far away, only camera rotation matters.
    vec4 view_dir = vec4(normalize(view_pos.xyz), 0.0);

    return normalize((inv_view * view_dir).xyz);
}

vec2 skyUvFromRay(vec3 ray) {
    float u = atan(ray.z, ray.x) / TAU + 0.5;
    float v = asin(clamp(ray.y, -1.0, 1.0)) / PI + 0.5;
    return vec2(u, v);
}

vec3 renderSun(vec3 background, vec3 ray, vec3 sun_dir, float angular_radius, vec3 body_color, float angle) {
    float radius = max(angular_radius * 2.35, 0.0135);
    float edge = max(radius * 0.18, 0.00042);

    float disc = 1.0 - smoothstep(radius - edge, radius + edge, angle);
    float core = 1.0 - smoothstep(0.0, radius * 0.52, angle);
    float photosphere = 1.0 - smoothstep(radius * 0.42, radius, angle);
    float inner = exp(-pow(angle / max(radius * 1.30, 0.00001), 2.0));
    float halo = exp(-pow(angle / max(radius * 5.2, 0.00001), 1.45));
    float outer_halo = exp(-pow(angle / max(radius * 15.0, 0.00001), 1.18));

    vec3 sun_white = vec3(1.0, 0.96, 0.76);
    vec3 sun_core = vec3(1.0, 0.90, 0.48);
    vec3 sun_gold = mix(vec3(1.0, 0.66, 0.16), body_color, 0.42);
    vec3 sun_amber = vec3(1.0, 0.44, 0.08);
    vec3 disc_color = mix(sun_gold, sun_white, max(core, photosphere * 0.58));

    background += sun_amber * outer_halo * 0.060;
    background += sun_gold * halo * 0.245;
    background += sun_core * inner * 0.300;

    background = mix(background, disc_color, disc);

    float rim = max(0.0, (1.0 - smoothstep(radius * 0.86, radius + edge * 4.5, angle)) - disc);
    float corona = max(0.0, (1.0 - smoothstep(radius, radius * 2.6, angle)) - disc);
    background += sun_gold * rim * 0.32;
    background += sun_white * corona * 0.10;

    return background;
}

void main() {
    vec3 ray = worldRayFromUv(v_uv);
    vec2 sky_uv = skyUvFromRay(ray);

    float vertical = clamp(ray.y * 0.5 + 0.5, 0.0, 1.0);

    vec3 color = mix(
        vec3(0.0015, 0.0020, 0.0065),
        vec3(0.0100, 0.0110, 0.0200),
        vertical
    );

    float milky_band = exp(
        -pow((sky_uv.y - 0.56 + sin(sky_uv.x * TAU) * 0.055) * 7.0, 2.0)
    );
    color += vec3(0.038, 0.040, 0.055) * milky_band;

    color +=
        starLayer(sky_uv + vec2(3.1, 7.4), 165.0, 0.9948, 0.155, 0.34) +
        starLayer(sky_uv + vec2(1.7, 2.9), 340.0, 0.9974, 0.145, 0.42) +
        starLayer(sky_uv + vec2(8.8, 1.1), 610.0, 0.9987, 0.132, 0.52) +
        starLayer(sky_uv + vec2(5.4, 9.2), 910.0, 0.99935, 0.115, 0.70);

    float bright_stars =
        starMask(sky_uv + vec2(12.0, 4.0), 95.0, 0.9979, 0.095) +
        starMask(sky_uv + vec2(2.5, 13.0), 135.0, 0.9988, 0.075);
    color += vec3(0.92, 0.96, 1.0) * bright_stars * 0.95;

    for (int i = 0; i < 8; ++i) {
        if (i >= body_count) {
            break;
        }

        vec3 body_dir = normalize(body_dirs[i]);
        float angular_radius = max(body_angular_radii[i], 0.00001);
        float angle = acos(clamp(dot(ray, body_dir), -1.0, 1.0));
        float edge = max(angular_radius * 0.10, 0.00020);
        float disc = 1.0 - smoothstep(angular_radius - edge, angular_radius + edge, angle);
        float limb = (1.0 - smoothstep(angular_radius, angular_radius + edge * 4.0, angle)) - disc;
        float emissive = body_emissive[i];

        vec3 body_color = body_colors[i];
        if (emissive > 0.5) {
            color = renderSun(color, ray, body_dir, angular_radius, body_color, angle);
            continue;
        }

        float glow = emissive * pow(max(dot(ray, body_dir), 0.0), 55.0) * 0.34;
        vec3 lit_color = body_color * (emissive > 0.5 ? 1.0 : 0.72);
        color += body_color * glow;
        color = mix(color, lit_color, disc);
        color += body_color * limb * 0.22;
    }

    fragColor = vec4(color, 1.0);
}
"""


class SpaceBackground:
    def __init__(self, ctx: moderngl.Context) -> None:
        self.ctx = ctx
        self.time = 0.0

        self.program = ctx.program(
            vertex_shader=BACKGROUND_VERTEX_SHADER,
            fragment_shader=BACKGROUND_FRAGMENT_SHADER,
        )

        vertices = np.array(
            [
                -1.0, -1.0,
                1.0, -1.0,
                -1.0, 1.0,
                1.0, 1.0,
            ],
            dtype=np.float32,
        )

        self.vbo = ctx.buffer(vertices.tobytes())
        self.vao = ctx.vertex_array(
            self.program,
            [(self.vbo, "2f", "in_position")],
        )

    @staticmethod
    def _normalize(value: np.ndarray, fallback: np.ndarray) -> np.ndarray:
        length = float(np.linalg.norm(value))
        if length <= 1.0e-9:
            return fallback.copy()

        return value / length

    def _set_uniform_array(self, name: str, values: list[tuple[float, ...]]) -> None:
        flat = tuple(component for value in values for component in value)
        self.program[name].write(np.asarray(flat, dtype=np.float32).tobytes())

    def render(
        self,
        width: int,
        height: int,
        projection: np.ndarray,
        view: np.ndarray,
        dt: float = 1.0 / 60.0,
        sky_bodies: list[dict] | None = None,
    ) -> None:
        self.time += max(0.0, float(dt))

        inv_projection = _inverse_matrix(projection)
        inv_view = _inverse_matrix(view)

        self.program["time"].value = self.time
        self.program["inv_projection"].write(_mat4_uniform_bytes(inv_projection))
        self.program["inv_view"].write(_mat4_uniform_bytes(inv_view))
        bodies = list(sky_bodies or [])[:MAX_SKY_BODIES]
        self.program["body_count"].value = len(bodies)
        directions: list[tuple[float, float, float]] = []
        angular_radii: list[tuple[float]] = []
        colors: list[tuple[float, float, float]] = []
        emissive_values: list[tuple[float]] = []
        for index in range(MAX_SKY_BODIES):
            if index < len(bodies):
                body = bodies[index]
                direction = self._normalize(
                    np.asarray(body["direction"], dtype=np.float32),
                    np.array([0.0, 1.0, 0.0], dtype=np.float32),
                )
                color = tuple(float(value) for value in body["color"])
                angular_radius = max(0.0, float(body["angular_radius"]))
                emissive = max(0.0, float(body["emissive"]))
            else:
                direction = np.array([0.0, 1.0, 0.0], dtype=np.float32)
                color = (0.0, 0.0, 0.0)
                angular_radius = 0.0
                emissive = 0.0

            directions.append((float(direction[0]), float(direction[1]), float(direction[2])))
            angular_radii.append((float(angular_radius),))
            colors.append((float(color[0]), float(color[1]), float(color[2])))
            emissive_values.append((float(emissive),))

        self._set_uniform_array("body_dirs", directions)
        self._set_uniform_array("body_angular_radii", angular_radii)
        self._set_uniform_array("body_colors", colors)
        self._set_uniform_array("body_emissive", emissive_values)

        self.ctx.disable(moderngl.DEPTH_TEST)
        self.ctx.depth_mask = False
        self.vao.render(moderngl.TRIANGLE_STRIP)
        self.ctx.depth_mask = True
        self.ctx.enable(moderngl.DEPTH_TEST)
