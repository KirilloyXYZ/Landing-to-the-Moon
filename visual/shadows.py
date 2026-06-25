from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import moderngl
import numpy as np

from .camera import look_at
from .config import RenderConfig


DEPTH_VERTEX_SHADER = """
#version 330

in vec3 in_position;
in vec3 in_normal;

uniform mat4 mvp;
uniform float normal_offset;

void main() {
    gl_Position = mvp * vec4(in_position + in_normal * normal_offset, 1.0);
}
"""

DEPTH_FRAGMENT_SHADER = """
#version 330

void main() {
}
"""


@dataclass(frozen=True)
class ShadowRenderInfo:
    texture: moderngl.Texture
    light_view_projection: np.ndarray
    bias: float
    strength: float
    texel_size_m: float


class ShadowVolumeUnavailable(RuntimeError):
    """The requested shadow projection does not fit the configured map volume."""


def _required_positive(value: float, name: str) -> float:
    result = float(value)
    if not np.isfinite(result) or result <= 0.0:
        raise RuntimeError(f"Shadow mapping requires positive finite RenderConfig.{name}.")
    return result


def _normalize_vector(value: np.ndarray, name: str) -> np.ndarray:
    vector = np.asarray(value, dtype=np.float32)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise RuntimeError(f"Shadow mapping requires a finite {name} vector.")
    length = float(np.linalg.norm(vector))
    if length <= 1.0e-9:
        raise RuntimeError(f"Shadow mapping requires a non-zero {name} vector.")
    return (vector / length).astype(np.float32)


def _orthographic(left: float, right: float, bottom: float, top: float, near: float, far: float) -> np.ndarray:
    if right <= left or top <= bottom or far <= near:
        raise RuntimeError("Shadow mapping requires a valid orthographic projection volume.")

    matrix = np.eye(4, dtype=np.float32)
    matrix[0, 0] = 2.0 / (right - left)
    matrix[1, 1] = 2.0 / (top - bottom)
    matrix[2, 2] = -2.0 / (far - near)
    matrix[0, 3] = -(right + left) / (right - left)
    matrix[1, 3] = -(top + bottom) / (top - bottom)
    matrix[2, 3] = -(far + near) / (far - near)
    return matrix


def _basis_from_light(light: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    travel_dir = -light
    up_hint = np.array([0.0, 1.0, 0.0], dtype=np.float32)
    if abs(float(np.dot(travel_dir, up_hint))) > 0.92:
        up_hint = np.array([0.0, 0.0, 1.0], dtype=np.float32)
    right = _normalize_vector(np.cross(travel_dir, up_hint), "shadow light right")
    up = _normalize_vector(np.cross(right, travel_dir), "shadow light up")
    return right, up, travel_dir


class ShadowMap:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig) -> None:
        self.ctx = ctx
        self.size = int(_required_positive(float(config.shadow_map_size), "shadow_map_size"))
        self.depth_texture = self.ctx.depth_texture((self.size, self.size))
        self.depth_texture.repeat_x = False
        self.depth_texture.repeat_y = False
        self.depth_texture.filter = (moderngl.LINEAR, moderngl.LINEAR)
        self.framebuffer = self.ctx.framebuffer(depth_attachment=self.depth_texture)
        self.depth_program = self.ctx.program(
            vertex_shader=DEPTH_VERTEX_SHADER,
            fragment_shader=DEPTH_FRAGMENT_SHADER,
        )

    def build_light_view_projection(
        self,
        center_visual: np.ndarray,
        light_dir: np.ndarray,
        config: RenderConfig,
        focus_points_visual: np.ndarray | None = None,
    ) -> tuple[np.ndarray, float]:
        center = np.asarray(center_visual, dtype=np.float32)
        if center.shape != (3,) or not np.isfinite(center).all():
            raise RuntimeError("Shadow mapping requires a finite visual-space center.")

        light = _normalize_vector(light_dir, "Sun light direction")
        scale = _required_positive(float(config.world_scale), "world_scale")
        max_radius = _required_positive(float(config.shadow_ortho_radius_m), "shadow_ortho_radius_m") * scale
        near_distance = _required_positive(float(config.shadow_near_m), "shadow_near_m") * scale
        max_far_distance = _required_positive(float(config.shadow_far_m), "shadow_far_m") * scale
        if max_far_distance <= near_distance:
            raise RuntimeError("Shadow mapping requires shadow_far_m > shadow_near_m.")

        right, up, travel_dir = _basis_from_light(light)
        focus_points = np.asarray(focus_points_visual if focus_points_visual is not None else [center], dtype=np.float32)
        if focus_points.ndim != 2 or focus_points.shape[1] != 3 or len(focus_points) == 0:
            raise RuntimeError("Shadow mapping requires visual-space focus points as an Nx3 array.")
        if not np.isfinite(focus_points).all():
            raise RuntimeError("Shadow mapping requires finite visual-space focus points.")

        lateral_x = focus_points @ right
        lateral_y = focus_points @ up
        depth = focus_points @ travel_dir

        min_x = float(lateral_x.min())
        max_x = float(lateral_x.max())
        min_y = float(lateral_y.min())
        max_y = float(lateral_y.max())
        min_depth = float(depth.min())
        max_depth = float(depth.max())

        required_radius = max((max_x - min_x) * 0.5, (max_y - min_y) * 0.5)
        radius = min(max(required_radius, scale), max_radius)
        texel_size = (2.0 * radius) / float(self.size)
        padding = texel_size * 4.0
        radius = min(max(required_radius + padding, scale), max_radius)
        texel_size = (2.0 * radius) / float(self.size)

        if texel_size <= 0.0 or not np.isfinite(texel_size):
            raise RuntimeError("Shadow mapping requires a finite positive shadow texel size.")

        center_x = (min_x + max_x) * 0.5
        center_y = (min_y + max_y) * 0.5
        snapped_x = round(center_x / texel_size) * texel_size
        snapped_y = round(center_y / texel_size) * texel_size
        center_depth = (min_depth + max_depth) * 0.5
        snapped = (right * snapped_x + up * snapped_y + travel_dir * center_depth).astype(np.float32)

        depth_half = max((max_depth - min_depth) * 0.5 + padding, scale)
        far_distance = near_distance + 2.0 * depth_half
        if far_distance > max_far_distance:
            raise ShadowVolumeUnavailable(
                "Shadow mapping focus volume exceeds RenderConfig.shadow_far_m; "
                "increase shadow_far_m or lower shadow_max_altitude_m."
            )

        eye_distance = near_distance + depth_half
        eye = snapped + light * eye_distance
        view = look_at(eye.astype(np.float32), snapped.astype(np.float32), up.astype(np.float32))
        projection = _orthographic(-radius, radius, -radius, radius, near_distance, far_distance)
        return (projection @ view).astype(np.float32), float(texel_size / scale)

    def render(
        self,
        light_view_projection: np.ndarray,
        render_depth: Callable[[moderngl.Program, np.ndarray], bool],
        *,
        bias: float,
        strength: float,
        texel_size_m: float,
    ) -> ShadowRenderInfo:
        bias = float(bias)
        strength = float(strength)
        texel_size_m = float(texel_size_m)
        if not np.isfinite(bias) or bias < 0.0:
            raise RuntimeError("Shadow mapping requires a non-negative finite shadow bias.")
        if not np.isfinite(strength) or strength < 0.0 or strength > 1.0:
            raise RuntimeError("Shadow mapping requires shadow strength in [0, 1].")
        if not np.isfinite(texel_size_m) or texel_size_m <= 0.0:
            raise RuntimeError("Shadow mapping requires a positive finite texel size.")

        light_vp = np.asarray(light_view_projection, dtype=np.float32)
        if light_vp.shape != (4, 4) or not np.isfinite(light_vp).all():
            raise RuntimeError("Shadow mapping requires a finite light view-projection matrix.")

        previous_viewport = self.ctx.viewport
        previous_framebuffer = self.ctx.fbo
        self.framebuffer.use()
        self.ctx.viewport = (0, 0, self.size, self.size)
        self.ctx.enable(moderngl.DEPTH_TEST)
        self.ctx.disable(moderngl.BLEND)
        self.ctx.depth_mask = True
        self.framebuffer.clear(depth=1.0)
        try:
            rendered = bool(render_depth(self.depth_program, light_vp))
        finally:
            if previous_framebuffer is not None:
                previous_framebuffer.use()
            elif self.ctx.screen is not None:
                self.ctx.screen.use()
            self.ctx.viewport = previous_viewport
            self.ctx.enable(moderngl.DEPTH_TEST | moderngl.BLEND)
            self.ctx.blend_func = moderngl.SRC_ALPHA, moderngl.ONE_MINUS_SRC_ALPHA
            self.ctx.depth_mask = True

        if not rendered:
            raise RuntimeError("Shadow mapping requires renderable C++ rocket geometry for the depth pass.")

        return ShadowRenderInfo(
            texture=self.depth_texture,
            light_view_projection=light_vp,
            bias=bias,
            strength=strength,
            texel_size_m=texel_size_m,
        )
