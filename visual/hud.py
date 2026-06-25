from __future__ import annotations

import math
from typing import Any

import moderngl
import numpy as np
import pygame

HUD_VERTEX_SHADER = """
#version 330

in vec2 in_position;
in vec2 in_uv;
out vec2 v_uv;

void main() {
    gl_Position = vec4(in_position, 0.0, 1.0);
    v_uv = in_uv;
}
"""

HUD_FRAGMENT_SHADER = """
#version 330

uniform sampler2D hud_texture;
in vec2 v_uv;
out vec4 fragColor;

void main() {
    fragColor = texture(hud_texture, v_uv);
}
"""


def _required_attr(source: Any, name: str, owner: str) -> Any:
    if not hasattr(source, name):
        raise RuntimeError(f"HUD rendering requires C++ {owner}.{name}.")
    return getattr(source, name)


class HudRenderer:
    def __init__(self, ctx: moderngl.Context) -> None:
        self.ctx = ctx
        self.program = ctx.program(vertex_shader=HUD_VERTEX_SHADER, fragment_shader=HUD_FRAGMENT_SHADER)
        self.texture: moderngl.Texture | None = None
        self.texture_size: tuple[int, int] | None = None
        self.vbo: moderngl.Buffer | None = None
        self.vao: moderngl.VertexArray | None = None
        self.quad_key: tuple[int, int, int, int] | None = None
        self.font = pygame.font.Font(None, 22)
        self.small_font = pygame.font.Font(None, 18)

    def render(
        self,
        telemetry: Any,
        camera_mode: str,
        paused: bool,
        width: int,
        height: int,
        fps: float | None = None,
        *,
        show_trajectory: bool = True,
        scenario_name: str = "near-orbital",
        speed_multiplier: float = 1.0,
    ) -> None:
        surface = self._make_surface(
            telemetry,
            camera_mode,
            paused,
            fps,
            scenario_name,
            speed_multiplier,
            show_trajectory=show_trajectory,
        )
        texture_data = pygame.image.tostring(surface, "RGBA", True)
        self._upload_texture(surface.get_size(), texture_data)
        self._ensure_quad(surface.get_width(), surface.get_height(), width, height)

        if self.texture is None or self.vao is None:
            return

        self.ctx.disable(moderngl.DEPTH_TEST)
        self.texture.use(0)
        self.program["hud_texture"].value = 0
        self.vao.render(moderngl.TRIANGLES)
        self.ctx.enable(moderngl.DEPTH_TEST)

    def _upload_texture(self, size: tuple[int, int], texture_data: bytes) -> None:
        if self.texture is None or self.texture_size != size:
            if self.texture is not None:
                self.texture.release()
            self.texture = self.ctx.texture(size, 4, texture_data)
            self.texture.filter = moderngl.LINEAR, moderngl.LINEAR
            self.texture_size = size
            return

        self.texture.write(texture_data)

    def _ensure_quad(self, panel_w: int, panel_h: int, width: int, height: int) -> None:
        key = (int(panel_w), int(panel_h), int(width), int(height))
        if self.vbo is not None and self.vao is not None and self.quad_key == key:
            return

        x0 = 14.0
        y0 = 14.0
        x1 = x0 + panel_w
        y1 = y0 + panel_h

        left = x0 / width * 2.0 - 1.0
        right = x1 / width * 2.0 - 1.0
        top = 1.0 - y0 / height * 2.0
        bottom = 1.0 - y1 / height * 2.0

        vertices = np.array(
            [
                left, bottom, 0.0, 0.0,
                right, bottom, 1.0, 0.0,
                right, top, 1.0, 1.0,
                left, bottom, 0.0, 0.0,
                right, top, 1.0, 1.0,
                left, top, 0.0, 1.0,
            ],
            dtype=np.float32,
        )

        if self.vao is not None:
            self.vao.release()
        if self.vbo is not None:
            self.vbo.release()

        self.vbo = self.ctx.buffer(vertices.tobytes())
        self.vao = self.ctx.vertex_array(self.program, [(self.vbo, "2f 2f", "in_position", "in_uv")])
        self.quad_key = key

    def _make_surface(
        self,
        telemetry: Any,
        camera_mode: str,
        paused: bool,
        fps: float | None,
        scenario_name: str,
        speed_multiplier: float,
        *,
        show_trajectory: bool,
    ) -> pygame.Surface:
        rcs_jets = _required_attr(telemetry, "rcs_jets", "telemetry")
        active_rcs = sum(1 for jet in rcs_jets if bool(_required_attr(jet, "active", "RCS jet")))
        total_rcs = len(rcs_jets)
        current_phase = str(_required_attr(telemetry, "descent_phase_name", "telemetry"))
        camera_labels = {
            "close-up": "Close-Up",
        }
        camera_label = camera_labels.get(camera_mode, camera_mode.title())

        lines = [
            ("Scenario", scenario_name),
            ("Time", f"{telemetry.time:7.2f} s"),
            ("Altitude AGL", f"{telemetry.altitude:7.1f} m"),
            ("COM Height", f"{telemetry.center_of_mass_altitude:7.1f} m"),
            ("Vertical Speed", f"{telemetry.vertical_speed:7.2f} m/s"),
            ("Horizontal Speed", f"{telemetry.horizontal_speed:7.2f} m/s"),
            ("Fuel", f"{telemetry.fuel_mass:7.1f} kg {telemetry.fuel_fraction * 100.0:5.1f}%"),
            ("Thrust", f"{telemetry.main_engine_thrust:7.1f} N"),
            ("RCS Active", f"{active_rcs:2d}/{total_rcs:d}"),
            ("Tilt Angle", f"{math.degrees(telemetry.tilt_angle):7.2f} deg"),
            ("Target Dist.", f"{telemetry.distance_to_target:7.1f} m"),
            ("Feet Contact", f"{int(telemetry.feet_in_contact_count):2d}/4"),
            ("Leg Compress", f"{float(telemetry.max_leg_compression):7.3f} m"),
            ("Contact Force", f"{float(telemetry.max_contact_force):7.1f} N"),
            ("Dust", f"{float(telemetry.dust_intensity) * 100.0:6.1f}%"),
            ("Phase", current_phase or "n/a"),
            ("Status", telemetry.landing_status_name),
            ("Camera", camera_label),
            ("Sim Speed", f"{speed_multiplier:5.1f}x"),
        ]

        if fps is not None:
            lines.append(("FPS", f"{fps:5.1f}"))
        if paused:
            lines.append(("Run", "Paused"))

        lines.extend(
            [
                ("Trajectory [T]", "On" if show_trajectory else "Off"),
            ]
        )

        width = 360
        row_h = 22
        help_h = 74
        height = 18 + row_h * len(lines) + help_h
        surface = pygame.Surface((width, height), pygame.SRCALPHA)
        surface.fill((8, 10, 13, 185))

        label_color = (170, 182, 192)
        value_color = (238, 242, 232)
        accent_color = (130, 210, 255)
        dim_color = (120, 132, 142)

        y = 10
        for label, value in lines:
            label_surface = self.small_font.render(label, True, label_color)
            value_surface = self.small_font.render(value, True, value_color)
            surface.blit(label_surface, (12, y))
            surface.blit(value_surface, (174, y))
            y += row_h

        y += 6
        help_lines = [
            "1 Follow  2 Top  3 Cinematic  4 Close",
            "Space pause  R reset  X speed",
            "T trajectory  H HUD",
        ]
        for text in help_lines:
            rendered = self.small_font.render(text, True, accent_color if text.startswith("1 ") else dim_color)
            surface.blit(rendered, (12, y))
            y += 20

        return surface
