from __future__ import annotations

import argparse
import math
import os
import sys
import time
from pathlib import Path


SCENARIO_CHOICES = [
    "near-orbital",
]

DEFAULT_CAMERA_MODE_BY_SCENARIO = {
    "near-orbital": "close-up",
}


def default_camera_mode_for_scenario(scenario_name: str) -> str:
    if scenario_name not in DEFAULT_CAMERA_MODE_BY_SCENARIO:
        raise ValueError(f"Unsupported visual scenario: {scenario_name}")
    return DEFAULT_CAMERA_MODE_BY_SCENARIO[scenario_name]


def _ensure_repo_root_on_path() -> None:
    repo_root = Path(__file__).resolve().parents[1]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))


_ensure_repo_root_on_path()
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import moderngl
import pygame

from visual.camera import Camera
from visual.celestial import sky_bodies_from_telemetry, sun_light_direction_from_telemetry
from visual.config import COLORS, RenderConfig
from visual.hud import HudRenderer
from visual.overlays import TrajectoryRenderer
from visual.renderer import Renderer
from visual.scene import Scene
from visual.simulation import SimulationClient, interpolate_telemetry
from visual.spatial import CppTerrainProvider, visual_config_for_telemetry
from visual.space_background import SpaceBackground


class LunarLanderApp:
    def __init__(
        self,
        config: RenderConfig | None = None,
        scenario_name: str = "near-orbital",
    ) -> None:
        self.config = config or RenderConfig()
        self.scenario_name = scenario_name

        self.width, self.height = self.config.window_size

        self.paused = False
        self.running = True
        self.show_hud = True
        self.speed_multiplier = 1.0

        self.show_trajectory = bool(self.config.show_trajectory)
        self.fps = 0.0

        self.simulation = SimulationClient(scenario_name=scenario_name)
        initial_telemetry = self.simulation.telemetry()

        self.config = visual_config_for_telemetry(self.config, initial_telemetry, self.simulation.config)

        self.terrain_provider = CppTerrainProvider(self.simulation, self.config, self.simulation.config)

        self._reset_presentation_timeline()

        self.camera = Camera(mode=default_camera_mode_for_scenario(scenario_name))

        self._init_window()

        self.ctx = moderngl.create_context()
        self.ctx.viewport = (0, 0, self.width, self.height)

        self.ctx.line_width = 2.0

        self.renderer = Renderer(self.ctx)
        self.background = SpaceBackground(self.ctx)
        self.scene = Scene(self.ctx, self.config, self.terrain_provider)
        self.trajectory = TrajectoryRenderer(self.ctx, self.config)
        self.hud = HudRenderer(self.ctx)

    def run(self) -> None:
        clock = pygame.time.Clock()
        previous_wall_time = time.perf_counter()

        while self.running:
            clock.tick(60)
            now = time.perf_counter()
            dt = min(now - previous_wall_time, 0.10)
            previous_wall_time = now
            self.fps = float(clock.get_fps())

            self._handle_events()
            self._update(dt)
            self._render(dt)

            pygame.display.flip()

        pygame.quit()

    def _init_window(self) -> None:
        pygame.init()
        pygame.font.init()

        pygame.display.gl_set_attribute(pygame.GL_DEPTH_SIZE, 24)
        pygame.display.gl_set_attribute(pygame.GL_DOUBLEBUFFER, 1)

        pygame.display.gl_set_attribute(pygame.GL_CONTEXT_MAJOR_VERSION, 3)
        pygame.display.gl_set_attribute(pygame.GL_CONTEXT_MINOR_VERSION, 3)
        pygame.display.gl_set_attribute(
            pygame.GL_CONTEXT_PROFILE_MASK,
            pygame.GL_CONTEXT_PROFILE_CORE,
        )

        msaa_samples = int(self.config.msaa_samples)
        if msaa_samples > 0:
            pygame.display.gl_set_attribute(pygame.GL_MULTISAMPLEBUFFERS, 1)
            pygame.display.gl_set_attribute(pygame.GL_MULTISAMPLESAMPLES, msaa_samples)

        flags = pygame.OPENGL | pygame.DOUBLEBUF | pygame.RESIZABLE
        pygame.display.set_mode((self.width, self.height), flags)

        pygame.display.set_caption(self.config.title)

    def _handle_events(self) -> None:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.VIDEORESIZE:
                self.width = max(1, int(event.w))
                self.height = max(1, int(event.h))
                self.ctx.viewport = (0, 0, self.width, self.height)
            elif event.type == pygame.KEYDOWN:
                self._handle_keydown(event.key)

    def _handle_keydown(self, key: int) -> None:
        if key == pygame.K_ESCAPE:
            self.running = False
        elif key == pygame.K_SPACE:
            self.paused = not self.paused
        elif key == pygame.K_r:
            self.simulation.reset()
            self._reset_presentation_timeline()
            self.paused = False
        elif key == pygame.K_1:
            self.camera.set_mode("follow")
        elif key == pygame.K_2:
            self.camera.set_mode("top")
        elif key == pygame.K_3:
            self.camera.set_mode("cinematic")
        elif key == pygame.K_4:
            self.camera.set_mode("close-up")
        elif key == pygame.K_t:
            self.show_trajectory = not self.show_trajectory
        elif key == pygame.K_h:
            self.show_hud = not self.show_hud
        elif key == pygame.K_x:
            self.speed_multiplier = 1.0 if self.speed_multiplier > 1.0 else 10.0

    def _update(self, dt: float) -> None:
        simulation_speed = max(0.0, float(self.config.simulation_speed)) * self.speed_multiplier
        previous_presentation_time = self._presentation_time

        can_present_forward = (
            not self.simulation.is_terminal()
            or self._presentation_time + 1.0e-12 < float(self._current_telemetry.time)
        )

        if not self.paused and can_present_forward and simulation_speed > 0.0:
            self._presentation_time += dt * simulation_speed
            self._advance_presentation_timeline()
            self.telemetry = self._presentation_telemetry()
        else:
            self.telemetry = self._presentation_telemetry()

        camera_dt = max(dt, self._presentation_time - previous_presentation_time)
        self.camera.update_from_telemetry(self.telemetry, self.config, camera_dt)

    def _trajectory_visible(self) -> bool:
        return self.show_trajectory and self.speed_multiplier <= 1.0

    def _reset_presentation_timeline(self) -> None:
        self._presentation_time = 0.0
        self._previous_telemetry = self.simulation.telemetry()
        self._current_telemetry = (
            self._previous_telemetry
            if self.simulation.is_terminal()
            else self.simulation.step()
        )
        self.telemetry = self._previous_telemetry

    def _advance_presentation_timeline(self) -> None:
        physics_step = max(1.0e-12, self.simulation.time_step())
        current_time = float(self._current_telemetry.time)
        skipped_without_telemetry = False

        if current_time + physics_step + 1.0e-12 < self._presentation_time and not self.simulation.is_terminal():
            steps_to_current = math.ceil(
                max(0.0, self._presentation_time - current_time - 1.0e-12) /
                physics_step)
            skip_steps = max(0, steps_to_current - 1)
            self.simulation.step_physics_steps(skip_steps)
            skipped_without_telemetry = True

        if skipped_without_telemetry:
            self._previous_telemetry = self.simulation.telemetry()
            self._current_telemetry = (
                self._previous_telemetry
                if self.simulation.is_terminal()
                else self.simulation.step()
            )

        while (
            float(self._current_telemetry.time) + 1.0e-12 < self._presentation_time
            and not self.simulation.is_terminal()
        ):
            self._previous_telemetry = self._current_telemetry
            self._current_telemetry = self.simulation.step()

        if self.simulation.is_terminal() and self._presentation_time > float(self._current_telemetry.time):
            self._presentation_time = float(self._current_telemetry.time)

    def _presentation_telemetry(self):
        previous_time = float(self._previous_telemetry.time)
        current_time = float(self._current_telemetry.time)
        span = current_time - previous_time

        if span <= 1.0e-12:
            return self._current_telemetry

        alpha = (self._presentation_time - previous_time) / span
        return interpolate_telemetry(self._previous_telemetry, self._current_telemetry, alpha)

    def _render(self, dt: float) -> None:
        self.renderer.clear(COLORS["space"])

        projection = self.camera.projection_matrix(
            self.width,
            self.height,
            float(self.config.camera_fov_degrees),
        )
        view = self.camera.view_matrix()
        view_projection = projection @ view
        show_trajectory = self._trajectory_visible()
        camera_relative_view = view.copy()
        camera_relative_view[:3, 3] = 0.0
        camera_relative_view_projection = projection @ camera_relative_view
        sky_bodies = sky_bodies_from_telemetry(self.telemetry, self.config)
        light_direction = sun_light_direction_from_telemetry(self.telemetry, self.config)

        self.background.render(self.width, self.height, projection, view, dt, sky_bodies)

        self.scene.set_camera_position(self.camera.eye)
        self.scene.render(
            self.telemetry,
            view_projection,
            camera_relative_view_projection=camera_relative_view_projection,
            light_direction=light_direction,
            frame_dt=dt,
            show_target_marker=show_trajectory,
        )

        if show_trajectory:
            self.trajectory.render(
                self.telemetry,
                view_projection,
                show_actual=show_trajectory,
            )

        if self.show_hud:
            hud_speed = float(self.config.simulation_speed) * self.speed_multiplier
            self.hud.render(
                self.telemetry,
                self.camera.mode,
                self.paused,
                self.width,
                self.height,
                self.fps,
                show_trajectory=show_trajectory,
                scenario_name=self.scenario_name,
                speed_multiplier=hud_speed,
            )


def run(scenario_name: str = "near-orbital") -> int:
    app = LunarLanderApp(scenario_name=scenario_name)
    app.run()
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run the lunar lander visualization.")
    parser.add_argument(
        "--scenario",
        choices=SCENARIO_CHOICES,
        default="near-orbital",
        help="Simulation scenario to run.",
    )

    args = parser.parse_args(argv)
    return run(scenario_name=args.scenario)


if __name__ == "__main__":
    raise SystemExit(main())
