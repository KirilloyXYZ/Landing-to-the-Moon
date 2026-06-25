from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import moderngl
import numpy as np

from .config import COLORS, RenderConfig
from .renderer import DustSheetMeshRenderer, DynamicLineRenderer, Mesh, ParticleRenderer
from .shadows import ShadowMap, ShadowRenderInfo, ShadowVolumeUnavailable
from .spatial import (
    CppTerrainProvider,
    world_vector_to_visual_local,
    world_to_visual_local,
)
from .world_renderer import WorldObjectRenderer


def _meters_to_visual(value_m: float, config: RenderConfig) -> float:
    return float(value_m) * float(config.world_scale)


def _required_attr(source: Any, name: str, owner: str) -> Any:
    if not hasattr(source, name):
        raise RuntimeError(f"Scene rendering requires C++ {owner}.{name}.")
    return getattr(source, name)


def _required_vec3_attr(source: Any, name: str, owner: str, *, dtype=np.float64) -> np.ndarray:
    value = np.asarray(_required_attr(source, name, owner), dtype=dtype)
    if value.shape != (3,) or not np.isfinite(value).all():
        raise RuntimeError(f"Scene rendering requires finite C++ {owner}.{name}.")
    return value


def _required_scalar_attr(source: Any, name: str, owner: str) -> float:
    value = float(_required_attr(source, name, owner))
    if not np.isfinite(value):
        raise RuntimeError(f"Scene rendering requires finite C++ {owner}.{name}.")
    return value


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def smoothstep01(value: float) -> float:
    t = _clamp(float(value), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _dust_visibility_gain(telemetry: Any) -> float:
    if bool(_required_attr(telemetry, "dust_engine_on", "telemetry")):
        return 1.0

    status = str(_required_attr(telemetry, "landing_status_name", "telemetry"))
    touchdown_burst = _clamp(_required_scalar_attr(telemetry, "dust_touchdown_burst", "telemetry"), 0.0, 1.0)
    if status in ("LandedSoft", "LandedHard"):
        return 0.16 + 0.10 * touchdown_burst
    if status == "Settling":
        return 0.26 + 0.14 * touchdown_burst
    if bool(_required_attr(telemetry, "touchdown", "telemetry")):
        return 0.42 + 0.18 * touchdown_burst
    return 0.72


def _is_landed(telemetry: Any) -> bool:
    return str(_required_attr(telemetry, "landing_status_name", "telemetry")) in ("LandedSoft", "LandedHard")


def _advance_terminal_fade(
    current: float,
    telemetry: Any,
    frame_dt: float,
    duration_s: float,
) -> float:
    if not _is_landed(telemetry):
        return 1.0
    dt = _clamp(float(frame_dt), 0.0, 0.10)
    return max(0.0, float(current) - dt / max(0.05, float(duration_s)))


def _landing_contact_like(telemetry: Any) -> bool:
    status = str(_required_attr(telemetry, "landing_status_name", "telemetry"))
    return status in ("FirstContact", "Settling", "LandedSoft", "LandedHard") or bool(
        _required_attr(telemetry, "touchdown", "telemetry")
    )


def _clearance_altitude_m(telemetry: Any) -> float:
    return max(0.0, _required_scalar_attr(telemetry, "gear_altitude", "telemetry"))


def _near_surface_visual_pressure(
    telemetry: Any,
    *,
    start_m: float = 12.0,
    full_m: float = 1.4,
) -> float:
    if _landing_contact_like(telemetry):
        return 1.0

    clearance_m = _clearance_altitude_m(telemetry)
    if clearance_m <= full_m:
        return 1.0
    if clearance_m >= start_m:
        return 0.0

    span = max(1.0e-6, start_m - full_m)
    return 1.0 - smoothstep01((clearance_m - full_m) / span)


def _near_surface_particle_budget(
    telemetry: Any,
    intensity: float,
    *,
    min_budget: float,
    start_m: float = 12.0,
    full_m: float = 1.4,
) -> float:
    pressure = _near_surface_visual_pressure(telemetry, start_m=start_m, full_m=full_m)
    dust_mask = smoothstep01((_clamp(float(intensity), 0.0, 1.0) - 0.04) / 0.52)
    load = pressure * (0.38 + 0.62 * dust_mask)
    return _clamp(1.0 - (1.0 - min_budget) * load, min_budget, 1.0)


def _normalize_vector(value: np.ndarray, fallback: np.ndarray) -> np.ndarray:
    vector = np.asarray(value, dtype=np.float32)
    length = float(np.linalg.norm(vector))
    if length <= 1.0e-9 or not np.isfinite(vector).all():
        return np.asarray(fallback, dtype=np.float32)
    return (vector / length).astype(np.float32)


def _orthonormal_basis(axis: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    reference = np.array([1.0, 0.0, 0.0], dtype=np.float32)
    if abs(float(np.dot(reference, axis))) > 0.82:
        reference = np.array([0.0, 0.0, 1.0], dtype=np.float32)

    tangent_a = _normalize_vector(np.cross(axis, reference), np.array([1.0, 0.0, 0.0], dtype=np.float32))
    tangent_b = _normalize_vector(np.cross(axis, tangent_a), np.array([0.0, 0.0, 1.0], dtype=np.float32))
    return tangent_a, tangent_b


def _surface_point_from_local_xz(
    x_local_m: float,
    z_local_m: float,
    config: RenderConfig,
    terrain_provider: CppTerrainProvider,
    lift_m: float = 1.3,
) -> np.ndarray:
    x_visual = float(x_local_m) * float(config.world_scale)
    z_visual = float(z_local_m) * float(config.world_scale)
    y_visual = terrain_provider.height_visual(x_visual, z_visual)
    point = np.array([x_visual, y_visual, z_visual], dtype=np.float32)
    normal = terrain_provider.normal_visual(x_visual, z_visual)
    return (point + normal * _meters_to_visual(lift_m, config)).astype(np.float32)


def _surface_circle_points(
    center_world: np.ndarray,
    radius_m: float,
    config: RenderConfig,
    terrain_provider: CppTerrainProvider,
    samples: int = 96,
) -> np.ndarray:
    result = []
    center_local = world_to_visual_local(center_world, config)
    cx = float(center_local[0])
    cz = float(center_local[2])
    for i in range(samples + 1):
        angle = 2.0 * math.pi * i / samples
        x = cx + math.cos(angle) * radius_m
        z = cz + math.sin(angle) * radius_m
        result.append(_surface_point_from_local_xz(x, z, config, terrain_provider, lift_m=1.5))
    return np.array(result, dtype=np.float32)


@dataclass
class _DustSheetLayer:
    origin_local_m: np.ndarray
    normal_local: np.ndarray
    inner_radius_m: float
    outer_radius_m: float
    source_radius_m: float
    max_radius_m: float
    sheet_speed_mps: float
    layer_height_m: float
    decay_rate: float
    base_alpha: float
    roughness: float
    age: float
    lifetime: float
    phase: float
    angular_offset: float


@dataclass
class _EngineFlameParticle:
    position: np.ndarray
    velocity: np.ndarray
    age: float
    lifetime: float
    base_size_px: float
    alpha: float
    shade: float


@dataclass
class _DustBillowParticle:
    position: np.ndarray
    velocity: np.ndarray
    age: float
    lifetime: float
    base_size_px: float
    alpha: float
    shade: float


@dataclass
class _DebrisParticle:
    position: np.ndarray
    velocity: np.ndarray
    age: float
    lifetime: float
    base_size_px: float
    alpha: float
    shade: float


class DustSheetSystem:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig) -> None:
        self.config = config
        self.renderer = DustSheetMeshRenderer(ctx, initial_vertex_capacity=8192, initial_index_capacity=24576)
        self.rng = np.random.default_rng(74_031)
        self.layers: list[_DustSheetLayer] = []
        self._last_time: float | None = None
        self._emit_carry = 0.0
        self._visibility_gain = 1.0
        self._terminal_fade = 1.0
        self._max_layers = 8
        self._segments = 44
        self._radial_steps = 2

    def render(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
        terrain_provider: CppTerrainProvider,
        *,
        frame_dt: float = 0.0,
    ) -> None:
        time_s = _required_scalar_attr(telemetry, "time", "telemetry")
        landed = _is_landed(telemetry)
        dt = self._frame_dt(time_s, frame_dt, landed)

        active = bool(_required_attr(telemetry, "dust_active", "telemetry"))
        intensity = _clamp(_required_scalar_attr(telemetry, "dust_intensity", "telemetry"), 0.0, 1.0)
        self._terminal_fade = _advance_terminal_fade(
            self._terminal_fade,
            telemetry,
            frame_dt,
            duration_s=1.15,
        )
        self._visibility_gain = _dust_visibility_gain(telemetry) * self._terminal_fade

        if not landed and active and intensity * self._visibility_gain > 0.012:
            origin_world = _required_vec3_attr(telemetry, "dust_origin", "telemetry")
            direction_world = _required_vec3_attr(telemetry, "dust_direction", "telemetry", dtype=np.float32)
            normal_local = _normalize_vector(
                world_vector_to_visual_local(direction_world, self.config),
                np.array([0.0, 1.0, 0.0], dtype=np.float32),
            )
            origin_local = world_to_visual_local(origin_world, self.config)
            source_radius_m = max(0.25, _required_scalar_attr(telemetry, "dust_source_radius", "telemetry"))
            max_radius_m = max(
                source_radius_m + 0.50,
                _required_scalar_attr(telemetry, "dust_max_radius", "telemetry"),
            )
            sheet_speed_mps = max(0.25, _required_scalar_attr(telemetry, "dust_sheet_speed", "telemetry"))
            layer_height_m = max(0.03, _required_scalar_attr(telemetry, "dust_layer_height", "telemetry"))
            decay_rate = max(0.05, _required_scalar_attr(telemetry, "dust_decay_rate", "telemetry"))
            roughness = _clamp(_required_scalar_attr(telemetry, "dust_terrain_roughness", "telemetry"), 0.0, 1.0)
            touchdown_burst = _clamp(_required_scalar_attr(telemetry, "dust_touchdown_burst", "telemetry"), 0.0, 1.0)
            self._emit_layers(
                np.array([float(origin_local[0]), float(origin_local[2])], dtype=np.float32),
                normal_local,
                source_radius_m,
                max_radius_m,
                sheet_speed_mps,
                layer_height_m,
                decay_rate,
                intensity,
                roughness,
                touchdown_burst,
                dt,
            )
        else:
            self._emit_carry = 0.0

        self._advance(dt)
        if landed and self._terminal_fade <= 0.0:
            self.layers.clear()
            return

        if not self.layers:
            return

        vertices, indices = self._mesh_buffers(terrain_provider)
        if len(vertices) == 0 or len(indices) == 0:
            return

        self.renderer.render(vertices, indices, view_projection, COLORS["dust_cloud"], time_s=time_s)

    def _frame_dt(self, time_s: float, frame_dt: float, landed: bool) -> float:
        if self._last_time is None:
            self._last_time = time_s
            return _clamp(frame_dt, 0.0, 0.26) if landed else 1.0 / 60.0

        raw_dt = time_s - self._last_time
        self._last_time = time_s
        if raw_dt < -1.0e-6 or raw_dt > 4.0:
            self.layers.clear()
            self._emit_carry = 0.0
            return 1.0 / 60.0

        if landed and raw_dt <= 1.0e-12:
            return _clamp(frame_dt, 0.0, 0.26)
        return _clamp(raw_dt, 0.0, 0.26)

    def _emit_layers(
        self,
        origin_local_m: np.ndarray,
        normal_local: np.ndarray,
        source_radius_m: float,
        max_radius_m: float,
        sheet_speed_mps: float,
        layer_height_m: float,
        decay_rate: float,
        intensity: float,
        roughness: float,
        touchdown_burst: float,
        dt: float,
    ) -> None:
        if dt <= 0.0:
            return

        effective_intensity = intensity * self._visibility_gain
        emission_rate = 2.4 + 8.5 * effective_intensity + 3.5 * touchdown_burst * self._visibility_gain
        self._emit_carry += emission_rate * dt
        spawn_count = min(3, int(self._emit_carry))
        if spawn_count <= 0 and not self.layers and intensity > 0.035:
            spawn_count = 1
        if spawn_count <= 0:
            return
        self._emit_carry -= float(spawn_count)

        for _ in range(spawn_count):
            width_m = float(self.rng.uniform(5.5, 10.5)) + 14.0 * effective_intensity + 4.0 * roughness
            start_outer_m = min(max_radius_m, source_radius_m + width_m * float(self.rng.uniform(0.24, 0.72)))
            start_inner_m = max(0.0, start_outer_m - width_m)
            base_alpha = float(self.rng.uniform(0.62, 0.96)) * (0.62 + 1.55 * effective_intensity)
            base_alpha += 0.20 * touchdown_burst * self._visibility_gain
            lifetime = max(1.05, (max_radius_m - start_inner_m) / max(sheet_speed_mps * 0.70, 0.25))
            lifetime += 1.35 / decay_rate
            self.layers.append(
                _DustSheetLayer(
                    origin_local_m=origin_local_m.copy(),
                    normal_local=normal_local.astype(np.float32),
                    inner_radius_m=start_inner_m,
                    outer_radius_m=start_outer_m,
                    source_radius_m=source_radius_m,
                    max_radius_m=max_radius_m,
                    sheet_speed_mps=sheet_speed_mps * float(self.rng.uniform(0.84, 1.14)),
                    layer_height_m=layer_height_m * float(self.rng.uniform(0.88, 1.34)),
                    decay_rate=decay_rate,
                    base_alpha=base_alpha,
                    roughness=roughness,
                    age=0.0,
                    lifetime=lifetime,
                    phase=float(self.rng.uniform(0.0, math.tau)),
                    angular_offset=float(self.rng.uniform(0.0, math.tau)),
                )
            )

        overflow = len(self.layers) - self._max_layers
        if overflow > 0:
            del self.layers[:overflow]

    def _advance(self, dt: float) -> None:
        if dt <= 0.0 or not self.layers:
            return

        alive: list[_DustSheetLayer] = []
        for layer in self.layers:
            layer.age += dt
            if layer.age >= layer.lifetime:
                continue

            speed = max(layer.sheet_speed_mps, 0.0)
            layer.outer_radius_m = min(layer.max_radius_m, layer.outer_radius_m + speed * dt)
            layer.inner_radius_m = min(
                layer.max_radius_m,
                layer.inner_radius_m + speed * dt * (0.56 + 0.20 * layer.roughness),
            )
            if layer.inner_radius_m >= layer.max_radius_m - 0.15 and layer.age > 0.5:
                continue
            alive.append(layer)
        dynamic_limit = max(3, int(self._max_layers * (0.35 + 0.65 * self._visibility_gain)))
        if len(alive) > dynamic_limit:
            alive = alive[-dynamic_limit:]
        self.layers = alive

    def _mesh_buffers(self, terrain_provider: CppTerrainProvider) -> tuple[np.ndarray, np.ndarray]:
        vertices: list[tuple[float, float, float, float, float, float]] = []
        indices: list[int] = []
        scale = float(self.config.world_scale)

        for layer in self.layers:
            life = _clamp(layer.age / max(layer.lifetime, 1.0e-6), 0.0, 1.0)
            fade_in = smoothstep01(layer.age / 0.28)
            fade_out = (1.0 - life) ** (0.62 + 0.26 * layer.decay_rate)
            layer_alpha = layer.base_alpha * fade_in * fade_out * self._visibility_gain
            if layer_alpha <= 0.006:
                continue

            start_index = len(vertices)
            ring_width_m = max(layer.outer_radius_m - layer.inner_radius_m, 0.2)
            center_surface = terrain_provider.surface_point_visual_from_local(
                float(layer.origin_local_m[0]),
                float(layer.origin_local_m[1]),
                lift_m=0.0,
            )
            normal = _normalize_vector(layer.normal_local, np.array([0.0, 1.0, 0.0], dtype=np.float32))
            for radial_index in range(self._radial_steps + 1):
                radial_t = radial_index / float(self._radial_steps)
                edge_alpha = math.sin(math.pi * radial_t) ** 0.42
                radius_base_m = layer.inner_radius_m + ring_width_m * radial_t
                lift_m = 0.075 + layer.layer_height_m * (0.34 + 0.88 * (1.0 - radial_t))

                for segment_index in range(self._segments + 1):
                    angle = math.tau * segment_index / float(self._segments)
                    angle += layer.angular_offset
                    wobble = (
                        math.sin(angle * 5.0 + layer.phase + layer.age * 0.52) * 0.62 +
                        math.sin(angle * 11.0 - layer.phase * 0.7 + layer.age * 0.23) * 0.34 +
                        math.sin(angle * 17.0 + layer.phase * 1.3) * 0.16
                    )
                    radius_m = radius_base_m + wobble * (0.22 + 0.92 * layer.roughness) * (0.45 + radial_t)
                    radius_m = _clamp(radius_m, 0.0, layer.max_radius_m)
                    x_m = float(layer.origin_local_m[0]) + math.cos(angle) * radius_m
                    z_m = float(layer.origin_local_m[1]) + math.sin(angle) * radius_m
                    point = np.array(
                        [
                            x_m * scale,
                            float(center_surface[1]),
                            z_m * scale,
                        ],
                        dtype=np.float32,
                    ) + normal * (lift_m * scale)

                    streak = 0.76 + 0.24 * math.sin(angle * 13.0 + layer.phase)
                    density = layer_alpha * edge_alpha * streak
                    noise_u = radius_m * 0.145 + layer.phase
                    noise_v = angle * 1.35 + layer.age * 0.42
                    vertices.append(
                        (
                            float(point[0]),
                            float(point[1]),
                            float(point[2]),
                            float(_clamp(density, 0.0, 1.0)),
                            float(noise_u * scale),
                            float(noise_v),
                        )
                    )

            row_stride = self._segments + 1
            for radial_index in range(self._radial_steps):
                row = start_index + radial_index * row_stride
                next_row = row + row_stride
                for segment_index in range(self._segments):
                    a = row + segment_index
                    b = row + segment_index + 1
                    c = next_row + segment_index
                    d = next_row + segment_index + 1
                    indices.extend([a, c, b, b, c, d])

        if not vertices:
            return np.empty((0, 6), dtype=np.float32), np.empty((0,), dtype=np.uint32)
        return np.asarray(vertices, dtype=np.float32), np.asarray(indices, dtype=np.uint32)


class DustBillowSystem:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig) -> None:
        self.config = config
        self.renderer = ParticleRenderer(ctx, initial_particle_capacity=1024)
        self.rng = np.random.default_rng(120_991)
        self.particles: list[_DustBillowParticle] = []
        self._last_time: float | None = None
        self._emit_carry = 0.0
        self._visibility_gain = 1.0
        self._terminal_fade = 1.0
        self._max_particles = 900
        self._active_particle_limit = self._max_particles
        self._visual_budget = 1.0
        self._size_gain = 1.0

    def render(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
        terrain_provider: CppTerrainProvider,
        *,
        frame_dt: float = 0.0,
    ) -> None:
        time_s = _required_scalar_attr(telemetry, "time", "telemetry")
        landed = _is_landed(telemetry)
        dt = self._frame_dt(time_s, frame_dt, landed)

        active = bool(_required_attr(telemetry, "dust_active", "telemetry"))
        intensity = _clamp(_required_scalar_attr(telemetry, "dust_intensity", "telemetry"), 0.0, 1.0)
        self._terminal_fade = _advance_terminal_fade(
            self._terminal_fade,
            telemetry,
            frame_dt,
            duration_s=0.70,
        )
        self._visibility_gain = _dust_visibility_gain(telemetry) * self._terminal_fade
        visible_intensity = intensity * self._visibility_gain
        self._visual_budget = _near_surface_particle_budget(
            telemetry,
            visible_intensity,
            min_budget=0.38,
            start_m=12.0,
            full_m=1.2,
        )
        self._active_particle_limit = max(180, int(self._max_particles * self._visual_budget))
        self._size_gain = 0.58 + 0.42 * self._visual_budget
        if not landed and active and visible_intensity > 0.018:
            origin_world = _required_vec3_attr(telemetry, "dust_origin", "telemetry")
            direction_world = _required_vec3_attr(telemetry, "dust_direction", "telemetry", dtype=np.float32)
            normal_local = _normalize_vector(
                world_vector_to_visual_local(direction_world, self.config),
                np.array([0.0, 1.0, 0.0], dtype=np.float32),
            )
            origin_local = world_to_visual_local(origin_world, self.config)
            source_radius_m = max(0.5, _required_scalar_attr(telemetry, "dust_source_radius", "telemetry"))
            max_radius_m = max(source_radius_m, _required_scalar_attr(telemetry, "dust_max_radius", "telemetry"))
            sheet_speed_mps = max(0.1, _required_scalar_attr(telemetry, "dust_sheet_speed", "telemetry"))
            layer_height_m = max(0.05, _required_scalar_attr(telemetry, "dust_layer_height", "telemetry"))
            roughness = _clamp(_required_scalar_attr(telemetry, "dust_terrain_roughness", "telemetry"), 0.0, 1.0)
            touchdown_burst = _clamp(_required_scalar_attr(telemetry, "dust_touchdown_burst", "telemetry"), 0.0, 1.0)
            self._emit(
                np.array([float(origin_local[0]), float(origin_local[2])], dtype=np.float32),
                normal_local,
                terrain_provider,
                source_radius_m,
                max_radius_m,
                sheet_speed_mps,
                layer_height_m,
                intensity,
                roughness,
                touchdown_burst,
                dt,
                self._visual_budget,
            )
        else:
            self._emit_carry = 0.0

        self._advance(dt)
        if landed and self._terminal_fade <= 0.0:
            self.particles.clear()
            return
        if not self.particles:
            return

        particles = self._particle_buffer()
        if len(particles) > 0:
            self.renderer.render(particles, view_projection, COLORS["dust_cloud"], particle_style=1)

    def _frame_dt(self, time_s: float, frame_dt: float, landed: bool) -> float:
        if self._last_time is None:
            self._last_time = time_s
            return _clamp(frame_dt, 0.0, 0.22) if landed else 1.0 / 60.0

        raw_dt = time_s - self._last_time
        self._last_time = time_s
        if raw_dt < -1.0e-6 or raw_dt > 4.0:
            self.particles.clear()
            self._emit_carry = 0.0
            return 1.0 / 60.0
        if landed and raw_dt <= 1.0e-12:
            return _clamp(frame_dt, 0.0, 0.22)
        return _clamp(raw_dt, 0.0, 0.22)

    def _emit(
        self,
        origin_local_m: np.ndarray,
        normal_local: np.ndarray,
        terrain_provider: CppTerrainProvider,
        source_radius_m: float,
        max_radius_m: float,
        sheet_speed_mps: float,
        layer_height_m: float,
        intensity: float,
        roughness: float,
        touchdown_burst: float,
        dt: float,
        visual_budget: float,
    ) -> None:
        if dt <= 0.0:
            return

        effective_intensity = intensity * self._visibility_gain
        radius_factor = _clamp(max_radius_m / 95.0, 0.35, 1.65)
        emission_rate = (
            90.0 + 760.0 * effective_intensity + 180.0 * touchdown_burst * self._visibility_gain
        ) * radius_factor * visual_budget
        self._emit_carry += emission_rate * dt
        spawn_count = min(max(12, int(85 * visual_budget)), int(self._emit_carry))
        if spawn_count <= 0:
            return
        self._emit_carry -= float(spawn_count)

        tangent_a, tangent_b = _orthonormal_basis(normal_local)
        scale = float(self.config.world_scale)
        origin_surface = terrain_provider.surface_point_visual_from_local(
            float(origin_local_m[0]),
            float(origin_local_m[1]),
            lift_m=0.0,
        )
        ring_radius_m = max(source_radius_m + 0.5, min(max_radius_m * 0.52, 48.0 + 34.0 * effective_intensity))
        for _ in range(spawn_count):
            angle = float(self.rng.uniform(0.0, math.tau))
            radial = math.cos(angle) * tangent_a + math.sin(angle) * tangent_b
            radial = _normalize_vector(radial, tangent_a)
            swirl = _normalize_vector(
                math.cos(angle + math.pi * 0.5) * tangent_a + math.sin(angle + math.pi * 0.5) * tangent_b,
                tangent_b,
            )

            radius_m = source_radius_m + (ring_radius_m - source_radius_m) * math.sqrt(float(self.rng.random()))
            x_m = float(origin_local_m[0]) + math.cos(angle) * radius_m
            z_m = float(origin_local_m[1]) + math.sin(angle) * radius_m
            lift_m = float(self.rng.uniform(0.08, 0.72 + 2.10 * effective_intensity + 0.70 * touchdown_burst))
            position = np.array(
                [
                    x_m * scale,
                    float(origin_surface[1]),
                    z_m * scale,
                ],
                dtype=np.float32,
            ) + normal_local * (lift_m * scale)

            outward_speed = float(self.rng.uniform(3.5, 10.0 + 0.20 * sheet_speed_mps)) * (0.78 + intensity)
            upward_speed = float(self.rng.uniform(1.4, 7.0 + 5.8 * effective_intensity + 2.0 * roughness + 1.8 * touchdown_burst))
            swirl_speed = float(self.rng.uniform(-7.2, 7.2)) * (0.58 + effective_intensity + roughness * 0.45)
            velocity = (radial * outward_speed + normal_local * upward_speed + swirl * swirl_speed) * scale

            lifetime = float(self.rng.uniform(1.2, 3.2)) * (0.86 + 0.58 * effective_intensity)
            base_size = float(self.rng.uniform(18.0, 42.0)) + 36.0 * effective_intensity + 8.0 * layer_height_m
            alpha = float(self.rng.uniform(0.20, 0.46)) * (0.86 + 1.50 * effective_intensity + 0.20 * touchdown_burst)
            shade = float(self.rng.uniform(0.50, 1.18))
            self.particles.append(
                _DustBillowParticle(
                    position=position.astype(np.float32),
                    velocity=velocity.astype(np.float32),
                    age=0.0,
                    lifetime=lifetime,
                    base_size_px=base_size,
                    alpha=alpha,
                    shade=shade,
                )
            )

        overflow = len(self.particles) - self._active_particle_limit
        if overflow > 0:
            del self.particles[:overflow]

    def _advance(self, dt: float) -> None:
        if dt <= 0.0 or not self.particles:
            return

        drag = math.exp(-0.38 * dt)
        settling = np.array([0.0, -0.08 * float(self.config.world_scale), 0.0], dtype=np.float32)
        alive: list[_DustBillowParticle] = []
        for particle in self.particles:
            particle.age += dt
            if particle.age >= particle.lifetime:
                continue
            particle.position = (particle.position + particle.velocity * dt).astype(np.float32)
            particle.velocity = (particle.velocity * drag + settling * dt).astype(np.float32)
            alive.append(particle)
        dynamic_limit = max(160, int(self._active_particle_limit * self._visibility_gain))
        if len(alive) > dynamic_limit:
            alive = alive[-dynamic_limit:]
        self.particles = alive

    def _particle_buffer(self) -> np.ndarray:
        rows: list[tuple[float, float, float, float, float, float]] = []
        for particle in self.particles:
            life = _clamp(particle.age / max(particle.lifetime, 1.0e-6), 0.0, 1.0)
            fade_in = smoothstep01(particle.age / 0.22)
            fade_out = (1.0 - life) ** 0.78
            alpha = particle.alpha * fade_in * fade_out * self._visibility_gain
            if alpha <= 0.004:
                continue
            size = (
                particle.base_size_px
                * (1.10 + 2.35 * life)
                * (0.62 + 0.38 * self._visibility_gain)
                * self._size_gain
            )
            rows.append(
                (
                    float(particle.position[0]),
                    float(particle.position[1]),
                    float(particle.position[2]),
                    float(size),
                    float(alpha),
                    float(particle.shade),
                )
            )
        if not rows:
            return np.empty((0, 6), dtype=np.float32)
        return np.asarray(rows, dtype=np.float32)


class EngineDebrisSystem:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig) -> None:
        self.config = config
        self.renderer = ParticleRenderer(ctx, initial_particle_capacity=1024)
        self.rng = np.random.default_rng(55_219)
        self.particles: list[_DebrisParticle] = []
        self._last_time: float | None = None
        self._emit_carry = 0.0
        self._max_particles = 420
        self._active_particle_limit = self._max_particles
        self._visual_budget = 1.0

    def render(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
        terrain_provider: CppTerrainProvider,
    ) -> None:
        time_s = _required_scalar_attr(telemetry, "time", "telemetry")
        dt = self._frame_dt(time_s)
        intensity = _clamp(_required_scalar_attr(telemetry, "dust_intensity", "telemetry"), 0.0, 1.0)
        self._visual_budget = _near_surface_particle_budget(
            telemetry,
            intensity,
            min_budget=0.30,
            start_m=10.0,
            full_m=0.8,
        )
        self._active_particle_limit = max(96, int(self._max_particles * self._visual_budget))
        engine_on = bool(_required_attr(telemetry, "dust_engine_on", "telemetry"))
        touchdown_burst = _clamp(_required_scalar_attr(telemetry, "dust_touchdown_burst", "telemetry"), 0.0, 1.0)
        landed = _is_landed(telemetry)
        if landed and not engine_on:
            self.particles.clear()
            self._emit_carry = 0.0
            return

        debris_active = engine_on or touchdown_burst > 0.05 or intensity > 0.38
        if bool(_required_attr(telemetry, "dust_active", "telemetry")) and debris_active and intensity > 0.025:
            origin_world = _required_vec3_attr(telemetry, "dust_origin", "telemetry")
            direction_world = _required_vec3_attr(telemetry, "dust_direction", "telemetry", dtype=np.float32)
            normal_local = _normalize_vector(
                world_vector_to_visual_local(direction_world, self.config),
                np.array([0.0, 1.0, 0.0], dtype=np.float32),
            )
            origin_local = world_to_visual_local(origin_world, self.config)
            source_radius_m = max(0.5, _required_scalar_attr(telemetry, "dust_source_radius", "telemetry"))
            roughness = _clamp(_required_scalar_attr(telemetry, "dust_terrain_roughness", "telemetry"), 0.0, 1.0)
            self._emit(
                np.array([float(origin_local[0]), float(origin_local[2])], dtype=np.float32),
                normal_local,
                terrain_provider,
                source_radius_m,
                intensity,
                roughness,
                touchdown_burst,
                dt,
                self._visual_budget,
            )
        else:
            self._emit_carry = 0.0

        self._advance(dt, terrain_provider)
        if not self.particles:
            return
        particles = self._particle_buffer()
        if len(particles) > 0:
            self.renderer.render(particles, view_projection, COLORS["dust_debris"], particle_style=2)

    def _frame_dt(self, time_s: float) -> float:
        if self._last_time is None:
            self._last_time = time_s
            return 1.0 / 60.0

        raw_dt = time_s - self._last_time
        self._last_time = time_s
        if raw_dt < -1.0e-6 or raw_dt > 4.0:
            self.particles.clear()
            self._emit_carry = 0.0
            return 1.0 / 60.0
        return _clamp(raw_dt, 0.0, 0.18)

    def _emit(
        self,
        origin_local_m: np.ndarray,
        normal_local: np.ndarray,
        terrain_provider: CppTerrainProvider,
        source_radius_m: float,
        intensity: float,
        roughness: float,
        touchdown_burst: float,
        dt: float,
        visual_budget: float,
    ) -> None:
        if dt <= 0.0:
            return

        emission_rate = (32.0 + 210.0 * intensity + 120.0 * touchdown_burst + 55.0 * roughness) * visual_budget
        self._emit_carry += emission_rate * dt
        spawn_count = min(max(7, int(34 * visual_budget)), int(self._emit_carry))
        if spawn_count <= 0:
            return
        self._emit_carry -= float(spawn_count)

        tangent_a, tangent_b = _orthonormal_basis(normal_local)
        scale = float(self.config.world_scale)
        origin_surface = terrain_provider.surface_point_visual_from_local(
            float(origin_local_m[0]),
            float(origin_local_m[1]),
            lift_m=0.0,
        )
        for _ in range(spawn_count):
            angle = float(self.rng.uniform(0.0, math.tau))
            radial = _normalize_vector(math.cos(angle) * tangent_a + math.sin(angle) * tangent_b, tangent_a)
            tangent = _normalize_vector(math.cos(angle + math.pi * 0.5) * tangent_a + math.sin(angle + math.pi * 0.5) * tangent_b, tangent_b)
            start_radius_m = source_radius_m * float(self.rng.uniform(0.25, 1.20)) + float(self.rng.uniform(0.0, 2.6))
            x_m = float(origin_local_m[0]) + math.cos(angle) * start_radius_m
            z_m = float(origin_local_m[1]) + math.sin(angle) * start_radius_m
            lift_m = float(self.rng.uniform(0.05, 0.22))
            position = np.array(
                [
                    x_m * scale,
                    float(origin_surface[1]),
                    z_m * scale,
                ],
                dtype=np.float32,
            ) + normal_local * (lift_m * scale)

            outward_speed = float(self.rng.uniform(6.5, 23.0 + 12.0 * intensity))
            upward_speed = float(self.rng.uniform(1.6, 9.2 + 4.8 * roughness + 2.5 * touchdown_burst))
            tangent_speed = float(self.rng.uniform(-2.4, 2.4)) * (0.4 + intensity)
            velocity = (radial * outward_speed + normal_local * upward_speed + tangent * tangent_speed) * scale
            lifetime = float(self.rng.uniform(0.85, 2.75)) * (0.96 + 0.48 * intensity)
            size = float(self.rng.uniform(1.6, 5.4)) + 2.8 * roughness + 2.0 * touchdown_burst
            alpha = float(self.rng.uniform(0.72, 1.0))
            shade = float(self.rng.uniform(0.55, 1.22))
            self.particles.append(
                _DebrisParticle(
                    position=position.astype(np.float32),
                    velocity=velocity.astype(np.float32),
                    age=0.0,
                    lifetime=lifetime,
                    base_size_px=size,
                    alpha=alpha,
                    shade=shade,
                )
            )

        overflow = len(self.particles) - self._active_particle_limit
        if overflow > 0:
            del self.particles[:overflow]

    def _advance(self, dt: float, terrain_provider: CppTerrainProvider) -> None:
        if dt <= 0.0 or not self.particles:
            return

        scale = float(self.config.world_scale)
        gravity = np.array([0.0, -1.62 * scale, 0.0], dtype=np.float32)
        drag = math.exp(-0.38 * dt)
        alive: list[_DebrisParticle] = []
        for particle in self.particles:
            particle.age += dt
            if particle.age >= particle.lifetime:
                continue

            particle.velocity = (particle.velocity * drag + gravity * dt).astype(np.float32)
            particle.position = (particle.position + particle.velocity * dt).astype(np.float32)
            ground_y = 0.0
            if particle.age > 0.08 and float(particle.position[1]) <= ground_y + 0.018 * scale:
                particle.position[1] = ground_y + 0.060 * scale
                if float(particle.velocity[1]) < 0.0:
                    particle.velocity[1] = abs(float(particle.velocity[1])) * 0.28
                    particle.velocity[0] *= 0.62
                    particle.velocity[2] *= 0.62
                if particle.age > particle.lifetime * 0.82:
                    continue
            alive.append(particle)
        if len(alive) > self._active_particle_limit:
            alive = alive[-self._active_particle_limit:]
        self.particles = alive

    def _particle_buffer(self) -> np.ndarray:
        rows: list[tuple[float, float, float, float, float, float]] = []
        for particle in self.particles:
            life = _clamp(particle.age / max(particle.lifetime, 1.0e-6), 0.0, 1.0)
            alpha = particle.alpha * (1.0 - life) ** 0.32
            if alpha <= 0.025:
                continue
            size = particle.base_size_px * (1.0 - 0.34 * life) * (0.84 + 0.16 * self._visual_budget)
            rows.append(
                (
                    float(particle.position[0]),
                    float(particle.position[1]),
                    float(particle.position[2]),
                    float(size),
                    float(alpha),
                    float(particle.shade),
                )
            )
        if not rows:
            return np.empty((0, 6), dtype=np.float32)
        return np.asarray(rows, dtype=np.float32)


class EnginePlumeSystem:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig) -> None:
        self.config = config
        self.renderer = ParticleRenderer(ctx, initial_particle_capacity=512)
        self.rng = np.random.default_rng(98_417)
        self.particles: list[_EngineFlameParticle] = []
        self._last_time: float | None = None
        self._emit_carry = 0.0
        self._max_particles = 620
        self._active_particle_limit = self._max_particles
        self._visual_budget = 1.0
        self._render_core = True

    def render(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
        terrain_provider: CppTerrainProvider,
    ) -> None:
        time_s = _required_scalar_attr(telemetry, "time", "telemetry")
        dt = self._frame_dt(time_s)

        thrust_ratio = _clamp(
            _required_scalar_attr(telemetry, "main_engine_thrust_ratio", "telemetry"),
            0.0,
            1.0,
        )
        dust_intensity = _clamp(_required_scalar_attr(telemetry, "dust_intensity", "telemetry"), 0.0, 1.0)
        self._visual_budget = _near_surface_particle_budget(
            telemetry,
            dust_intensity,
            min_budget=0.24,
            start_m=11.0,
            full_m=1.2,
        )
        self._active_particle_limit = max(96, int(self._max_particles * self._visual_budget))
        self._render_core = self._visual_budget >= 0.72

        origin: np.ndarray | None = None
        plume_axis: np.ndarray | None = None
        if thrust_ratio > 0.01:
            nozzle_world = _required_vec3_attr(telemetry, "main_engine_nozzle", "telemetry")
            thrust_direction_world = _required_vec3_attr(
                telemetry,
                "main_engine_direction",
                "telemetry",
                dtype=np.float32,
            )
            origin = terrain_provider.world_point_to_visual(nozzle_world)
            # Telemetry direction is thrust on the lander; exhaust leaves the nozzle opposite it.
            plume_axis = _normalize_vector(
                world_vector_to_visual_local(-thrust_direction_world, self.config),
                np.array([0.0, -1.0, 0.0], dtype=np.float32),
            )
            self._emit(origin, plume_axis, thrust_ratio, dt)
        else:
            self._emit_carry = 0.0

        self._advance(dt, origin, plume_axis, thrust_ratio)

        if not self.particles:
            return

        outer_particles = self._particle_buffer(core=False)
        if len(outer_particles) > 0:
            self.renderer.render(
                outer_particles,
                view_projection,
                COLORS["engine_flame_outer"],
                additive=True,
            )

        if self._render_core:
            core_particles = self._particle_buffer(core=True)
            if len(core_particles) > 0:
                self.renderer.render(
                    core_particles,
                    view_projection,
                    COLORS["engine_flame_core"],
                    additive=True,
                )

    def _frame_dt(self, time_s: float) -> float:
        if self._last_time is None:
            self._last_time = time_s
            return 1.0 / 60.0

        raw_dt = time_s - self._last_time
        self._last_time = time_s
        if raw_dt < -1.0e-6 or raw_dt > 4.0:
            self.particles.clear()
            self._emit_carry = 0.0
            return 1.0 / 60.0

        return _clamp(raw_dt, 0.0, 0.18)

    def _emit(self, origin: np.ndarray, axis: np.ndarray, thrust_ratio: float, dt: float) -> None:
        if dt <= 0.0:
            return

        power = max(thrust_ratio, 0.085) ** 0.55
        emission_rate = (96.0 + 720.0 * power) * self._visual_budget
        self._emit_carry += emission_rate * dt
        spawn_count = min(max(8, int(82 * self._visual_budget)), int(self._emit_carry))
        if spawn_count <= 0:
            return
        self._emit_carry -= float(spawn_count)

        tangent_a, tangent_b = _orthonormal_basis(axis)
        scale = float(self.config.world_scale)

        for _ in range(spawn_count):
            angle = float(self.rng.uniform(0.0, math.tau))
            radial = math.cos(angle) * tangent_a + math.sin(angle) * tangent_b
            radial = _normalize_vector(radial, tangent_a)

            nozzle_radius_m = 0.07 + 0.18 * power
            start_radius_m = nozzle_radius_m * math.sqrt(float(self.rng.random()))
            start_offset_m = float(self.rng.uniform(0.0, 0.34 + 0.72 * power))
            position = origin + axis * (start_offset_m * scale) + radial * (start_radius_m * scale)

            axial_speed_mps = float(self.rng.uniform(34.0, 82.0 + 76.0 * power))
            lateral_speed_mps = axial_speed_mps * float(self.rng.uniform(0.010, 0.040 + 0.064 * power))
            swirl = (
                math.cos(angle + math.pi * 0.5) * tangent_a
                + math.sin(angle + math.pi * 0.5) * tangent_b
            )
            swirl_speed_mps = float(self.rng.uniform(-0.75, 0.75)) * (0.20 + 0.45 * power)
            velocity = (
                axis * axial_speed_mps
                + radial * lateral_speed_mps
                + swirl * swirl_speed_mps
            ) * scale

            lifetime = float(self.rng.uniform(0.075, 0.190)) * (0.90 + 0.62 * power)
            base_size = float(self.rng.uniform(4.8, 10.0)) + 15.5 * power
            alpha = float(self.rng.uniform(0.68, 1.0)) * (0.62 + 0.92 * power)
            shade = float(self.rng.uniform(0.88, 1.40))
            self.particles.append(
                _EngineFlameParticle(
                    position=position.astype(np.float32),
                    velocity=velocity.astype(np.float32),
                    age=0.0,
                    lifetime=lifetime,
                    base_size_px=base_size,
                    alpha=alpha,
                    shade=shade,
                )
            )

        overflow = len(self.particles) - self._active_particle_limit
        if overflow > 0:
            del self.particles[:overflow]

    def _advance(
        self,
        dt: float,
        origin: np.ndarray | None,
        axis: np.ndarray | None,
        thrust_ratio: float,
    ) -> None:
        if dt <= 0.0 or not self.particles:
            return

        drag = math.exp(-4.6 * dt)
        plume_origin = None if origin is None else np.asarray(origin, dtype=np.float32)
        plume_axis = None if axis is None else _normalize_vector(axis, np.array([0.0, -1.0, 0.0], dtype=np.float32))
        scale = float(self.config.world_scale)
        power = max(_clamp(float(thrust_ratio), 0.0, 1.0), 0.085) ** 0.55
        max_length_m = 3.2 + 8.6 * power
        alive: list[_EngineFlameParticle] = []
        for particle in self.particles:
            particle.age += dt
            if particle.age >= particle.lifetime:
                continue

            particle.position = (particle.position + particle.velocity * dt).astype(np.float32)
            particle.velocity = (particle.velocity * drag).astype(np.float32)

            if plume_origin is not None and plume_axis is not None:
                delta = particle.position - plume_origin
                axial_m = float(np.dot(delta, plume_axis)) / scale
                radial = delta - plume_axis * float(np.dot(delta, plume_axis))
                radial_m = float(np.linalg.norm(radial)) / scale
                max_radius_m = 0.50 + 0.58 * power + 0.105 * max(axial_m, 0.0)
                if axial_m < -0.35 or axial_m > max_length_m or radial_m > max_radius_m:
                    continue

            alive.append(particle)
        if len(alive) > self._active_particle_limit:
            alive = alive[-self._active_particle_limit:]
        self.particles = alive

    def _particle_buffer(self, *, core: bool) -> np.ndarray:
        rows: list[tuple[float, float, float, float, float, float]] = []
        for particle in self.particles:
            life = _clamp(particle.age / max(particle.lifetime, 1.0e-6), 0.0, 1.0)
            fade_in = _clamp(particle.age / 0.035, 0.0, 1.0)
            fade_out = (1.0 - life) ** 1.35
            alpha = particle.alpha * fade_in * fade_out
            if core:
                alpha *= (1.0 - life) ** 1.65
                size = particle.base_size_px * (0.42 + 0.30 * life)
                shade = min(1.65, particle.shade + 0.46)
            else:
                alpha *= 0.72
                size = particle.base_size_px * (0.68 + 0.62 * life)
                shade = particle.shade

            size *= 0.64 + 0.36 * self._visual_budget
            alpha *= 0.70 + 0.30 * self._visual_budget
            if alpha <= 0.006:
                continue

            rows.append(
                (
                    float(particle.position[0]),
                    float(particle.position[1]),
                    float(particle.position[2]),
                    float(size),
                    float(alpha),
                    float(shade),
                )
            )

        if not rows:
            return np.empty((0, 6), dtype=np.float32)
        return np.asarray(rows, dtype=np.float32)


class RcsPlumeSystem:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig) -> None:
        self.config = config
        self.renderer = ParticleRenderer(ctx, initial_particle_capacity=192)
        self.rng = np.random.default_rng(42_811)
        self.particles: list[_EngineFlameParticle] = []
        self._last_time: float | None = None
        self._emit_carry_by_jet: dict[int, float] = {}
        self._active_particle_limit = 260

    def render(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
        terrain_provider: CppTerrainProvider,
    ) -> None:
        time_s = _required_scalar_attr(telemetry, "time", "telemetry")
        dt = self._frame_dt(time_s)
        jets = _required_attr(telemetry, "rcs_jets", "telemetry")

        active_indices: set[int] = set()
        for index, jet in enumerate(jets):
            thrust_ratio = _clamp(
                _required_scalar_attr(jet, "thrust_ratio", "RCS jet"),
                0.0,
                1.0,
            )
            if not bool(_required_attr(jet, "active", "RCS jet")) or thrust_ratio <= 0.012:
                continue

            active_indices.add(index)
            origin = self._jet_visual_origin(telemetry, index, terrain_provider)
            thrust_direction_world = _required_vec3_attr(jet, "direction", "RCS jet", dtype=np.float32)
            exhaust_axis = _normalize_vector(
                world_vector_to_visual_local(-thrust_direction_world, self.config),
                np.array([1.0, 0.0, 0.0], dtype=np.float32),
            )
            self._emit(index, origin, exhaust_axis, thrust_ratio, dt)

        for index in list(self._emit_carry_by_jet):
            if index not in active_indices:
                self._emit_carry_by_jet.pop(index, None)

        self._advance(dt)

        if not self.particles:
            return

        outer_particles = self._particle_buffer(core=False)
        if len(outer_particles) > 0:
            self.renderer.render(
                outer_particles,
                view_projection,
                COLORS["rcs_flame_outer"],
                additive=True,
            )

        core_particles = self._particle_buffer(core=True)
        if len(core_particles) > 0:
            self.renderer.render(
                core_particles,
                view_projection,
                COLORS["rcs_flame_core"],
                additive=True,
            )

    def _frame_dt(self, time_s: float) -> float:
        if self._last_time is None:
            self._last_time = time_s
            return 1.0 / 60.0

        raw_dt = time_s - self._last_time
        self._last_time = time_s
        if raw_dt < -1.0e-6 or raw_dt > 4.0:
            self.particles.clear()
            self._emit_carry_by_jet.clear()
            return 1.0 / 60.0

        return _clamp(raw_dt, 0.0, 0.12)

    def _jet_visual_origin(
        self,
        telemetry: Any,
        index: int,
        terrain_provider: CppTerrainProvider,
    ) -> np.ndarray:
        nozzle_body = self._world_snapshot_nozzle_body_position(telemetry, index)
        rotation = np.asarray(
            _required_attr(telemetry, "rotation_matrix_row_major", "telemetry"),
            dtype=np.float64,
        ).reshape((3, 3))
        lander_position = _required_vec3_attr(telemetry, "position", "telemetry")
        nozzle_world = lander_position + rotation @ nozzle_body
        return terrain_provider.world_point_to_visual(nozzle_world)

    @staticmethod
    def _world_snapshot_nozzle_body_position(telemetry: Any, index: int) -> np.ndarray:
        snapshot = _required_attr(telemetry, "world_snapshot", "telemetry")
        objects = _required_attr(snapshot, "objects", "world_snapshot")

        target_name = f"rcs_nozzle_{index}"
        for obj in objects:
            if not bool(_required_attr(obj, "active", "world object")):
                continue
            kind_name = str(_required_attr(obj, "kind", "world object")).rsplit(".", 1)[-1]
            if kind_name != "Rocket":
                continue
            for primitive in _required_attr(obj, "geometry", "rocket world object"):
                if str(_required_attr(primitive, "name", "rocket geometry primitive")) != target_name:
                    continue
                transform = _required_attr(primitive, "transform", f"rocket geometry primitive {target_name}")
                if transform is None:
                    raise RuntimeError(f"RCS plume requires C++ transform for {target_name}.")
                position = np.asarray(
                    _required_attr(transform, "position", f"rocket geometry primitive {target_name}.transform"),
                    dtype=np.float64,
                )
                if position.shape == (3,) and np.isfinite(position).all():
                    return position
                raise RuntimeError(f"RCS plume requires finite C++ body position for {target_name}.")
        raise RuntimeError(f"RCS plume requires C++ world_snapshot geometry {target_name}.")

    def _emit(self, index: int, origin: np.ndarray, axis: np.ndarray, thrust_ratio: float, dt: float) -> None:
        if dt <= 0.0:
            return

        power = max(thrust_ratio, 0.070) ** 0.48
        carry = self._emit_carry_by_jet.get(index, 0.0) + (34.0 + 180.0 * power) * dt
        spawn_count = min(10, int(carry))
        if spawn_count <= 0:
            self._emit_carry_by_jet[index] = carry
            return
        self._emit_carry_by_jet[index] = carry - float(spawn_count)

        tangent_a, tangent_b = _orthonormal_basis(axis)
        scale = float(self.config.world_scale)
        for _ in range(spawn_count):
            angle = float(self.rng.uniform(0.0, math.tau))
            radial = math.cos(angle) * tangent_a + math.sin(angle) * tangent_b
            radial = _normalize_vector(radial, tangent_a)

            start_radius_m = float(self.rng.uniform(0.010, 0.040))
            start_offset_m = float(self.rng.uniform(0.030, 0.140 + 0.090 * power))
            position = origin + axis * (start_offset_m * scale) + radial * (start_radius_m * scale)

            axial_speed_mps = float(self.rng.uniform(9.0, 24.0 + 15.0 * power))
            lateral_speed_mps = axial_speed_mps * float(self.rng.uniform(0.025, 0.115))
            velocity = (axis * axial_speed_mps + radial * lateral_speed_mps) * scale

            lifetime = float(self.rng.uniform(0.045, 0.110)) * (0.86 + 0.40 * power)
            base_size = float(self.rng.uniform(2.4, 5.2)) + 4.3 * power
            alpha = float(self.rng.uniform(0.58, 1.0)) * (0.62 + 0.62 * power)
            shade = float(self.rng.uniform(0.84, 1.35))
            self.particles.append(
                _EngineFlameParticle(
                    position=position.astype(np.float32),
                    velocity=velocity.astype(np.float32),
                    age=0.0,
                    lifetime=lifetime,
                    base_size_px=base_size,
                    alpha=alpha,
                    shade=shade,
                )
            )

        overflow = len(self.particles) - self._active_particle_limit
        if overflow > 0:
            del self.particles[:overflow]

    def _advance(self, dt: float) -> None:
        if dt <= 0.0 or not self.particles:
            return

        drag = math.exp(-7.8 * dt)
        alive: list[_EngineFlameParticle] = []
        for particle in self.particles:
            particle.age += dt
            if particle.age >= particle.lifetime:
                continue

            particle.position = (particle.position + particle.velocity * dt).astype(np.float32)
            particle.velocity = (particle.velocity * drag).astype(np.float32)
            alive.append(particle)

        if len(alive) > self._active_particle_limit:
            alive = alive[-self._active_particle_limit:]
        self.particles = alive

    def _particle_buffer(self, *, core: bool) -> np.ndarray:
        rows: list[tuple[float, float, float, float, float, float]] = []
        for particle in self.particles:
            life = _clamp(particle.age / max(particle.lifetime, 1.0e-6), 0.0, 1.0)
            fade_in = _clamp(particle.age / 0.016, 0.0, 1.0)
            fade_out = (1.0 - life) ** 1.55
            alpha = particle.alpha * fade_in * fade_out
            if core:
                alpha *= (1.0 - life) ** 1.40
                size = particle.base_size_px * (0.40 + 0.26 * life)
                shade = min(1.7, particle.shade + 0.52)
            else:
                alpha *= 0.76
                size = particle.base_size_px * (0.72 + 0.48 * life)
                shade = particle.shade

            if alpha <= 0.008:
                continue
            rows.append(
                (
                    float(particle.position[0]),
                    float(particle.position[1]),
                    float(particle.position[2]),
                    float(size),
                    float(alpha),
                    float(shade),
                )
            )

        if not rows:
            return np.empty((0, 6), dtype=np.float32)
        return np.asarray(rows, dtype=np.float32)


class RockFieldRenderer:
    _landing_clear_radius_m = 32.0

    def __init__(self, ctx: moderngl.Context, config: RenderConfig, terrain_provider: CppTerrainProvider) -> None:
        self.config = config
        self.terrain_provider = terrain_provider
        vertices, indices = self._build_rock_mesh()
        self.mesh = Mesh(ctx, vertices, indices)

    def render(
        self,
        view_projection: np.ndarray,
        camera_position: np.ndarray,
        light_direction: np.ndarray | tuple[float, float, float] | None,
        shadow: ShadowRenderInfo | None,
    ) -> None:
        identity = np.eye(4, dtype=np.float32)
        self.mesh.render(
            identity,
            view_projection,
            COLORS["rock"],
            camera_position,
            material_id=5,
            light_direction=light_direction,
            light_mvp=shadow.light_view_projection if shadow is not None else None,
            shadow_map=shadow.texture if shadow is not None else None,
            shadows_enabled=shadow is not None,
            shadow_bias=shadow.bias if shadow is not None else 0.0,
            shadow_strength=shadow.strength * 0.65 if shadow is not None else 0.0,
        )

    def render_depth(self, view_projection: np.ndarray, depth_program: moderngl.Program) -> None:
        identity = np.eye(4, dtype=np.float32)
        self.mesh.render_depth(identity, view_projection, depth_program)

    def _build_rock_mesh(self) -> tuple[np.ndarray, np.ndarray]:
        rng = np.random.default_rng(88_307)
        vertices: list[tuple[float, float, float, float, float, float]] = []
        indices: list[int] = []

        for index in range(360):
            if index < 140:
                radius_m = float(rng.uniform(7.0, 65.0))
            else:
                radius_m = 7.0 + float(rng.random()) ** 0.72 * 185.0
            angle = float(rng.uniform(0.0, math.tau))
            x_m = math.cos(angle) * radius_m
            z_m = math.sin(angle) * radius_m

            if math.hypot(x_m, z_m) < self._landing_clear_radius_m:
                continue

            scale_pick = float(rng.random())
            if scale_pick < 0.72:
                rock_radius_m = float(rng.uniform(0.12, 0.42))
            elif scale_pick < 0.94:
                rock_radius_m = float(rng.uniform(0.42, 1.05))
            else:
                rock_radius_m = float(rng.uniform(1.05, 2.45))
            height_m = rock_radius_m * float(rng.uniform(0.34, 0.88))
            segments = 6 if rock_radius_m < 0.65 else 8
            self._append_rock(vertices, indices, x_m, z_m, rock_radius_m, height_m, segments, rng)

        if not vertices:
            return np.empty((0,), dtype=np.float32), np.empty((0,), dtype=np.uint32)
        return np.asarray(vertices, dtype=np.float32).reshape(-1), np.asarray(indices, dtype=np.uint32)

    def _append_rock(
        self,
        vertices: list[tuple[float, float, float, float, float, float]],
        indices: list[int],
        center_x_m: float,
        center_z_m: float,
        radius_m: float,
        height_m: float,
        segments: int,
        rng: np.random.Generator,
    ) -> None:
        start = len(vertices)
        phase = float(rng.uniform(0.0, math.tau))
        top_offset = np.array(
            [
                float(rng.uniform(-0.18, 0.18)) * radius_m,
                0.0,
                float(rng.uniform(-0.18, 0.18)) * radius_m,
            ],
            dtype=np.float32,
        )

        center_surface = self.terrain_provider.surface_point_visual_from_local(center_x_m, center_z_m, lift_m=0.02)
        normal = self.terrain_provider.normal_local(center_x_m, center_z_m).astype(np.float32)
        if float(np.linalg.norm(normal)) <= 1.0e-6:
            normal = np.array([0.0, 1.0, 0.0], dtype=np.float32)

        scale = float(self.config.world_scale)
        base_indices: list[int] = []
        mid_indices: list[int] = []
        for segment in range(segments):
            theta = math.tau * segment / float(segments)
            irregular = 0.74 + 0.26 * math.sin(theta * 3.0 + phase) + float(rng.uniform(-0.10, 0.10))
            local_radius_m = max(0.05, radius_m * irregular)
            dx_m = math.cos(theta) * local_radius_m
            dz_m = math.sin(theta) * local_radius_m

            base_point = self.terrain_provider.surface_point_visual_from_local(
                center_x_m + dx_m,
                center_z_m + dz_m,
                lift_m=0.018,
            )
            side_normal = _normalize_vector(
                np.array([dx_m * 0.65, max(height_m, 0.05), dz_m * 0.65], dtype=np.float32),
                normal,
            )
            base_indices.append(len(vertices))
            vertices.append(
                (
                    float(base_point[0]),
                    float(base_point[1]),
                    float(base_point[2]),
                    float(side_normal[0]),
                    float(side_normal[1]),
                    float(side_normal[2]),
                )
            )

            mid_point = center_surface + np.array(
                [dx_m * 0.55 * scale, height_m * 0.42 * scale, dz_m * 0.55 * scale],
                dtype=np.float32,
            )
            mid_normal = _normalize_vector(
                np.array([dx_m * 0.95, height_m * 0.72, dz_m * 0.95], dtype=np.float32),
                normal,
            )
            mid_indices.append(len(vertices))
            vertices.append(
                (
                    float(mid_point[0]),
                    float(mid_point[1]),
                    float(mid_point[2]),
                    float(mid_normal[0]),
                    float(mid_normal[1]),
                    float(mid_normal[2]),
                )
            )

        top_point = center_surface + np.array(
            [
                float(top_offset[0]) * scale,
                height_m * scale,
                float(top_offset[2]) * scale,
            ],
            dtype=np.float32,
        )
        top_index = len(vertices)
        vertices.append(
            (
                float(top_point[0]),
                float(top_point[1]),
                float(top_point[2]),
                float(normal[0]),
                float(normal[1]),
                float(normal[2]),
            )
        )

        for segment in range(segments):
            next_segment = (segment + 1) % segments
            a = base_indices[segment]
            b = base_indices[next_segment]
            c = mid_indices[segment]
            d = mid_indices[next_segment]
            indices.extend([a, c, b, b, c, d])
            indices.extend([c, top_index, d])

        if len(vertices) == start:
            return


@dataclass
class _TerrainChunk:
    mesh: Mesh
    key: tuple[int, int]
    center_x_m: float
    center_z_m: float
    size_m: float
    resolution: int
    last_used_frame: int


class TerrainLodRenderer:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig, terrain_provider: CppTerrainProvider) -> None:
        self.ctx = ctx
        self.config = config
        self.terrain_provider = terrain_provider
        self._frame_index = 0
        self.mid_chunks: dict[tuple[int, int], _TerrainChunk] = {}
        self.near_chunks: dict[tuple[int, int], _TerrainChunk] = {}

        patch_radius_m = float(terrain_provider.patch_radius_m)
        if patch_radius_m <= 0.0:
            raise RuntimeError("Scene requires terrain patch radius from the C++ simulation config.")

        far_vertices, far_indices = terrain_provider.mesh_patch_visual(
            0.0,
            0.0,
            patch_radius_m * 2.0,
            int(config.surface_divisions),
            exclude_center_size_m=4_800.0,
        )
        self.far_surface = Mesh(ctx, far_vertices, far_indices)

        touchdown_vertices, touchdown_indices = terrain_provider.mesh_patch_visual(
            0.0,
            0.0,
            168.0,
            192,
            lift_m=0.0,
        )
        self.touchdown_surface = Mesh(ctx, touchdown_vertices, touchdown_indices)

    def update(self, telemetry: Any) -> None:
        self._frame_index += 1
        target_center = (0.0, 0.0)

        mid_centers: list[tuple[float, float]] = [target_center]
        self._sync_chunks(
            self.mid_chunks,
            mid_centers,
            chunk_size_m=4_800.0,
            half_extent=0,
            resolution=28,
            lift_m=0.0,
            max_chunks=4,
            max_new_chunks=1,
            exclude_center_size_m=520.0,
        )

        near_centers: list[tuple[float, float]] = [target_center]
        self._sync_chunks(
            self.near_chunks,
            near_centers,
            chunk_size_m=520.0,
            half_extent=0,
            resolution=28,
            lift_m=0.0,
            max_chunks=10,
            max_new_chunks=1,
            exclude_center_size_m=168.0,
        )

    def render(
        self,
        view_projection: np.ndarray,
        camera_position: np.ndarray,
        light_direction: np.ndarray | tuple[float, float, float] | None,
        shadow: ShadowRenderInfo | None,
        *,
        near_surface_shadow: ShadowRenderInfo | None,
    ) -> None:
        previous_polygon_offset = self._apply_depth_bias()
        try:
            self._render_surface_layers(
                view_projection,
                camera_position,
                light_direction,
                shadow,
                near_surface_shadow=near_surface_shadow,
            )
        finally:
            self._restore_depth_bias(previous_polygon_offset)

    def _render_surface_layers(
        self,
        view_projection: np.ndarray,
        camera_position: np.ndarray,
        light_direction: np.ndarray | tuple[float, float, float] | None,
        shadow: ShadowRenderInfo | None,
        *,
        near_surface_shadow: ShadowRenderInfo | None,
    ) -> None:
        identity = np.eye(4, dtype=np.float32)
        self.far_surface.render(
            identity,
            view_projection,
            COLORS["surface"],
            camera_position,
            material_id=1,
            light_direction=light_direction,
        )
        for chunk in self.mid_chunks.values():
            chunk.mesh.render(
                identity,
                view_projection,
                COLORS["surface"],
                camera_position,
                material_id=1,
                light_direction=light_direction,
            )
        for chunk in self.near_chunks.values():
            chunk.mesh.render(
                identity,
                view_projection,
                COLORS["surface"],
                camera_position,
                material_id=1,
                light_direction=light_direction,
                light_mvp=near_surface_shadow.light_view_projection if near_surface_shadow is not None else None,
                shadow_map=near_surface_shadow.texture if near_surface_shadow is not None else None,
                shadows_enabled=near_surface_shadow is not None,
                shadow_bias=near_surface_shadow.bias if near_surface_shadow is not None else 0.0,
                shadow_strength=near_surface_shadow.strength if near_surface_shadow is not None else 0.0,
            )
        self.touchdown_surface.render(
            identity,
            view_projection,
            COLORS["surface"],
            camera_position,
            material_id=1,
            light_direction=light_direction,
            light_mvp=shadow.light_view_projection if shadow is not None else None,
            shadow_map=shadow.texture if shadow is not None else None,
            shadows_enabled=shadow is not None,
            shadow_bias=shadow.bias if shadow is not None else 0.0,
            shadow_strength=shadow.strength if shadow is not None else 0.0,
        )

    def _apply_depth_bias(self) -> tuple[float, float] | None:
        if not hasattr(self.ctx, "polygon_offset"):
            return None

        previous = tuple(float(value) for value in self.ctx.polygon_offset)
        self.ctx.polygon_offset = (
            float(self.config.terrain_depth_bias_factor),
            float(self.config.terrain_depth_bias_units),
        )
        return previous

    def _restore_depth_bias(self, previous_polygon_offset: tuple[float, float] | None) -> None:
        if previous_polygon_offset is not None:
            self.ctx.polygon_offset = previous_polygon_offset

    def render_depth(self, view_projection: np.ndarray, depth_program: moderngl.Program) -> None:
        identity = np.eye(4, dtype=np.float32)
        self.far_surface.render_depth(identity, view_projection, depth_program)
        for chunk in self.mid_chunks.values():
            chunk.mesh.render_depth(identity, view_projection, depth_program)
        for chunk in self.near_chunks.values():
            chunk.mesh.render_depth(identity, view_projection, depth_program)
        self.touchdown_surface.render_depth(identity, view_projection, depth_program)

    def _sync_chunks(
        self,
        chunks: dict[tuple[int, int], _TerrainChunk],
        centers: list[tuple[float, float]],
        *,
        chunk_size_m: float,
        half_extent: int,
        resolution: int,
        lift_m: float,
        max_chunks: int,
        max_new_chunks: int | None = None,
        exclude_center_size_m: float = 0.0,
    ) -> None:
        active_keys: set[tuple[int, int]] = set()
        created_chunks = 0
        for center_x_m, center_z_m in centers:
            base_x = math.floor((center_x_m + chunk_size_m * 0.5) / chunk_size_m)
            base_z = math.floor((center_z_m + chunk_size_m * 0.5) / chunk_size_m)
            for dz in range(-half_extent, half_extent + 1):
                for dx in range(-half_extent, half_extent + 1):
                    key = (base_x + dx, base_z + dz)
                    active_keys.add(key)
                    chunk = chunks.get(key)
                    if chunk is None:
                        if max_new_chunks is not None and created_chunks >= max_new_chunks:
                            continue
                        chunks[key] = self._make_chunk(
                            key,
                            chunk_size_m,
                            resolution,
                            lift_m,
                            exclude_center_size_m,
                        )
                        created_chunks += 1
                    chunks[key].last_used_frame = self._frame_index

        stale_keys = [key for key, chunk in chunks.items() if key not in active_keys and chunk.last_used_frame < self._frame_index]
        for key in stale_keys:
            self._release_chunk(chunks.pop(key))

        effective_max_chunks = max(max_chunks, len(active_keys))
        if len(chunks) <= effective_max_chunks:
            return

        inactive_chunks = [
            (key, chunk)
            for key, chunk in chunks.items()
            if key not in active_keys
        ]
        ordered = sorted(inactive_chunks, key=lambda item: item[1].last_used_frame)
        for key, chunk in ordered[:len(chunks) - effective_max_chunks]:
            self._release_chunk(chunk)
            chunks.pop(key, None)

    def _make_chunk(
        self,
        key: tuple[int, int],
        chunk_size_m: float,
        resolution: int,
        lift_m: float,
        exclude_center_size_m: float,
    ) -> _TerrainChunk:
        center_x_m = float(key[0]) * chunk_size_m
        center_z_m = float(key[1]) * chunk_size_m
        vertices, indices = self.terrain_provider.mesh_patch_visual(
            center_x_m,
            center_z_m,
            chunk_size_m,
            resolution,
            lift_m=lift_m,
            exclude_center_size_m=exclude_center_size_m,
        )
        return _TerrainChunk(
            mesh=Mesh(self.ctx, vertices, indices),
            key=key,
            center_x_m=center_x_m,
            center_z_m=center_z_m,
            size_m=chunk_size_m,
            resolution=resolution,
            last_used_frame=self._frame_index,
        )

    @staticmethod
    def _release_chunk(chunk: _TerrainChunk) -> None:
        for resource_name in ("vao", "vbo", "ibo"):
            resource = getattr(chunk.mesh, resource_name, None)
            if resource is not None and hasattr(resource, "release"):
                resource.release()


class Scene:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig, terrain_provider: CppTerrainProvider) -> None:
        self.ctx = ctx
        self.config = config
        self.terrain_provider = terrain_provider
        self.camera_position = np.array([0.0, 80.0, 150.0], dtype=np.float32)

        self.terrain_lod = TerrainLodRenderer(ctx, config, terrain_provider)
        self.rock_field = RockFieldRenderer(ctx, config, terrain_provider)
        self.dust_sheet = DustSheetSystem(ctx, config)
        self.dust_billow = DustBillowSystem(ctx, config)
        self.engine_debris = EngineDebrisSystem(ctx, config)
        self.engine_plume = EnginePlumeSystem(ctx, config)
        self.rcs_plume = RcsPlumeSystem(ctx, config)
        self.shadow_map = ShadowMap(ctx, config) if bool(config.enable_shadows) else None

        self.world_renderer = WorldObjectRenderer(ctx, config)
        self.target_lines = DynamicLineRenderer(ctx)

        self._target_cache_key: tuple[float, float, float] | None = None
        self._target_circle_cache: list[np.ndarray] = []
        self._target_cross_cache: np.ndarray | None = None

    def set_camera_position(self, eye: np.ndarray) -> None:
        self.camera_position = np.array(eye, dtype=np.float32)

    def render(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
        camera_relative_view_projection: np.ndarray | None = None,
        light_direction: np.ndarray | tuple[float, float, float] | None = None,
        *,
        frame_dt: float = 0.0,
        show_target_marker: bool = True,
    ) -> None:
        self.terrain_lod.update(telemetry)
        shadow = self._build_shadow_map(telemetry, light_direction)
        altitude_m = max(0.0, _required_scalar_attr(telemetry, "altitude", "telemetry"))
        near_surface_shadow = shadow if altitude_m > 45.0 else None
        self.terrain_lod.render(
            view_projection,
            self.camera_position,
            light_direction=light_direction,
            shadow=shadow,
            near_surface_shadow=near_surface_shadow,
        )
        self.rock_field.render(view_projection, self.camera_position, light_direction, shadow)

        self._render_dust(telemetry, view_projection, light_direction, frame_dt)
        self.dust_billow.render(
            telemetry,
            view_projection,
            self.terrain_provider,
            frame_dt=frame_dt,
        )
        self.engine_debris.render(telemetry, view_projection, self.terrain_provider)

        if show_target_marker and not bool(_required_attr(telemetry, "touchdown", "telemetry")):
            target_world = _required_vec3_attr(telemetry, "target", "telemetry")
            self._render_target_marker(target_world, view_projection)

        self.world_renderer.render_landers(
            _required_attr(telemetry, "world_snapshot", "telemetry"),
            view_projection,
            self.camera_position,
            light_direction,
            camera_relative_view_projection=camera_relative_view_projection,
            shadow=shadow,
        )
        self._render_rcs_plumes(telemetry, view_projection)
        self._render_engine_plume(telemetry, view_projection)

    def _build_shadow_map(
        self,
        telemetry: Any,
        light_direction: np.ndarray | tuple[float, float, float] | None,
    ) -> ShadowRenderInfo | None:
        if self.shadow_map is None:
            return None

        altitude_m = max(0.0, _required_scalar_attr(telemetry, "altitude", "telemetry"))
        max_altitude_m = max(0.0, float(self.config.shadow_max_altitude_m))
        if altitude_m > max_altitude_m:
            return None
        dust_intensity = _clamp(_required_scalar_attr(telemetry, "dust_intensity", "telemetry"), 0.0, 1.0)
        clearance_m = _clearance_altitude_m(telemetry)
        if clearance_m < 28.0:
            return None
        if clearance_m < 60.0 and dust_intensity > 0.04:
            return None

        light = np.asarray(light_direction, dtype=np.float32)
        if light.shape != (3,) or not np.isfinite(light).all() or float(np.linalg.norm(light)) <= 1.0e-9:
            raise RuntimeError("Shadow mapping requires a finite non-zero Sun light direction.")
        light = (light / float(np.linalg.norm(light))).astype(np.float32)

        world_snapshot = _required_attr(telemetry, "world_snapshot", "telemetry")
        center = self._shadow_center_visual(telemetry, altitude_m)
        focus_points = self._shadow_focus_points(world_snapshot, center, light)
        try:
            light_view_projection, texel_size_m = self.shadow_map.build_light_view_projection(
                center,
                light,
                self.config,
                focus_points_visual=focus_points,
            )
        except ShadowVolumeUnavailable:
            return None
        return self.shadow_map.render(
            light_view_projection,
            lambda depth_program, light_vp: self._render_shadow_depth(world_snapshot, depth_program, light_vp),
            bias=float(self.config.shadow_bias),
            strength=float(self.config.shadow_strength),
            texel_size_m=texel_size_m,
        )

    def _shadow_center_visual(self, telemetry: Any, altitude_m: float) -> np.ndarray:
        position_world = _required_vec3_attr(telemetry, "position", "telemetry")
        local_position_m = world_to_visual_local(position_world, self.config)
        ground = self.terrain_provider.surface_point_visual_from_local(
            float(local_position_m[0]),
            float(local_position_m[2]),
            lift_m=0.0,
        )
        center = np.asarray(ground, dtype=np.float32)
        center[1] += _meters_to_visual(min(altitude_m, float(self.config.shadow_max_altitude_m)) * 0.5, self.config)
        return center

    def _shadow_focus_points(
        self,
        world_snapshot: Any,
        center: np.ndarray,
        light: np.ndarray,
    ) -> np.ndarray:
        caster_points = self.world_renderer.shadow_caster_points(world_snapshot)
        caster_bounds = self._shadow_bounds_points(caster_points)
        receiver_points = self._shadow_receiver_points(caster_bounds, light)
        focus_points = np.vstack(
            [
                caster_bounds,
                receiver_points,
                np.asarray(center, dtype=np.float32).reshape((1, 3)),
            ]
        ).astype(np.float32)
        if focus_points.ndim != 2 or focus_points.shape[1] != 3 or not np.isfinite(focus_points).all():
            raise RuntimeError("Shadow mapping requires finite C++ geometry focus points.")
        return focus_points

    def _shadow_bounds_points(self, points: np.ndarray) -> np.ndarray:
        values = np.asarray(points, dtype=np.float32)
        if values.ndim != 2 or values.shape[1] != 3 or len(values) == 0 or not np.isfinite(values).all():
            raise RuntimeError("Shadow mapping requires finite C++ geometry bounds points.")

        minimum = values.min(axis=0)
        maximum = values.max(axis=0)
        return np.array(
            [
                [minimum[0], minimum[1], minimum[2]],
                [minimum[0], minimum[1], maximum[2]],
                [minimum[0], maximum[1], minimum[2]],
                [minimum[0], maximum[1], maximum[2]],
                [maximum[0], minimum[1], minimum[2]],
                [maximum[0], minimum[1], maximum[2]],
                [maximum[0], maximum[1], minimum[2]],
                [maximum[0], maximum[1], maximum[2]],
            ],
            dtype=np.float32,
        )

    def _shadow_receiver_points(self, caster_points: np.ndarray, light: np.ndarray) -> np.ndarray:
        points = np.asarray(caster_points, dtype=np.float32)
        if points.ndim != 2 or points.shape[1] != 3 or len(points) == 0 or not np.isfinite(points).all():
            raise RuntimeError("Shadow mapping requires finite C++ rocket caster points.")

        light_dir = np.asarray(light, dtype=np.float32)
        light_length = float(np.linalg.norm(light_dir))
        if light_dir.shape != (3,) or not np.isfinite(light_dir).all() or light_length <= 1.0e-9:
            raise RuntimeError("Shadow mapping requires a finite non-zero Sun direction.")

        travel = (-light_dir / light_length).astype(np.float32)
        if float(travel[1]) >= -1.0e-6:
            raise RuntimeError("Shadow mapping requires Sun rays that intersect the local C++ terrain.")

        tolerance = max(1.0e-5, _meters_to_visual(0.01, self.config))
        receivers: list[np.ndarray] = []
        for point in points:
            ground_y = self.terrain_provider.height_visual(float(point[0]), float(point[2]))
            t = (ground_y - float(point[1])) / float(travel[1])
            if not np.isfinite(t) or t < 0.0:
                continue

            for _ in range(6):
                hit_x = float(point[0] + travel[0] * t)
                hit_z = float(point[2] + travel[2] * t)
                ground_y = self.terrain_provider.height_visual(hit_x, hit_z)
                next_t = (ground_y - float(point[1])) / float(travel[1])
                if not np.isfinite(next_t) or next_t < 0.0:
                    t = float("nan")
                    break
                if abs(next_t - t) <= tolerance:
                    t = next_t
                    break
                t = next_t

            if not np.isfinite(t) or t < 0.0:
                continue

            hit = (point + travel * t).astype(np.float32)
            hit[1] = self.terrain_provider.height_visual(float(hit[0]), float(hit[2]))
            if np.isfinite(hit).all():
                receivers.append(hit)

        if not receivers:
            raise RuntimeError("Shadow mapping could not project C++ rocket geometry onto the C++ terrain.")

        return np.asarray(receivers, dtype=np.float32)

    def _render_shadow_depth(
        self,
        world_snapshot: Any,
        depth_program: moderngl.Program,
        light_view_projection: np.ndarray,
    ) -> bool:
        rendered = self.world_renderer.render_landers_depth(
            world_snapshot,
            light_view_projection,
            depth_program,
        )

        if bool(self.config.terrain_self_shadow):
            self.terrain_lod.render_depth(light_view_projection, depth_program)
            self.rock_field.render_depth(light_view_projection, depth_program)

        return rendered

    def _cache_key(self, target_world: np.ndarray, radius: float) -> tuple[float, float, float]:
        local = world_to_visual_local(target_world, self.config)
        return (round(float(local[0]), 3), round(float(local[2]), 3), round(float(radius), 3))

    def _ensure_target_cache(self, target_world: np.ndarray) -> None:
        r0 = float(self.config.target_radius_m) * 1.20
        r1 = float(self.config.target_radius_m) * 1.75
        key = self._cache_key(target_world, r1)
        if self._target_cache_key == key:
            return

        self._target_circle_cache = [
            _surface_circle_points(target_world, r0, self.config, self.terrain_provider, 96),
            _surface_circle_points(target_world, r1, self.config, self.terrain_provider, 128),
        ]

        cross: list[np.ndarray] = []
        target_local = world_to_visual_local(target_world, self.config)
        for angle in [0.0, math.pi * 0.5]:
            dx = math.cos(angle) * r1
            dz = math.sin(angle) * r1
            cross.append(
                _surface_point_from_local_xz(
                    float(target_local[0] + dx),
                    float(target_local[2] + dz),
                    self.config,
                    self.terrain_provider,
                    lift_m=2.5,
                )
            )
            cross.append(
                _surface_point_from_local_xz(
                    float(target_local[0] - dx),
                    float(target_local[2] - dz),
                    self.config,
                    self.terrain_provider,
                    lift_m=2.5,
                )
            )

        self._target_cross_cache = np.array(cross, dtype=np.float32)
        self._target_cache_key = key

    def _render_target_marker(self, target_world: np.ndarray, view_projection: np.ndarray) -> None:
        self._ensure_target_cache(target_world)
        for circle in self._target_circle_cache:
            self.target_lines.render(circle, view_projection, COLORS["target"], moderngl.LINE_STRIP)
        if self._target_cross_cache is not None:
            self.target_lines.render(self._target_cross_cache, view_projection, COLORS["target"], moderngl.LINES)

    def _render_dust(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
        light_direction: np.ndarray | tuple[float, float, float] | None,
        frame_dt: float,
    ) -> None:
        del light_direction
        self.dust_sheet.render(
            telemetry,
            view_projection,
            self.terrain_provider,
            frame_dt=frame_dt,
        )

    def _render_rcs_plumes(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
    ) -> None:
        self.rcs_plume.render(telemetry, view_projection, self.terrain_provider)

    def _render_engine_plume(
        self,
        telemetry: Any,
        view_projection: np.ndarray,
    ) -> None:
        self.engine_plume.render(telemetry, view_projection, self.terrain_provider)
