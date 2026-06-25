from __future__ import annotations

from dataclasses import replace
from typing import Any

import numpy as np

from .config import RenderConfig


def _frame_vector(telemetry: Any, name: str) -> tuple[float, float, float]:
    value = np.asarray(getattr(telemetry, name), dtype=np.float64)
    if value.shape != (3,) or not np.isfinite(value).all():
        raise ValueError(f"Telemetry field {name} must be a finite 3-vector.")
    return (float(value[0]), float(value[1]), float(value[2]))


def _config_frame_vector(config: Any, name: str) -> np.ndarray:
    value = getattr(config, name, None)
    if value is None:
        raise RuntimeError(f"RenderConfig requires C++ telemetry field {name}.")
    vector = np.asarray(value, dtype=np.float64)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise RuntimeError(f"RenderConfig field {name} must be a finite 3-vector from C++ telemetry.")
    return vector


def _config_world_scale(config: Any) -> float:
    if not hasattr(config, "world_scale"):
        raise RuntimeError("RenderConfig requires explicit world_scale.")
    scale = float(getattr(config, "world_scale"))
    if not np.isfinite(scale) or scale <= 0.0:
        raise RuntimeError("RenderConfig world_scale must be finite and positive.")
    return scale


def _normalize_required(value: np.ndarray, name: str) -> np.ndarray:
    length = float(np.linalg.norm(value))
    if length <= 1.0e-9 or not np.isfinite(value).all():
        raise ValueError(f"C++ terrain vector {name} must be finite and non-zero.")
    return value / length


def _terrain_patch_radius_m(simulation_config: Any) -> float:
    if simulation_config is None or not hasattr(simulation_config, "terrain_patch_radius"):
        raise RuntimeError("Visual terrain requires C++ terrain_patch_radius.")

    patch_radius = float(getattr(simulation_config, "terrain_patch_radius"))
    if not np.isfinite(patch_radius) or patch_radius <= 0.0:
        raise RuntimeError("C++ terrain_patch_radius must be finite and positive.")
    return patch_radius


def visual_config_for_telemetry(config: RenderConfig, telemetry: Any, simulation_config: Any) -> RenderConfig:
    updates: dict[str, Any] = {
        "visual_origin_world": _frame_vector(telemetry, "visual_origin_world"),
        "visual_east_world": _frame_vector(telemetry, "visual_east_world"),
        "visual_up_world": _frame_vector(telemetry, "visual_up_world"),
        "visual_north_world": _frame_vector(telemetry, "visual_north_world"),
    }

    _terrain_patch_radius_m(simulation_config)

    return replace(
        config,
        **updates,
    )


def world_to_visual_local(point: Any, config: RenderConfig) -> np.ndarray:
    value = np.array(point, dtype=np.float64)
    origin = _config_frame_vector(config, "visual_origin_world")
    east = _config_frame_vector(config, "visual_east_world")
    up = _config_frame_vector(config, "visual_up_world")
    north = _config_frame_vector(config, "visual_north_world")
    delta = value - origin
    return np.array(
        [
            np.dot(delta, east),
            np.dot(delta, up),
            np.dot(delta, north),
        ],
        dtype=np.float32,
    )


def world_vector_to_visual_local(vector: Any, config: RenderConfig) -> np.ndarray:
    value = np.array(vector, dtype=np.float64)
    east = _config_frame_vector(config, "visual_east_world")
    up = _config_frame_vector(config, "visual_up_world")
    north = _config_frame_vector(config, "visual_north_world")
    return np.array(
        [
            np.dot(value, east),
            np.dot(value, up),
            np.dot(value, north),
        ],
        dtype=np.float32,
    )


def world_to_visual_linear_matrix(config: RenderConfig) -> np.ndarray:
    return np.array(
        [
            _config_frame_vector(config, "visual_east_world"),
            _config_frame_vector(config, "visual_up_world"),
            _config_frame_vector(config, "visual_north_world"),
        ],
        dtype=np.float32,
    )


def world_point_to_visual(point: Any, config: Any) -> np.ndarray:
    scale = _config_world_scale(config)
    return (world_to_visual_local(point, config) * scale).astype(np.float32)


def world_points_to_visual(points: Any, config: Any) -> np.ndarray:
    if len(points) == 0:
        return np.empty((0, 3), dtype=np.float32)
    return np.array([world_point_to_visual(point, config) for point in points], dtype=np.float32)


class CppTerrainProvider:
    """Visual adapter over the C++ local terrain API."""

    def __init__(self, simulation: Any, config: Any, simulation_config: Any) -> None:
        self.simulation = simulation
        self.config = config
        self._patch_radius_m = _terrain_patch_radius_m(simulation_config)
        if not hasattr(simulation, "terrain_height_local"):
            raise RuntimeError("CppTerrainProvider requires terrain_height_local().")
        if not hasattr(simulation, "terrain_normal_local"):
            raise RuntimeError("CppTerrainProvider requires terrain_normal_local().")
        if not hasattr(simulation, "terrain_patch_local"):
            raise RuntimeError("CppTerrainProvider requires terrain_patch_local().")

    @property
    def world_scale(self) -> float:
        return _config_world_scale(self.config)

    @property
    def patch_radius_m(self) -> float:
        return self._patch_radius_m

    def height_local(self, east_m: float, north_m: float) -> float:
        return float(self.simulation.terrain_height_local(float(east_m), float(north_m)))

    def normal_local(self, east_m: float, north_m: float) -> np.ndarray:
        normal = np.array(self.simulation.terrain_normal_local(float(east_m), float(north_m)), dtype=np.float32)
        return _normalize_required(normal, "terrain_normal_local")

    def height_visual(self, x_visual: float, z_visual: float) -> float:
        scale = self.world_scale
        return self.height_local(float(x_visual) / scale, float(z_visual) / scale) * scale

    def normal_visual(self, x_visual: float, z_visual: float) -> np.ndarray:
        scale = self.world_scale
        return self.normal_local(float(x_visual) / scale, float(z_visual) / scale)

    def world_point_to_visual(self, point: Any) -> np.ndarray:
        return world_point_to_visual(point, self.config)

    def surface_point_visual_from_local(self, east_m: float, north_m: float, lift_m: float = 0.0) -> np.ndarray:
        scale = self.world_scale
        y_world = self.height_local(east_m, north_m)
        point = np.array([float(east_m) * scale, y_world * scale, float(north_m) * scale], dtype=np.float32)
        normal = self.normal_local(east_m, north_m)
        return (point + normal * float(lift_m) * scale).astype(np.float32)

    def mesh_patch_visual(
        self,
        center_east_m: float,
        center_north_m: float,
        size_m: float,
        resolution: int,
        *,
        lift_m: float = 0.0,
        exclude_center_size_m: float = 0.0,
    ) -> tuple[np.ndarray, np.ndarray]:
        patch = self.simulation.terrain_patch_local(
            float(center_east_m),
            float(center_north_m),
            float(size_m),
            int(resolution),
        )

        positions = np.asarray(patch["positions"], dtype=np.float32)
        normals = np.asarray(patch["normals"], dtype=np.float32)
        indices = np.asarray(patch["indices"], dtype=np.uint32)

        if positions.ndim != 2 or positions.shape[1] != 3:
            raise RuntimeError("C++ terrain patch positions must be an Nx3 array.")
        if normals.shape != positions.shape:
            raise RuntimeError("C++ terrain patch normals must match positions.")
        if indices.ndim != 1:
            raise RuntimeError("C++ terrain patch indices must be a flat array.")
        if not np.isfinite(positions).all() or not np.isfinite(normals).all():
            raise RuntimeError("C++ terrain patch returned non-finite geometry.")
        if len(indices) > 0 and int(indices.max()) >= len(positions):
            raise RuntimeError("C++ terrain patch returned an out-of-range index.")
        if exclude_center_size_m < 0.0:
            raise RuntimeError("Visual terrain center exclusion size must be non-negative.")

        if exclude_center_size_m > 0.0 and len(indices) > 0:
            half_size = float(exclude_center_size_m) * 0.5
            triangles = indices.reshape((-1, 3))
            triangle_positions = positions[triangles]
            local_x = triangle_positions[:, :, 0] - float(center_east_m)
            local_z = triangle_positions[:, :, 2] - float(center_north_m)
            inside_hole = (np.abs(local_x) <= half_size) & (np.abs(local_z) <= half_size)
            keep = ~np.all(inside_hole, axis=1)
            indices = triangles[keep].reshape(-1).astype(np.uint32)

        normal_lengths = np.linalg.norm(normals, axis=1)
        if not np.all(np.abs(normal_lengths - 1.0) < 1.0e-3):
            raise RuntimeError("C++ terrain patch normals must be normalized.")

        scale = self.world_scale
        if lift_m != 0.0:
            positions = positions + normals * float(lift_m)
        vertices = np.empty((positions.shape[0], 6), dtype=np.float32)
        vertices[:, 0:3] = positions * scale
        vertices[:, 3:6] = normals
        return vertices.reshape(-1), indices
