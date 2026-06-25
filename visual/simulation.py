from __future__ import annotations

import importlib
import math
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any

import numpy as np


SCENARIOS = {
    "near-orbital",
}


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def _add_default_build_paths() -> None:
    root = _repo_root()

    candidates: list[str] = []
    for relative in (
        Path("build") / "python" / "Release",
        Path("build") / "python",
        Path("build") / "release" / "python",
    ):
        candidate = root / relative
        if candidate.exists():
            candidates.append(str(candidate))

    for candidate in reversed(candidates):
        while candidate in sys.path:
            sys.path.remove(candidate)
        sys.path.insert(0, candidate)


def load_core() -> ModuleType:
    _add_default_build_paths()
    return importlib.import_module("_lunar_lander")


def make_config_for_scenario(core: ModuleType, scenario_name: str):
    if scenario_name == "near-orbital":
        return core.make_near_orbital_config()

    raise ValueError(f"Unknown scenario: {scenario_name}")


class SimulationClient:
    def __init__(
        self,
        scenario_name: str = "near-orbital",
        time_step: float | None = None,
    ) -> None:
        if scenario_name not in SCENARIOS:
            raise ValueError(f"Unknown scenario: {scenario_name}")

        self.scenario_name = scenario_name
        self.core = load_core()
        self.config = make_config_for_scenario(self.core, scenario_name)

        if time_step is not None:
            self.config.time_step = max(1.0e-6, float(time_step))

        self.simulation = self.core.Simulation(self.config)

    def reset(self):
        self.simulation.reset()
        return self.simulation.telemetry()

    def step(self):
        return self.simulation.step()

    def step_physics(self) -> None:
        self.simulation.step_physics()

    def step_physics_steps(self, steps: int) -> None:
        self.simulation.step_physics_steps(max(0, int(steps)))

    def telemetry(self):
        return self.simulation.telemetry()

    def time(self) -> float:
        return float(self.simulation.time())

    def time_step(self) -> float:
        return float(self.simulation.time_step())

    def is_terminal(self) -> bool:
        return bool(self.simulation.is_terminal())

    def terrain_height_local(self, east_m: float, north_m: float) -> float:
        return float(self.simulation.terrain_height_local(float(east_m), float(north_m)))

    def terrain_normal_local(self, east_m: float, north_m: float):
        return self.simulation.terrain_normal_local(float(east_m), float(north_m))

    def terrain_patch_local(self, center_east_m: float, center_north_m: float, size_m: float, resolution: int):
        return self.simulation.terrain_patch_local(
            float(center_east_m),
            float(center_north_m),
            float(size_m),
            int(resolution),
        )


_SCALAR_FIELDS = (
    "time",
    "mass",
    "dry_mass",
    "fuel_mass",
    "fuel_fraction",
    "main_engine_thrust",
    "main_engine_thrust_ratio",
    "desired_main_engine_thrust",
    "desired_main_engine_thrust_ratio",
    "gimbal_theta",
    "gimbal_phi",
    "commanded_tilt_angle",
    "actual_body_up_to_desired_thrust_axis_angle",
    "main_engine_to_desired_force_angle",
    "max_rcs_thrust_ratio",
    "reference_time",
    "reference_max_tilt",
    "position_error_norm",
    "velocity_error_norm",
    "altitude",
    "center_of_mass_altitude",
    "gear_altitude",
    "vertical_speed",
    "horizontal_speed",
    "total_speed",
    "distance_to_target",
    "tilt_angle",
    "angular_speed",
    "terrain_height_at_lander",
    "terrain_height_at_target",
    "min_foot_clearance",
    "max_leg_compression",
    "max_contact_force",
    "dust_intensity",
    "dust_radius",
    "dust_source_radius",
    "dust_sheet_speed",
    "dust_max_radius",
    "dust_layer_height",
    "dust_decay_rate",
    "dust_plume_ground_distance",
    "dust_terrain_roughness",
    "dust_touchdown_burst",
)

_VECTOR_FIELDS = (
    "position",
    "velocity",
    "angular_velocity",
    "main_engine_nozzle",
    "main_engine_direction",
    "main_engine_thrust_vector",
    "thrust_vector",
    "velocity_vector",
    "actual_body_up",
    "actual_acceleration",
    "desired_acceleration",
    "desired_force",
    "desired_thrust_axis",
    "reference_position",
    "reference_velocity",
    "reference_acceleration",
    "reference_planned_thrust_direction",
    "position_error",
    "velocity_error",
    "terrain_normal_at_lander",
    "terrain_normal_at_target",
    "contact_normal",
    "contact_force",
    "contact_torque",
    "dust_origin",
    "dust_direction",
)

_STATIC_FIELDS = (
    "target",
    "visual_origin_world",
    "visual_east_world",
    "visual_up_world",
    "visual_north_world",
    "guidance_profile_name",
    "has_guidance_command",
    "main_engine_thrust_saturated",
    "rcs_saturated",
    "has_current_reference",
    "reference_phase",
    "reference_phase_name",
    "reference_has_planned_thrust_direction",
    "landing_contact_points_body",
    "landing_contact_points",
    "feet_in_contact_count",
    "contact_force_limit_exceeded",
    "contact_compression_limit_exceeded",
    "first_contact",
    "settling",
    "dust_active",
    "dust_engine_on",
    "landing_status",
    "landing_status_name",
    "descent_phase",
    "descent_phase_name",
    "touchdown",
    "has_fuel_remaining",
    "trajectory_samples",
    "reference_trajectory_samples",
    "rcs_thrusts",
)


def _lerp(a: float, b: float, alpha: float) -> float:
    return float(a) * (1.0 - alpha) + float(b) * alpha


def _lerp_vector(a: Any, b: Any, alpha: float) -> tuple[float, ...]:
    av = np.array(a, dtype=np.float64)
    bv = np.array(b, dtype=np.float64)
    value = av * (1.0 - alpha) + bv * alpha
    return tuple(float(x) for x in value)


def _normalize_quat(q: np.ndarray, name: str) -> np.ndarray:
    if q.shape != (4,) or not np.isfinite(q).all():
        raise RuntimeError(f"Telemetry quaternion {name} must be a finite 4-vector.")
    length = float(np.linalg.norm(q))
    if length <= 1.0e-12:
        raise RuntimeError(f"Telemetry quaternion {name} must be non-zero.")
    return q / length


def _slerp_quat(a: Any, b: Any, alpha: float) -> tuple[float, float, float, float]:
    qa = _normalize_quat(np.array(a, dtype=np.float64), "previous.orientation")
    qb = _normalize_quat(np.array(b, dtype=np.float64), "current.orientation")

    dot = float(np.dot(qa, qb))
    if dot < 0.0:
        qb = -qb
        dot = -dot

    if dot > 0.9995:
        result = _normalize_quat(qa * (1.0 - alpha) + qb * alpha, "interpolated.orientation")
        return tuple(float(x) for x in result)

    theta_0 = math.acos(max(-1.0, min(1.0, dot)))
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * alpha
    s0 = math.cos(theta) - dot * math.sin(theta) / sin_theta_0
    s1 = math.sin(theta) / sin_theta_0
    result = _normalize_quat(qa * s0 + qb * s1, "interpolated.orientation")
    return tuple(float(x) for x in result)


def _quat_to_rotation_row_major(q: Any) -> tuple[float, ...]:
    w, x, y, z = _normalize_quat(np.array(q, dtype=np.float64), "rotation.orientation")

    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    return (
        1.0 - 2.0 * (yy + zz),
        2.0 * (xy - wz),
        2.0 * (xz + wy),
        2.0 * (xy + wz),
        1.0 - 2.0 * (xx + zz),
        2.0 * (yz - wx),
        2.0 * (xz - wy),
        2.0 * (yz + wx),
        1.0 - 2.0 * (xx + yy),
    )


def _model_matrix_column_major(rotation_row_major: tuple[float, ...], position: Any) -> tuple[float, ...]:
    r = rotation_row_major
    p = tuple(float(x) for x in position)
    if len(r) != 9 or len(p) != 3:
        raise RuntimeError("Telemetry model matrix requires a 3x3 rotation and 3-vector position.")
    if not np.isfinite(r).all() or not np.isfinite(p).all():
        raise RuntimeError("Telemetry model matrix requires finite rotation and position.")
    return (
        r[0],
        r[3],
        r[6],
        0.0,
        r[1],
        r[4],
        r[7],
        0.0,
        r[2],
        r[5],
        r[8],
        0.0,
        p[0],
        p[1],
        p[2],
        1.0,
    )


def _interpolate_jets(a_jets: Any, b_jets: Any, alpha: float) -> list[SimpleNamespace]:
    if len(a_jets) != len(b_jets):
        return list(b_jets)

    jets: list[SimpleNamespace] = []
    for a, b in zip(a_jets, b_jets):
        thrust_ratio = _lerp(_required_attr(a, "thrust_ratio", "previous RCS jet"), _required_attr(b, "thrust_ratio", "current RCS jet"), alpha)
        thrust = _lerp(_required_attr(a, "thrust", "previous RCS jet"), _required_attr(b, "thrust", "current RCS jet"), alpha)
        jets.append(
            SimpleNamespace(
                position_body=_required_attr(b, "position_body", "current RCS jet"),
                direction_body=_required_attr(b, "direction_body", "current RCS jet"),
                position=_lerp_vector(_required_attr(a, "position", "previous RCS jet"), _required_attr(b, "position", "current RCS jet"), alpha),
                direction=_lerp_vector(_required_attr(a, "direction", "previous RCS jet"), _required_attr(b, "direction", "current RCS jet"), alpha),
                thrust=thrust,
                thrust_ratio=thrust_ratio,
                active=bool(thrust > 1.0e-9),
            )
        )
    return jets


def _enum_name(value: Any) -> str:
    name = getattr(value, "name", None)
    if name:
        return str(name)
    return str(value).rsplit(".", 1)[-1]


def _required_attr(source: Any, name: str, owner: str) -> Any:
    if not hasattr(source, name):
        raise RuntimeError(f"Telemetry interpolation requires C++ {owner}.{name}.")
    return getattr(source, name)


def _interpolate_world_snapshot(current: Any, result: SimpleNamespace) -> Any:
    snapshot = _required_attr(current, "world_snapshot", "telemetry")

    objects = []
    for obj in _required_attr(snapshot, "objects", "world snapshot"):
        kind = _required_attr(obj, "kind", "world object")
        transform = _required_attr(obj, "transform", "world object")
        if _enum_name(kind) == "Rocket":
            if not hasattr(result, "position") or not hasattr(result, "orientation"):
                raise RuntimeError("Telemetry interpolation requires interpolated rocket position and orientation.")
            transform = SimpleNamespace(
                position=result.position,
                orientation=result.orientation,
                scale=_required_attr(transform, "scale", "rocket world transform"),
            )

        objects.append(
            SimpleNamespace(
                id=_required_attr(obj, "id", "world object"),
                kind=kind,
                name=_required_attr(obj, "name", "world object"),
                transform=transform,
                active=_required_attr(obj, "active", "world object"),
                geometry=_required_attr(obj, "geometry", "world object"),
                has_celestial_body=_required_attr(obj, "has_celestial_body", "world object"),
                celestial_body=_required_attr(obj, "celestial_body", "world object"),
            )
        )

    return SimpleNamespace(
        time=_required_attr(result, "time", "interpolated telemetry"),
        objects=objects,
    )


def interpolate_telemetry(previous: Any, current: Any, alpha: float) -> Any:
    alpha = max(0.0, min(1.0, float(alpha)))
    result = SimpleNamespace()

    for field in _SCALAR_FIELDS:
        setattr(
            result,
            field,
            _lerp(
                _required_attr(previous, field, "previous telemetry"),
                _required_attr(current, field, "current telemetry"),
                alpha,
            ),
        )

    for field in _VECTOR_FIELDS:
        setattr(
            result,
            field,
            _lerp_vector(
                _required_attr(previous, field, "previous telemetry"),
                _required_attr(current, field, "current telemetry"),
                alpha,
            ),
        )

    result.orientation = _slerp_quat(
        _required_attr(previous, "orientation", "previous telemetry"),
        _required_attr(current, "orientation", "current telemetry"),
        alpha,
    )
    result.rotation_matrix_row_major = _quat_to_rotation_row_major(result.orientation)
    result.model_matrix_column_major = _model_matrix_column_major(
        result.rotation_matrix_row_major,
        result.position,
    )

    for field in ("main_engine_direction", "actual_body_up"):
        direction = np.array(_required_attr(result, field, "interpolated telemetry"), dtype=np.float64)
        length = float(np.linalg.norm(direction))
        if length > 1.0e-12:
            direction /= length
        setattr(result, field, tuple(float(x) for x in direction))

    for field in _STATIC_FIELDS:
        setattr(result, field, _required_attr(current, field, "current telemetry"))

    result.world_snapshot = _interpolate_world_snapshot(current, result)

    result.rcs_jets = _interpolate_jets(
        _required_attr(previous, "rcs_jets", "previous telemetry"),
        _required_attr(current, "rcs_jets", "current telemetry"),
        alpha,
    )

    return result
