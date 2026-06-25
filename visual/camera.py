from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .spatial import world_point_to_visual, world_vector_to_visual_local

_UP = np.array([0.0, 1.0, 0.0], dtype=np.float32)
_MIN_DIRECTION_SPEED_MPS = 0.75
_MIN_TARGET_DIRECTION_RANGE_M = 25.0
_TARGET_BEARING_RANGE_M = 80.0
_VELOCITY_BEARING_RANGE_M = 220.0


def _normalize(value: np.ndarray, fallback: np.ndarray) -> np.ndarray:
    length = float(np.linalg.norm(value))
    if length <= 1.0e-9:
        return fallback.copy()
    return value / length


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _smoothstep(edge0: float, edge1: float, value: float) -> float:
    if edge1 <= edge0:
        return 1.0 if value >= edge1 else 0.0
    t = _clamp((value - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _meters(value_m: float, world_scale: float) -> float:
    return float(value_m) * float(world_scale)


def _world_point_to_visual(point: Any, config: Any) -> np.ndarray:
    return world_point_to_visual(point, config)


def _required_vector_attr(source: Any, name: str) -> tuple[float, float, float]:
    if not hasattr(source, name):
        raise RuntimeError(f"Camera requires C++ telemetry field {name}.")
    value = np.asarray(getattr(source, name), dtype=np.float64)
    if value.shape != (3,) or not np.isfinite(value).all():
        raise RuntimeError(f"Camera telemetry field {name} must be a finite 3-vector.")
    return (float(value[0]), float(value[1]), float(value[2]))


def _required_scalar_attr(source: Any, name: str) -> float:
    if not hasattr(source, name):
        raise RuntimeError(f"Camera requires C++ telemetry field {name}.")
    value = float(getattr(source, name))
    if not math.isfinite(value):
        raise RuntimeError(f"Camera telemetry field {name} must be finite.")
    return value


def _ground_under_position(position_visual: np.ndarray, altitude_m: float, world_scale: float) -> np.ndarray:
    ground = position_visual.copy()
    ground[1] -= _meters(max(0.0, altitude_m), world_scale)
    return ground.astype(np.float32)


def _horizontal_distance_m(a_visual: np.ndarray, b_visual: np.ndarray, world_scale: float) -> float:
    if world_scale <= 1.0e-9:
        return 0.0
    delta = a_visual - b_visual
    return float(math.sqrt(float(delta[0] * delta[0] + delta[2] * delta[2])) / world_scale)


@dataclass(frozen=True)
class CameraFrame:
    position: np.ndarray
    landing_target: np.ndarray
    ground_below: np.ndarray
    velocity_dir: np.ndarray
    side_dir: np.ndarray
    diagonal_dir: np.ndarray
    altitude_m: float
    target_horizontal_distance_m: float
    time_s: float
    world_scale: float


def perspective(fovy_degrees: float, aspect: float, near: float, far: float) -> np.ndarray:
    fovy = math.radians(fovy_degrees)
    f = 1.0 / math.tan(fovy * 0.5)
    matrix = np.zeros((4, 4), dtype=np.float32)
    matrix[0, 0] = f / aspect
    matrix[1, 1] = f
    matrix[2, 2] = (far + near) / (near - far)
    matrix[2, 3] = (2.0 * far * near) / (near - far)
    matrix[3, 2] = -1.0
    return matrix


def look_at(eye: np.ndarray, target: np.ndarray, up: np.ndarray) -> np.ndarray:
    forward = _normalize(target - eye, np.array([0.0, 0.0, -1.0], dtype=np.float32))
    right = _normalize(np.cross(forward, up), np.array([1.0, 0.0, 0.0], dtype=np.float32))
    camera_up = np.cross(right, forward)

    matrix = np.eye(4, dtype=np.float32)
    matrix[0, :3] = right
    matrix[1, :3] = camera_up
    matrix[2, :3] = -forward
    matrix[0, 3] = -float(np.dot(right, eye))
    matrix[1, 3] = -float(np.dot(camera_up, eye))
    matrix[2, 3] = float(np.dot(forward, eye))
    return matrix


@dataclass
class Camera:
    mode: str = "follow"
    eye: np.ndarray = field(default_factory=lambda: np.array([0.0, 6.0, 12.0], dtype=np.float32))
    target: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float32))
    _eye_offset: np.ndarray = field(default_factory=lambda: np.array([0.0, 6.0, 12.0], dtype=np.float32))
    _target_offset: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float32))
    _last_world_scale: float = 0.03
    _last_far_plane: float = 2600.0
    _last_horizontal_direction: np.ndarray = field(
        default_factory=lambda: np.array([1.0, 0.0, 0.0], dtype=np.float32)
    )
    _snap_next_update: bool = True

    def __post_init__(self) -> None:
        if self.mode not in self._valid_modes():
            self.mode = "follow"

    @staticmethod
    def _valid_modes() -> set[str]:
        return {
            "follow",
            "top",
            "cinematic",
            "close-up",
        }

    def set_mode(self, mode: str) -> None:
        if mode in self._valid_modes():
            if mode != self.mode:
                self._snap_next_update = True
            self.mode = mode

    def _read_config(self, config: Any) -> tuple[float, float]:
        world_scale = float(config.world_scale)
        if not math.isfinite(world_scale) or world_scale <= 0.0:
            raise RuntimeError("Camera requires a positive finite RenderConfig world_scale.")
        smoothing = float(config.camera_smoothing)

        smoothing = _clamp(smoothing, 0.04, 0.28)
        self._last_world_scale = world_scale
        return world_scale, smoothing

    def update_from_telemetry(self, telemetry: Any, config: Any, dt: float = 1.0 / 60.0) -> None:
        world_scale, smoothing = self._read_config(config)

        frame = self._make_frame(telemetry, config, world_scale)
        self._last_far_plane = max(
            2600.0,
            (frame.target_horizontal_distance_m + frame.altitude_m + 1000.0) * frame.world_scale * 2.8,
        )
        desired_eye, desired_target = self._desired_view_for_mode(frame)
        desired_eye = desired_eye.astype(np.float32)
        desired_target = desired_target.astype(np.float32)
        desired_eye_offset = desired_eye - frame.position
        desired_target_offset = desired_target - frame.position

        if self._snap_next_update:
            self._eye_offset = desired_eye_offset
            self._target_offset = desired_target_offset
            self.eye = frame.position + self._eye_offset
            self.target = frame.position + self._target_offset
            self._snap_next_update = False
            return

        frame_factor = max(0.0, min(12.0, dt * 60.0))
        alpha_eye = 1.0 - (1.0 - smoothing) ** frame_factor
        alpha_target = 1.0 - (1.0 - min(0.34, smoothing * 1.25)) ** frame_factor
        self._eye_offset = self._eye_offset * (1.0 - alpha_eye) + desired_eye_offset * alpha_eye
        self._target_offset = (
            self._target_offset * (1.0 - alpha_target) +
            desired_target_offset * alpha_target
        )
        self.eye = frame.position + self._eye_offset
        self.target = frame.position + self._target_offset

    def _make_frame(self, telemetry: Any, config: Any, world_scale: float) -> CameraFrame:
        position = _world_point_to_visual(_required_vector_attr(telemetry, "position"), config)
        velocity_raw = _required_vector_attr(telemetry, "velocity")
        velocity = world_vector_to_visual_local(velocity_raw, config)
        altitude_m = max(0.0, _required_scalar_attr(telemetry, "altitude"))
        time_s = _required_scalar_attr(telemetry, "time")

        landing_target = _world_point_to_visual(_required_vector_attr(telemetry, "target"), config)

        ground_below = _ground_under_position(position, altitude_m, world_scale)

        horizontal_velocity = np.array([velocity[0], 0.0, velocity[2]], dtype=np.float32)
        target_delta = landing_target - position
        horizontal_target = np.array([target_delta[0], 0.0, target_delta[2]], dtype=np.float32)
        velocity_dir = self._stable_horizontal_direction(horizontal_velocity, horizontal_target, world_scale)
        side_dir = _normalize(np.cross(_UP, velocity_dir), np.array([0.0, 0.0, 1.0], dtype=np.float32))
        diagonal_dir = _normalize(
            velocity_dir * 0.60 + side_dir * 0.80,
            np.array([1.0, 0.0, 1.0], dtype=np.float32),
        )

        return CameraFrame(
            position=position,
            landing_target=landing_target,
            ground_below=ground_below,
            velocity_dir=velocity_dir,
            side_dir=side_dir,
            diagonal_dir=diagonal_dir,
            altitude_m=altitude_m,
            target_horizontal_distance_m=_horizontal_distance_m(position, landing_target, world_scale),
            time_s=time_s,
            world_scale=world_scale,
        )

    def _stable_horizontal_direction(
        self,
        horizontal_velocity: np.ndarray,
        horizontal_target: np.ndarray,
        world_scale: float,
    ) -> np.ndarray:
        speed_mps = float(np.linalg.norm(horizontal_velocity))
        target_distance_m = (
            float(np.linalg.norm(horizontal_target)) / world_scale
            if world_scale > 1.0e-9
            else 0.0
        )

        fallback = _normalize(
            self._last_horizontal_direction,
            np.array([1.0, 0.0, 0.0], dtype=np.float32),
        )

        has_velocity = speed_mps > 1.0e-6
        has_target = target_distance_m >= _MIN_TARGET_DIRECTION_RANGE_M

        if has_velocity and has_target:
            velocity_dir = _normalize(horizontal_velocity, fallback)
            target_dir = _normalize(horizontal_target, fallback)
            velocity_weight = _smoothstep(
                _MIN_DIRECTION_SPEED_MPS * 0.55,
                _MIN_DIRECTION_SPEED_MPS * 1.45,
                speed_mps,
            )
            velocity_weight *= _smoothstep(
                _TARGET_BEARING_RANGE_M,
                _VELOCITY_BEARING_RANGE_M,
                target_distance_m,
            )
            candidate = target_dir * (1.0 - velocity_weight) + velocity_dir * velocity_weight
        elif speed_mps >= _MIN_DIRECTION_SPEED_MPS:
            candidate = horizontal_velocity
        elif has_target:
            candidate = horizontal_target
        else:
            return fallback.astype(np.float32)

        direction = _normalize(candidate, fallback)
        self._last_horizontal_direction = direction.astype(np.float32)
        return self._last_horizontal_direction

    def _desired_view_for_mode(self, frame: CameraFrame) -> tuple[np.ndarray, np.ndarray]:
        if self.mode == "follow":
            return self._follow_view(frame)
        if self.mode == "top":
            return self._top_view(frame)
        if self.mode == "cinematic":
            return self._cinematic_view(frame)
        if self.mode == "close-up":
            return self._close_up_view(frame)
        return self._follow_view(frame)

    def _focus_on_lander(self, frame: CameraFrame, *, lead_m: float, down_m: float) -> np.ndarray:
        focus = frame.position + frame.velocity_dir * _meters(lead_m, frame.world_scale)
        focus[1] -= _meters(down_m, frame.world_scale)
        return focus.astype(np.float32)

    @staticmethod
    def _landing_view_blend(frame: CameraFrame) -> float:
        return 1.0 - _smoothstep(6.0, 45.0, frame.altitude_m)

    def _follow_view(self, frame: CameraFrame) -> tuple[np.ndarray, np.ndarray]:
        altitude_sqrt = math.sqrt(max(frame.altitude_m, 1.0))
        distance_m = _clamp(44.0 + altitude_sqrt * 0.42, 50.0, 88.0)
        landing_blend = self._landing_view_blend(frame)
        distance_m = distance_m * (1.0 - landing_blend) + 31.0 * landing_blend
        side_m = distance_m * 0.34
        height_m = _clamp(15.0 + altitude_sqrt * 0.20, 17.0, 34.0)
        height_m = height_m * (1.0 - landing_blend) + 11.5 * landing_blend
        eye = frame.position - frame.velocity_dir * _meters(distance_m, frame.world_scale)
        eye += frame.side_dir * _meters(side_m, frame.world_scale)
        eye[1] += _meters(height_m, frame.world_scale)
        target = self._focus_on_lander(frame, lead_m=10.0, down_m=_clamp(frame.altitude_m * 0.0035, 3.0, 20.0))
        return eye, target

    def _top_view(self, frame: CameraFrame) -> tuple[np.ndarray, np.ndarray]:
        altitude_sqrt = math.sqrt(max(frame.altitude_m, 1.0))
        target_blend = _clamp((650.0 - frame.target_horizontal_distance_m) / 650.0, 0.0, 0.26)
        focus = frame.position.copy()
        focus[0] = frame.position[0] * (1.0 - target_blend) + frame.landing_target[0] * target_blend
        focus[2] = frame.position[2] * (1.0 - target_blend) + frame.landing_target[2] * target_blend
        focus[1] -= _meters(_clamp(frame.altitude_m * 0.002, 2.0, 18.0), frame.world_scale)
        eye_height_m = _clamp(70.0 + altitude_sqrt * 0.72, 78.0, 145.0)
        horizontal_nudge_m = _clamp(14.0 + altitude_sqrt * 0.14, 15.0, 26.0)
        landing_blend = self._landing_view_blend(frame)
        eye_height_m = eye_height_m * (1.0 - landing_blend) + 40.0 * landing_blend
        horizontal_nudge_m = horizontal_nudge_m * (1.0 - landing_blend) + 9.0 * landing_blend
        eye = focus + frame.diagonal_dir * _meters(horizontal_nudge_m, frame.world_scale)
        eye[1] += _meters(eye_height_m, frame.world_scale)
        return eye, focus.astype(np.float32)

    def _cinematic_view(self, frame: CameraFrame) -> tuple[np.ndarray, np.ndarray]:
        altitude_sqrt = math.sqrt(max(frame.altitude_m, 1.0))
        radius_m = _clamp(116.0 + altitude_sqrt * 1.25, 128.0, 204.0)
        height_m = _clamp(42.0 + altitude_sqrt * 0.55, 48.0, 82.0)
        landing_blend = self._landing_view_blend(frame)
        radius_m = radius_m * (1.0 - landing_blend) + 40.0 * landing_blend
        height_m = height_m * (1.0 - landing_blend) + 17.0 * landing_blend
        angle = frame.time_s * 0.115 + 0.80
        orbit = np.array([math.cos(angle), 0.0, math.sin(angle)], dtype=np.float32)
        eye = frame.position + orbit * _meters(radius_m, frame.world_scale)
        eye[1] += _meters(height_m, frame.world_scale)
        target = self._focus_on_lander(frame, lead_m=4.0, down_m=_clamp(frame.altitude_m * 0.004, 6.0, 32.0))
        return eye, target

    def _close_up_view(self, frame: CameraFrame) -> tuple[np.ndarray, np.ndarray]:
        distance_m = _clamp(22.0 + math.sqrt(max(frame.altitude_m, 1.0)) * 0.22, 22.0, 42.0)
        height_m = _clamp(8.0 + math.sqrt(max(frame.altitude_m, 1.0)) * 0.12, 8.0, 18.0)
        eye = frame.position - frame.velocity_dir * _meters(distance_m, frame.world_scale)
        eye += frame.side_dir * _meters(distance_m * 0.34, frame.world_scale)
        eye[1] += _meters(height_m, frame.world_scale)
        target = frame.position + np.array([0.0, _meters(1.6, frame.world_scale), 0.0], dtype=np.float32)
        return eye, target

    def view_matrix(self) -> np.ndarray:
        return look_at(self.eye, self.target, _UP)

    def projection_matrix(self, width: int, height: int, fov_degrees: float = 56.0) -> np.ndarray:
        aspect = max(1.0, float(width) / max(1.0, float(height)))
        base_fov = float(fov_degrees)
        if self.mode == "follow":
            fov = min(base_fov, 50.0)
        elif self.mode == "top":
            fov = min(base_fov, 49.0)
        else:
            fov = base_fov
        far = max(2600.0, self._last_far_plane)
        near = max(0.035, 0.20 * self._last_world_scale)
        return perspective(fov, aspect, near, far)
