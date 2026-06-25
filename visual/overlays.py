from __future__ import annotations

import moderngl
import numpy as np

from .config import COLORS, RenderConfig
from .renderer import DynamicLineRenderer
from .spatial import world_points_to_visual


def _meters_to_visual(value_m: float, config: RenderConfig) -> float:
    return float(value_m) * float(config.world_scale)


def _required_attr(source, name: str, owner: str):
    if not hasattr(source, name):
        raise RuntimeError(f"Trajectory rendering requires C++ {owner}.{name}.")
    return getattr(source, name)


class TrajectoryRenderer:
    def __init__(self, ctx: moderngl.Context, config: RenderConfig) -> None:
        self.line_renderer = DynamicLineRenderer(ctx)
        self.config = config

        self._actual_source_signature: tuple[object, ...] | None = None
        self._actual_visual_segments: list[tuple[np.ndarray, tuple[float, float, float, float]]] = []
        self._reference_source_signature: tuple[object, ...] | None = None
        self._reference_visual_segments: list[tuple[np.ndarray, tuple[float, float, float, float]]] = []

    def render(
        self,
        telemetry,
        view_projection: np.ndarray,
        show_actual: bool = True,
    ) -> None:
        if not show_actual:
            return

        reference_samples = _required_attr(telemetry, "reference_trajectory_samples", "telemetry")
        if len(reference_samples) >= 2:
            self._render_reference_phase_samples(reference_samples, view_projection)

        samples = _required_attr(telemetry, "trajectory_samples", "telemetry")
        if len(samples) >= 2:
            self._render_actual_phase_samples(samples, view_projection)

    @staticmethod
    def _point_signature(point) -> tuple[float, float, float] | None:
        if point is None:
            return None

        value = np.asarray(point, dtype=np.float64)
        if value.shape != (3,):
            return None

        return (float(value[0]), float(value[1]), float(value[2]))

    def _render_actual_phase_samples(self, samples, view_projection: np.ndarray) -> None:
        self._ensure_actual_phase_cache(samples)
        for data, color in self._actual_visual_segments:
            self._render_visual_segment_data(data, color, view_projection)

    def _render_reference_phase_samples(self, samples, view_projection: np.ndarray) -> None:
        signature = self._samples_signature(samples)
        if signature != self._reference_source_signature:
            self._reference_source_signature = signature
            self._reference_visual_segments = self._phase_visual_segments(
                samples,
                color_override=COLORS["reference_trajectory"],
            )
        for data, color in self._reference_visual_segments:
            self._render_visual_segment_data(data, color, view_projection)

    def _ensure_actual_phase_cache(self, samples) -> None:
        signature = self._samples_signature(samples)
        if signature == self._actual_source_signature:
            return

        self._actual_source_signature = signature
        self._actual_visual_segments = self._phase_visual_segments(samples)

    def _phase_visual_segments(
        self,
        points_with_phase,
        color_override: tuple[float, float, float, float] | None = None,
    ) -> list[tuple[np.ndarray, tuple[float, float, float, float]]]:
        segments: list[tuple[np.ndarray, tuple[float, float, float, float]]] = []
        segment_points: list[object] = []
        segment_phase = ""
        previous_point = None

        for item in points_with_phase:
            phase_name = str(_required_attr(item, "phase_name", "trajectory sample"))
            point = _required_attr(item, "position", "trajectory sample")

            if not self._point_is_finite(point):
                self._append_actual_visual_segment(
                    segments,
                    segment_points,
                    color_override or self._color_for_phase(segment_phase),
                )
                segment_points = []
                previous_point = None
                continue

            if not segment_points:
                segment_points = [point]
                segment_phase = phase_name
                previous_point = point
                continue

            if phase_name == segment_phase and previous_point is not None and self._points_can_connect(previous_point, point):
                segment_points.append(point)
                previous_point = point
                continue

            self._append_actual_visual_segment(
                segments,
                segment_points,
                color_override or self._color_for_phase(segment_phase),
            )
            segment_points = [point]
            segment_phase = phase_name
            previous_point = point

        self._append_actual_visual_segment(
            segments,
            segment_points,
            color_override or self._color_for_phase(segment_phase),
        )
        return segments

    def _append_actual_visual_segment(
        self,
        segments: list[tuple[np.ndarray, tuple[float, float, float, float]]],
        points: list[object],
        color: tuple[float, float, float, float],
    ) -> None:
        if len(points) < 2:
            return

        data = self._world_points_to_visual_line(points)
        if len(data) >= 2 and np.isfinite(data).all():
            segments.append((data, color))

    def _world_points_to_visual_line(self, points) -> np.ndarray:
        max_points = int(self.config.trajectory_max_visual_points)
        points = self._decimate_source_points(points, max_points)
        data = world_points_to_visual(points, self.config)

        lift = _meters_to_visual(float(self.config.trajectory_lift_m), self.config)
        if lift != 0.0 and len(data) > 0:
            data = data.copy()
            data[:, 1] += lift

        return data.astype(np.float32, copy=False)

    @staticmethod
    def _decimate_source_points(points, max_points: int):
        if max_points <= 0 or len(points) <= max_points:
            return points

        step = int(np.ceil(len(points) / max_points))
        decimated = list(points[::step])
        if not decimated or decimated[-1] is not points[-1]:
            decimated.append(points[-1])
        return decimated

    def _render_visual_segment_data(
        self,
        data: np.ndarray,
        color: tuple[float, float, float, float],
        view_projection: np.ndarray,
        *,
        cache_id: str | None = None,
    ) -> None:
        if len(data) < 2 or not np.isfinite(data).all():
            return

        if cache_id is not None:
            self.line_renderer.render_cached(cache_id, data, view_projection, color, moderngl.LINE_STRIP)
            return

        self.line_renderer.render(data, view_projection, color, moderngl.LINE_STRIP)

    def _points_can_connect(self, a, b) -> bool:
        av = np.asarray(a, dtype=np.float64)
        bv = np.asarray(b, dtype=np.float64)
        if av.shape != (3,) or bv.shape != (3,):
            return False

        distance = float(np.linalg.norm(bv - av))
        return distance <= float(self.config.trajectory_max_segment_m)

    def _samples_signature(self, samples) -> tuple[object, ...]:
        last = samples[-1] if len(samples) else None
        return (
            "samples",
            len(samples),
            _required_attr(last, "time", "trajectory sample") if last is not None else None,
            self._point_signature(_required_attr(last, "position", "trajectory sample") if last is not None else None),
        )

    @staticmethod
    def _point_is_finite(point) -> bool:
        value = np.asarray(point, dtype=np.float64)
        return value.shape == (3,) and bool(np.isfinite(value).all())

    @staticmethod
    def _color_for_phase(phase_name: str) -> tuple[float, float, float, float]:
        colors_by_phase = {
            "Braking": COLORS["trajectory_braking"],
            "Approach": COLORS["trajectory_approach"],
            "TerminalDescent": COLORS["trajectory_terminal"],
            "Touchdown": COLORS["trajectory_touchdown"],
        }
        return colors_by_phase.get(phase_name, COLORS["trajectory"])
