from __future__ import annotations

import math
from typing import Any

import numpy as np

from .spatial import world_vector_to_visual_local

def _enum_name(value: Any) -> str:
    name = getattr(value, "name", None)
    if name:
        return str(name)
    return str(value).rsplit(".", 1)[-1]


def _required_attr(source: Any, name: str, owner: str) -> Any:
    if not hasattr(source, name):
        raise RuntimeError(f"Celestial rendering requires C++ {owner}.{name}.")
    return getattr(source, name)


def _normalize_required(value: np.ndarray, name: str) -> np.ndarray:
    length = float(np.linalg.norm(value))
    if length <= 1.0e-12 or not np.isfinite(value).all():
        raise RuntimeError(f"Celestial vector {name} must be finite and non-zero.")
    return (value / length).astype(np.float32)


def _celestial_objects(telemetry: Any) -> list[Any]:
    snapshot = _required_attr(telemetry, "world_snapshot", "telemetry")
    objects = _required_attr(snapshot, "objects", "world_snapshot")
    return [
        obj
        for obj in objects
        if bool(_required_attr(obj, "active", "world object"))
        and _enum_name(_required_attr(obj, "kind", "world object")) == "CelestialBody"
        and bool(_required_attr(obj, "has_celestial_body", "world object"))
    ]


def _body_color(name: str) -> tuple[float, float, float]:
    if name == "Sun":
        return (1.0, 0.82, 0.42)
    if name == "Earth":
        return (0.12, 0.32, 0.72)
    return (0.55, 0.55, 0.52)


def _body_emissive(name: str) -> float:
    return 1.0 if name == "Sun" else 0.0


def _visual_direction_to_body(obj: Any, observer_world: Any, config: Any) -> tuple[np.ndarray, float]:
    name = str(_required_attr(obj, "name", "celestial object"))
    transform = _required_attr(obj, "transform", "celestial object")
    body = _required_attr(obj, "celestial_body", "celestial object")
    if transform is None or body is None:
        raise RuntimeError(f"Celestial object {name} is missing C++ transform/body data.")

    body_position = np.array(_required_attr(transform, "position", f"celestial object {name}.transform"), dtype=np.float64)
    observer = np.array(observer_world, dtype=np.float64)
    delta_world = body_position - observer
    distance = float(np.linalg.norm(delta_world))
    radius = float(_required_attr(body, "radius_m", f"celestial object {name}.body"))
    if distance <= 1.0e-6 or radius <= 0.0:
        raise RuntimeError(f"Celestial object {name} has invalid distance or radius.")

    direction_visual = _normalize_required(world_vector_to_visual_local(delta_world, config), name)
    angular_radius = math.asin(min(0.999999, radius / distance))
    return direction_visual, angular_radius


def _stable_observer_world(config: Any) -> Any:
    observer = config.visual_origin_world
    if observer is None:
        raise RuntimeError("Celestial rendering requires C++ visual_origin_world.")
    value = np.asarray(observer, dtype=np.float64)
    if value.shape != (3,) or not np.isfinite(value).all():
        raise RuntimeError("C++ visual_origin_world must be a finite 3-vector.")
    return (float(value[0]), float(value[1]), float(value[2]))


def sky_bodies_from_telemetry(telemetry: Any, config: Any) -> list[dict[str, Any]]:
    observer_world = _stable_observer_world(config)
    result: list[dict[str, Any]] = []
    for obj in _celestial_objects(telemetry):
        name = str(_required_attr(obj, "name", "celestial object"))
        if name == "Moon":
            continue
        direction, angular_radius = _visual_direction_to_body(obj, observer_world, config)
        if angular_radius <= 0.0:
            continue
        result.append(
            {
                "name": name,
                "direction": direction,
                "angular_radius": angular_radius,
                "color": _body_color(name),
                "emissive": _body_emissive(name),
            }
        )
    return result


def sun_light_direction_from_telemetry(telemetry: Any, config: Any) -> np.ndarray:
    observer_world = _stable_observer_world(config)
    for obj in _celestial_objects(telemetry):
        if str(_required_attr(obj, "name", "celestial object")) != "Sun":
            continue
        direction, _ = _visual_direction_to_body(obj, observer_world, config)
        return direction
    raise RuntimeError("C++ world snapshot did not provide an active Sun celestial object.")
