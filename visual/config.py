from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RenderConfig:
    window_size: tuple[int, int] = (1280, 800)
    title: str = "Lunar Lander - PDI Integrated Visual"

    world_scale: float = 0.03

    surface_divisions: int = 96

    simulation_speed: float = 1.0

    target_radius_m: float = 12.0
    trajectory_max_segment_m: float = 2500.0
    trajectory_lift_m: float = 0.75
    trajectory_max_visual_points: int = 900

    show_trajectory: bool = True

    camera_smoothing: float = 0.14
    camera_fov_degrees: float = 56.0

    enable_shadows: bool = True
    shadow_map_size: int = 2048
    shadow_ortho_radius_m: float = 420.0
    shadow_near_m: float = 20.0
    shadow_far_m: float = 1800.0
    shadow_strength: float = 0.72
    shadow_bias: float = 0.0018
    shadow_max_altitude_m: float = 900.0
    terrain_self_shadow: bool = False
    terrain_depth_bias_factor: float = 1.0
    terrain_depth_bias_units: float = 2.0

    visual_origin_world: tuple[float, float, float] | None = None
    visual_east_world: tuple[float, float, float] | None = None
    visual_up_world: tuple[float, float, float] | None = None
    visual_north_world: tuple[float, float, float] | None = None

    msaa_samples: int = 2


COLORS = {
    "space": (0.002, 0.003, 0.008, 1.0),
    "surface": (0.58, 0.58, 0.555, 1.0),
    "lander_body": (0.80, 0.82, 0.84, 1.0),
    "lander_white": (0.88, 0.90, 0.88, 1.0),
    "lander_metal": (0.48, 0.50, 0.49, 1.0),
    "lander_trim": (0.13, 0.15, 0.17, 1.0),
    "lander_dark": (0.045, 0.049, 0.052, 1.0),
    "lander_gold": (0.92, 0.70, 0.24, 1.0),
    "lander_foil": (0.78, 0.62, 0.24, 1.0),
    "lander_window": (0.035, 0.085, 0.145, 1.0),
    "engine_flame_core": (1.00, 0.88, 0.42, 1.00),
    "engine_flame_outer": (1.00, 0.50, 0.13, 0.70),
    "rcs_flame_core": (0.78, 0.94, 1.00, 0.92),
    "rcs_flame_outer": (0.20, 0.58, 1.00, 0.58),
    "dust_cloud": (0.38, 0.375, 0.350, 0.94),
    "dust_debris": (0.115, 0.115, 0.108, 1.0),
    "rock": (0.205, 0.205, 0.195, 1.0),
    "target": (0.22, 1.00, 0.62, 0.95),
    "reference_trajectory": (0.92, 0.96, 1.00, 0.72),
    "trajectory": (1.00, 0.86, 0.23, 1.0),
    "trajectory_braking": (1.00, 0.48, 0.16, 1.0),
    "trajectory_approach": (0.18, 0.68, 1.00, 1.0),
    "trajectory_terminal": (0.24, 1.00, 0.58, 1.0),
    "trajectory_touchdown": (0.94, 0.98, 0.92, 1.0),
}
