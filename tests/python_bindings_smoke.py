from __future__ import annotations

import math
import sys
from pathlib import Path


def _add_build_paths() -> None:
    root = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(root))
    for relative in (
        Path("build") / "python" / "Release",
        Path("build") / "python",
    ):
        candidate = root / relative
        if candidate.exists():
            sys.path.insert(0, str(candidate))


def _finite_sequence(values, size: int) -> None:
    assert len(values) == size
    assert all(math.isfinite(float(value)) for value in values)


def main() -> None:
    _add_build_paths()

    import _lunar_lander as lunar
    from visual.simulation import interpolate_telemetry

    config = lunar.make_near_orbital_config()
    config.time_step = 1.0 / 60.0
    simulation = lunar.Simulation(config)

    assert not hasattr(simulation, "advance")
    assert hasattr(config, "terrain_vertical_offset")
    assert not hasattr(config, "use_procedural_terrain")
    assert hasattr(config, "max_trajectory_samples")
    assert not hasattr(config, "max_trajectory_points")

    fast_simulation = lunar.Simulation(config)
    fast_simulation.step_physics_steps(3)
    assert math.isclose(fast_simulation.time(), 3.0 * config.time_step)

    initial = simulation.telemetry()
    assert initial.time == 0.0
    assert initial.descent_phase == lunar.DescentPhase.Braking
    assert initial.guidance_profile_name == "NearOrbital"
    assert not hasattr(initial, "trajectory_points")
    assert not hasattr(initial, "reference_trajectory_points")
    assert isinstance(initial.reference_trajectory_samples, list)
    assert isinstance(initial.rcs_jets, list)
    assert isinstance(initial.landing_contact_points, list)
    assert isinstance(initial.world_snapshot.objects, list)
    assert len(initial.reference_trajectory_samples) > 100
    assert len(initial.rcs_jets) == 8
    assert len(initial.landing_contact_points) == 4
    _finite_sequence(initial.position, 3)
    _finite_sequence(initial.velocity, 3)
    _finite_sequence(initial.model_matrix_column_major, 16)

    patch = simulation.terrain_patch_local(0.0, 0.0, 20.0, 4)
    assert isinstance(patch["positions"], list)
    assert isinstance(patch["normals"], list)
    assert isinstance(patch["indices"], list)
    assert len(patch["positions"]) == 25
    assert len(patch["normals"]) == 25
    assert len(patch["indices"]) > 0
    _finite_sequence(simulation.terrain_normal_local(0.0, 0.0), 3)

    current = simulation.step()
    presented = interpolate_telemetry(initial, current, 0.5)
    assert 0.0 < float(presented.time) < float(current.time)
    _finite_sequence(presented.position, 3)
    _finite_sequence(presented.orientation, 4)

    print("Python bindings smoke test passed.")


if __name__ == "__main__":
    main()
