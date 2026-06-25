# Landing on the Moon

Landing on the Moon is a C++17/Python simulator for powered lunar landing.
The C++ core owns physics, guidance, integration, landing checks, and
telemetry. Python uses pybind11 and ModernGL only to visualize telemetry.

## Active Scenarios

| Scenario | Model | Start | Status | Command |
| --- | --- | --- | --- | --- |
| `near-orbital` | Spherical Moon with procedural terrain | Long powered descent with a planned reference trajectory | `LandedSoft` | `python visual/main.py --scenario near-orbital` |

Default visualization without arguments runs `near-orbital`.

## Build

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt

.\.venv\Scripts\cmake.exe --preset release -DPython3_EXECUTABLE="$PWD\.venv\Scripts\python.exe" -Dpybind11_DIR="$PWD\.venv\Lib\site-packages\pybind11\share\cmake\pybind11"
.\.venv\Scripts\cmake.exe --build --preset release
```

If CMake is installed globally, use `cmake` instead of
`.\.venv\Scripts\cmake.exe`.

## Run

```powershell
.\.venv\Scripts\python.exe visual\main.py
.\.venv\Scripts\python.exe visual\main.py --scenario near-orbital
```

## Tests

```powershell
.\.venv\Scripts\ctest.exe --preset release

$env:PYTHONPATH="$PWD\build\python\Release;$PWD\build\python"
.\.venv\Scripts\python.exe tests\python_bindings_smoke.py
```

## Model

See also [PHYSICS_MODEL.md](PHYSICS_MODEL.md) for the active gravity/surface
model contract.

- 3D rigid-body state: position, velocity, quaternion attitude, angular
  velocity, and mass.
- RK4 integration.
- Variable mass through main engine and RCS specific impulse.
- Main engine thrust and gimbal.
- Symmetric 8-thruster RCS attitude control.
- Point-mass lunar gravity and spherical surface frame for active scenarios.
- Procedural C++ lunar terrain with crater relief, a prepared landing pad
  blend near the target, deterministic seeding, height queries, normals, and
  C++ mesh patch generation.
- Python visual terrain is built from the C++ terrain patch API. Python may
  choose patch size/resolution and apply display scaling, but it does not own
  the physical height field.
- Feature-flagged spring-damper landing gear contact. Each foot point samples
  the C++ terrain, generates normal force, and applies both force and torque to
  the rigid body.
- C++ contact and dust telemetry: feet in contact, compression, contact force,
  contact torque, and a simple engine/contact dust emission proxy.
- Planned reference trajectory tracking with phases:
  `Braking`, `Approach`, `TerminalDescent`, `Touchdown`.
- Visual telemetry exposes the C++ reference trajectory, current guidance
  target, tracking errors, desired acceleration/force/tilt, saturation flags,
  and terrain data source for diagnostics.

## Layout

- `math/`: vector, matrix, quaternion, numeric helpers.
- `physics/`: dynamics, environment, engines, RCS, landing checks.
- `vehicle/`: lander assembly and vehicle API.
- `control/`: trajectory tracking, gimbal, attitude, RCS allocation.
- `scenarios/`: active scenario configs and lunar landing-site frames.
- `simulation/`: realtime simulation and visual telemetry.
- `bindings/`: pybind11 bridge.
- `visual/`: ModernGL renderer, camera, HUD, terrain, trajectory.
- `tests/`: compact C++ and Python smoke tests.

## Limitations

- Not a real spacecraft guidance implementation.
- Vehicle parameters are simplified.
- Dust is a simple telemetry-driven visual proxy, not a real plume/regolith
  CFD model.
- No atmosphere, aerodynamic forces, fuel slosh, or structural deformation.
- `near-orbital` is lower speed than true lunar orbit.
