# AeroSim

A local quadrotor flight, sensor and navigation simulator for people learning or testing drone control, estimation and route planning without hardware.

Portfolio: https://cv.omnitest.dev/

The GitHub repository is named `aroism`; the project and Python package are called AeroSim.

AeroSim is a local flight, sensor, and navigation laboratory for a quadrotor. The vehicle moves because a fixed-step rigid-body simulation applies rotor thrust, reaction torque, drag, and gravity. The browser renders that state. It does not integrate a second trajectory.

![Flight Deck, hover held at 1.20 m](docs/images/flight-deck.png)

## What it is for

- Hover, climb, and land under a cascade PID controller.
- See how wind, motor degradation, and sensor noise change the same scenario.
- Plan obstacle-aware routes and fly them, or record an explicit planning failure.
- Compare ground-truth control with control from a complementary filter and Kalman filter.
- Repeat a run from a seed, store telemetry, and write a PDF report.

AeroSim does not claim aerodynamic fidelity beyond the documented drag model, and it does not claim that a simulated result will transfer to a real aircraft.

## Architecture

```
scenario → orchestrator → PyBullet world
                       → sensors → estimator
                       → cascade PID → mixer → motors
                       → mission / planner
                       → telemetry (Parquet) and WebSocket
                       → React / Three.js
```

Physics, control, sensing, and rendering run at different rates. The physics step is `1/240` s unless a scenario changes it. Interactive playback sleeps on the wall clock only after a chunk of those steps.

World frame is ENU. Body frame is FLU. Quaternions are stored as `[x, y, z, w]`.

## Stack

Python 3.12, PyBullet, NumPy, SciPy, FastAPI, React, TypeScript, Three.js, React Three Fiber, Tailwind, Zustand, Pytest. Resolved versions are pinned in `requirements.lock` and `frontend/package-lock.json` after installation. SQLite stores the run catalogue. Parquet stores telemetry. There is no database server and no message broker.

## Install

Windows, from this directory:

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -e ".[dev]"
.\.venv\Scripts\python -m uvicorn backend.app:app --host 127.0.0.1 --port 8000
```

In another terminal:

```powershell
cd frontend
npm install
npm run dev
```

Open `http://127.0.0.1:5173`. The Vite dev server proxies `/api` to port 8000. If that port is already taken, start the API with `--port 8010` and set `AEROSIM_API=http://127.0.0.1:8010` before `npm run dev`. `AEROSIM_WEB_PORT` changes the Vite port.

Headless:

```powershell
.\.venv\Scripts\python -m engine.cli run scenarios/hover.yaml --output data/reports/hover
```

Linux or macOS:

```bash
python3.12 -m venv .venv
.venv/bin/pip install -e ".[dev]"
.venv/bin/python -m engine.cli run scenarios/hover.yaml --output data/reports/hover
```

PyBullet has no prebuilt wheel for every platform, so `pip` may compile it. That needs a C++ compiler (`g++` on Debian or Ubuntu) and takes a few minutes. Headless rendering on Linux also needs `libgl1` and `libglib2.0-0`.

Docker (API only, not tested here):

```powershell
docker compose up --build
```

## Real output

Headless hover run on 1 November 2026 in a `python:3.12` Linux container:

```text
$ python -m engine.cli run scenarios/hover.yaml --output /out/hover
{
  "position_rmse_m": 0.0,
  "max_position_error_m": 0.0,
  "max_tilt_rad": 0.0,
  "settling_time_s": 0.0,
  "final_altitude_m": 1.2,
  "energy_j": 1919.7872362946714,
  "mean_power_w": 159.71563257507952,
  "collision_count": 0,
  "saturation_events": 0,
  "mission_state": "draft",
  "success": true,
  "duration_s": 11.99999999999964,
  "final_position": [0.0, 0.0, 1.2]
}
```

The output folder holds `result.json`, `telemetry.csv`, `telemetry.parquet`, a chart `report.png` and `report.pdf`. The hover scenario starts the vehicle at its setpoint with no wind, so zero position error is what this case should give; it checks that the controller holds, not how it rejects disturbances. The other scenarios were not run for this README. The energy figure comes from the `k ω³` power estimate described under Limitations, not a measurement.

## What was verified

| Check | Result |
| --- | --- |
| `pip install -e ".[dev]"` on Python 3.12 Linux | works once a C++ compiler is present for PyBullet |
| `ruff check engine backend research tests` | clean |
| `pytest` | 49 tests pass |
| Headless hover scenario | runs and writes all five outputs (after the report fix in commit `7e304dd`; before that it crashed while writing the PDF, which is also why the CI Python job was red) |
| CI frontend job | green |

Not run: the frontend dev server and 3D UI, the FastAPI backend by hand, Docker, the Gymnasium environment, and scenarios other than hover. Real time performance is described in `docs/PERFORMANCE.md` but was not measured again.

## Flight controls

These keys send velocity and yaw-rate setpoints. They are not motor commands.

| Key | Command |
| --- | --- |
| W / S | Forward / back |
| A / D | Left / right |
| R / F | Climb / descend |
| Q / E | Yaw left / right |
| Space | Start or pause |
| Ctrl/Cmd+K | Command palette |

Releasing the keys commands a position hold at the current point.

Cameras: orbit, chase, top, first-person, free, and fixed. The 3D scene uses the physics pose. Propeller spin follows rotor speed.

## Scenarios

| File | What it checks |
| --- | --- |
| `scenarios/free_fall.yaml` | Gravity only |
| `scenarios/hover.yaml` | Position hold |
| `scenarios/climb.yaml` | Altitude step |
| `scenarios/square_mission.yaml` | Takeoff, square, land |
| `scenarios/urban_mission.yaml` | A* through synthetic blocks |
| `scenarios/wind_gust.yaml` | Scheduled crosswind |
| `scenarios/gps_outage.yaml` | Estimator with GNSS denied |

## Tests

```powershell
.\.venv\Scripts\python -m pytest
```

The suite covers frames, rotor allocation, free fall, hover, climb, yaw torque, wind direction, sensor statistics, planning failures, the estimator, and the HTTP/WebSocket lifecycle. A headless hover also runs in CI.

## Research interface

`research/gym_env.py` exposes a Gymnasium environment with hover, waypoint, wind, and avoidance tasks. Observations can be ground truth, noisy sensors, or the estimator. Actions can be velocity, body rate, or normalised motor commands. The PID in `engine/controllers` is the baseline. No learned policy is shipped, and no training curve is fabricated.

## Limitations

- Quadratic body drag and a small rotational damping term. No CFD, no rotor interference, no ground effect.
- GNSS is a local ENU measurement with noise, bias, latency, and dropouts. It does not simulate satellites.
- Battery power is `k ω³`, an electrical estimate scaled like propeller power. It is not a measured endurance model.
- The same seed is repeatable on the same machine and build. Bit-identical results across operating systems are not promised.
- Motor health is applied after mixing. A quadrotor is not claimed to survive the loss of a rotor.
- Safety checks are simulated mission limits, not a certification case.
- C++ was not added. The Python step loop is fast enough for one vehicle; see `docs/PERFORMANCE.md`.

## Documentation

See `docs/` for the coordinate system, physics model, control law, sensors, estimation, planning, missions, validation, and the interface.

## Status

Early, version 0.1, single developer, no known users. It is a learning and experimentation tool, not validated against a real airframe.

## Layout

`engine/` is the simulator. `backend/` is the API and simulation workers. `frontend/` is the laboratory UI. `scenarios/` are reproducible cases. `tests/` is the automated suite.

## Licence

MIT. See [LICENSE](LICENSE).
