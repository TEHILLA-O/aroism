"""AeroSim HTTP and WebSocket API."""

from __future__ import annotations

import os
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

from backend.simulation_manager.manager import SimulationManager
from engine.config import WEATHER_PRESETS, VehicleConfig, load_scenario, scenario_from_dict
from engine.physics.worlds import build_world, list_worlds
from engine.report.report import write_report

ROOT = Path(__file__).resolve().parents[1]
DATA = Path(os.environ.get("AEROSIM_DATA_DIR", ROOT / "data"))
SCENARIOS = ROOT / "scenarios"
manager = SimulationManager(DATA, max_simulations=int(os.environ.get("AEROSIM_MAX_SIMULATIONS", "2")))


@asynccontextmanager
async def lifespan(_app: FastAPI):
    import asyncio

    manager.attach_loop(asyncio.get_running_loop())
    yield
    manager.shutdown()


app = FastAPI(title="AeroSim", version="0.1.0", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)


class SimulationRequest(BaseModel):
    scenario: str | None = None
    config: dict | None = None


class ControlRequest(BaseModel):
    mode: str | None = None
    forward: float = 0.0
    left: float = 0.0
    up: float = 0.0
    yaw_rate: float = 0.0
    velocity: list[float] | None = None
    position: list[float] | None = None
    yaw: float | None = None


class WindRequest(BaseModel):
    wind_velocity: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    gust_sigma: float | None = None
    turbulence: float | None = None


class SensorRequest(BaseModel):
    name: str
    noise_std: list[float] | float | None = None
    bias: list[float] | float | None = None
    dropout_probability: float | None = None
    latency_s: float | None = None
    hz: float | None = None


class ExperimentRequest(BaseModel):
    scenario: str = "hover"
    seeds: list[int] = Field(default_factory=lambda: [1, 2, 3, 4])
    gust_sigma: float | None = None


def _config_from_request(request: SimulationRequest):
    if request.scenario:
        path = SCENARIOS / f"{request.scenario}.yaml"
        if not path.exists():
            raise HTTPException(404, f"Unknown scenario {request.scenario}")
        config = load_scenario(path)
        if request.config:
            config = scenario_from_dict({**config.model_dump(mode="json"), **request.config})
        return config
    return scenario_from_dict(request.config or {"scenario_id": "interactive", "duration_s": 600})


def _handle(simulation_id: str):
    try:
        return manager.get(simulation_id)
    except KeyError as exc:
        raise HTTPException(404, "Simulation not found") from exc


@app.get("/api/v1/health")
def health():
    return {"status": "ok", "simulator": "aerosim", "version": "0.1.0"}


@app.get("/api/v1/vehicles")
def vehicles():
    vehicle = VehicleConfig()
    return [{"name": vehicle.name, "configuration": vehicle.model_dump(mode="json")}]


@app.get("/api/v1/worlds")
def worlds():
    return [build_world(item["name"]).to_dict() for item in list_worlds()]


@app.get("/api/v1/scenarios")
def scenarios():
    found = []
    for path in sorted(SCENARIOS.glob("*.yaml")):
        config = load_scenario(path)
        found.append({"id": path.stem, "description": config.description, "world": config.world, "seed": config.seed})
    return found


@app.get("/api/v1/controllers")
def controllers():
    return [
        {"name": "cascade-pid", "version": "cascade-pid-1", "state_sources": ["ground_truth", "estimated"]},
        {"name": "body-rate", "version": "rate-1", "notes": "Exposed through the research action interface."},
    ]


@app.post("/api/v1/simulations")
def create_simulation(request: SimulationRequest):
    try:
        simulation_id, snapshot = manager.create(_config_from_request(request))
    except RuntimeError as exc:
        raise HTTPException(429, str(exc)) from exc
    return {"simulation_id": simulation_id, "snapshot": snapshot}


@app.post("/api/v1/simulations/{simulation_id}/start")
def start_simulation(simulation_id: str):
    _handle(simulation_id)
    return manager.start(simulation_id)


@app.post("/api/v1/simulations/{simulation_id}/pause")
def pause_simulation(simulation_id: str):
    _handle(simulation_id)
    return manager.pause(simulation_id)


@app.post("/api/v1/simulations/{simulation_id}/resume")
def resume_simulation(simulation_id: str):
    _handle(simulation_id)
    return manager.resume(simulation_id)


@app.post("/api/v1/simulations/{simulation_id}/reset")
def reset_simulation(simulation_id: str):
    _handle(simulation_id)
    return manager.reset(simulation_id)


@app.get("/api/v1/simulations/{simulation_id}/state")
def simulation_state(simulation_id: str):
    return _handle(simulation_id).simulation.snapshot()


@app.post("/api/v1/simulations/{simulation_id}/controls")
def set_controls(simulation_id: str, request: ControlRequest):
    simulation = _handle(simulation_id).simulation
    if request.mode == "manual":
        simulation.set_manual(request.forward, request.left, request.up, request.yaw_rate)
    elif request.mode == "velocity" and request.velocity is not None:
        simulation.set_velocity_target(request.velocity, request.yaw_rate)
    elif request.mode:
        simulation.set_mode(request.mode, request.position, request.yaw)
    elif request.position is not None:
        simulation.set_mode(simulation.flight_mode, request.position, request.yaw)
    return simulation.snapshot()


@app.post("/api/v1/simulations/{simulation_id}/environment")
def set_environment(simulation_id: str, request: WindRequest):
    simulation = _handle(simulation_id).simulation
    simulation.set_wind(request.wind_velocity, request.gust_sigma, request.turbulence)
    return simulation.snapshot()


@app.post("/api/v1/simulations/{simulation_id}/sensors")
def set_sensor(simulation_id: str, request: SensorRequest):
    simulation = _handle(simulation_id).simulation
    changes = {key: value for key, value in request.model_dump().items() if key != "name" and value is not None}
    try:
        simulation.set_sensor(request.name, **changes)
    except KeyError as exc:
        raise HTTPException(404, "Unknown sensor") from exc
    return simulation.snapshot()


@app.post("/api/v1/simulations/{simulation_id}/faults")
def set_faults(simulation_id: str, health: list[float]):
    simulation = _handle(simulation_id).simulation
    simulation.set_motor_health(health)
    return {"motor_health": health}


@app.post("/api/v1/simulations/{simulation_id}/vehicle")
def update_vehicle(simulation_id: str, payload: dict):
    simulation = _handle(simulation_id).simulation
    if "mass" in payload:
        simulation.set_vehicle_mass(float(payload["mass"]))
    return simulation.snapshot()


@app.delete("/api/v1/simulations/{simulation_id}")
def delete_simulation(simulation_id: str):
    manager.stop(simulation_id)
    handle = manager._handles.pop(simulation_id, None)
    if handle is not None:
        handle.simulation.close()
    return {"stopped": simulation_id}


@app.get("/api/v1/simulations/{simulation_id}/telemetry")
def telemetry(simulation_id: str):
    simulation = _handle(simulation_id).simulation
    return simulation.telemetry.preview(4)


@app.get("/api/v1/sensors")
def sensor_catalogue():
    return ["accelerometer", "gyroscope", "gps", "barometer", "magnetometer", "range_down", "range_forward"]


@app.get("/api/v1/missions")
def missions():
    return {"states": ["draft", "validated", "ready", "arming", "takeoff", "en_route", "holding", "landing", "completed", "aborted", "failed"]}


@app.post("/api/v1/routes")
def plan_route(payload: dict):
    from engine.navigation.planner import plan_path
    from engine.physics.worlds import build_world as world_for

    world = world_for(payload.get("world", "urban"))
    result = plan_path(
        payload["start"],
        payload["goal"],
        world,
        float(payload.get("clearance", 0.8)),
        method=payload.get("method", "astar"),
    )
    return result.to_dict()


@app.get("/api/v1/experiments")
def experiments():
    return manager.catalog.list_runs()


@app.post("/api/v1/experiments")
def start_experiment(request: ExperimentRequest):
    path = SCENARIOS / f"{request.scenario}.yaml"
    if not path.exists():
        raise HTTPException(404, "Unknown scenario")
    config = load_scenario(path)
    if request.gust_sigma is not None:
        config.environment.gust_sigma = request.gust_sigma
    return manager.run_monte_carlo(config, request.seeds)


@app.post("/api/v1/tests")
def start_tests():
    if manager.test_status.get("state") == "running":
        return manager.test_status
    manager.run_checks()
    return manager.test_status


@app.get("/api/v1/tests")
def test_results():
    return manager.test_status


@app.get("/api/v1/replays")
def replays():
    return manager.catalog.list_runs()


@app.get("/api/v1/replays/{run_id}")
def replay(run_id: str):
    row = manager.catalog.get(run_id)
    if row is None:
        raise HTTPException(404, "Replay not found")
    preview: dict = {}
    path = Path(row["telemetry_path"]) if row.get("telemetry_path") else None
    if path and path.suffix == ".parquet" and path.exists():
        import pyarrow.parquet as pq

        table = pq.read_table(path)
        data = table.to_pydict()
        stride = max(1, len(data.get("time", [])) // 600)
        preview = {key: values[::stride] for key, values in data.items() if key in {"time", "x", "y", "z", "roll", "pitch", "yaw", "battery_soc"}}
    row["preview"] = preview
    return row


@app.post("/api/v1/reports/{simulation_id}")
def report(simulation_id: str):
    simulation = _handle(simulation_id).simulation
    destination = DATA / "reports" / f"{simulation_id}.pdf"
    columns = simulation.telemetry.columns
    write_report(simulation.result(), columns, destination)
    return FileResponse(destination, media_type="application/pdf", filename=f"{simulation_id}.pdf")


@app.get("/api/v1/weather-presets")
def weather_presets():
    return WEATHER_PRESETS


@app.websocket("/api/v1/simulations/{simulation_id}/stream")
async def stream(socket: WebSocket, simulation_id: str):
    try:
        handle = manager.get(simulation_id)
    except KeyError:
        await socket.close(code=4404)
        return
    await socket.accept()
    queue = manager.hub.subscribe(simulation_id)
    initial = handle.simulation.snapshot()
    await socket.send_json(
        {
            "type": "initial_snapshot",
            "simulation_id": simulation_id,
            "sequence": 0,
            "schema_version": 1,
            "sim_time": initial["sim_time"],
            "data": initial,
        }
    )
    try:
        while True:
            message = await queue.get()
            await socket.send_json(message)
    except WebSocketDisconnect:
        manager.hub.unsubscribe(simulation_id, queue)
    except Exception:
        manager.hub.unsubscribe(simulation_id, queue)
        raise
