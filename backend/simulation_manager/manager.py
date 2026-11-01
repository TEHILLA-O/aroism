"""One process-local simulation worker per active experiment.

Each Simulation owns its own PyBullet client. Workers do not share a physics
world. Interactive pacing sleeps on the wall clock only after a fixed chunk
of physics steps, so the physics timestep stays explicit.
"""

from __future__ import annotations

import threading
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path

from backend.storage.catalog import Catalog
from backend.streaming.hub import StreamHub
from engine.config import ScenarioConfig, scenario_from_dict
from engine.experiment.batch import run_batch
from engine.simulation.orchestrator import Simulation


@dataclass
class Handle:
    simulation: Simulation
    stop: threading.Event = field(default_factory=threading.Event)
    thread: threading.Thread | None = None
    last_collisions: int = 0


class SimulationManager:
    def __init__(self, data_dir: Path, max_simulations: int = 2) -> None:
        self.data_dir = data_dir
        self.max_simulations = max_simulations
        self.catalog = Catalog(data_dir / "catalog.sqlite")
        self.hub = StreamHub()
        self._handles: dict[str, Handle] = {}
        self._lock = threading.Lock()
        self.test_status: dict = {"state": "idle", "results": []}

    def attach_loop(self, loop) -> None:
        self.hub.loop = loop

    def create(self, config: ScenarioConfig) -> tuple[str, dict]:
        with self._lock:
            alive = [item for item in self._handles.values() if item.simulation.status in {"ready", "running", "paused"}]
            if len(alive) >= self.max_simulations:
                raise RuntimeError("Too many active simulations for this machine")
            simulation_id = uuid.uuid4().hex[:12]
            simulation = Simulation(config)
            self._handles[simulation_id] = Handle(simulation=simulation)
        return simulation_id, simulation.snapshot()

    def get(self, simulation_id: str) -> Handle:
        handle = self._handles.get(simulation_id)
        if handle is None:
            raise KeyError(simulation_id)
        return handle

    def start(self, simulation_id: str) -> dict:
        handle = self.get(simulation_id)
        handle.simulation.status = "running"
        handle.stop.clear()
        if handle.thread is None or not handle.thread.is_alive():
            handle.thread = threading.Thread(target=self._loop, args=(simulation_id,), daemon=True)
            handle.thread.start()
        return handle.simulation.snapshot()

    def pause(self, simulation_id: str) -> dict:
        handle = self.get(simulation_id)
        if handle.simulation.status == "running":
            handle.simulation.status = "paused"
        return handle.simulation.snapshot()

    def resume(self, simulation_id: str) -> dict:
        return self.start(simulation_id)

    def reset(self, simulation_id: str) -> dict:
        handle = self.get(simulation_id)
        config = handle.simulation.config
        handle.stop.set()
        if handle.thread is not None:
            handle.thread.join(timeout=2.0)
        handle.simulation.close()
        handle.simulation = Simulation(config)
        handle.stop = threading.Event()
        handle.thread = None
        handle.last_collisions = 0
        return handle.simulation.snapshot()

    def stop(self, simulation_id: str) -> None:
        handle = self._handles.get(simulation_id)
        if handle is None:
            return
        handle.stop.set()
        handle.simulation.status = "stopped"
        if handle.thread is not None and handle.thread is not threading.current_thread():
            handle.thread.join(timeout=2.0)
        self._persist(simulation_id)

    def _loop(self, simulation_id: str) -> None:
        handle = self._handles[simulation_id]
        simulation = handle.simulation
        steps = max(1, int(round(simulation.config.physics_hz / simulation.config.stream_hz)))
        while not handle.stop.is_set():
            simulation = handle.simulation
            if simulation.status != "running":
                if simulation.status in {"completed", "failed", "stopped"}:
                    break
                time.sleep(0.05)
                continue
            started = time.perf_counter()
            for _ in range(steps):
                if simulation.status != "running" or handle.stop.is_set():
                    break
                simulation.step_once()
            snapshot = simulation.snapshot()
            self.hub.publish(simulation_id, "physics_state", snapshot)
            if snapshot["collisions"] != handle.last_collisions:
                handle.last_collisions = snapshot["collisions"]
                self.hub.publish(simulation_id, "collision", snapshot)
            elapsed = time.perf_counter() - started
            budget = steps * simulation.physics_dt
            if elapsed < budget:
                time.sleep(budget - elapsed)
        self._persist(simulation_id)

    def _persist(self, simulation_id: str) -> None:
        handle = self._handles.get(simulation_id)
        if handle is None:
            return
        simulation = handle.simulation
        folder = self.data_dir / "telemetry" / simulation_id
        folder.mkdir(parents=True, exist_ok=True)
        telemetry_path = folder / "telemetry.parquet"
        try:
            if len(simulation.telemetry):
                simulation.telemetry.to_parquet(telemetry_path)
                simulation.telemetry.to_csv(folder / "telemetry.csv")
        except Exception:
            telemetry_path = folder / "telemetry.csv"
        meta = simulation.config.metadata()
        self.catalog.upsert(
            simulation_id,
            meta,
            simulation.metrics(),
            simulation.status,
            str(telemetry_path),
        )

    def shutdown(self) -> None:
        for simulation_id in list(self._handles):
            self.stop(simulation_id)
            self._handles[simulation_id].simulation.close()

    def run_checks(self) -> None:
        self.test_status = {"state": "running", "results": []}

        def work() -> None:
            cases = [
                {"scenario_id": "free_fall", "duration_s": 0.5, "initial_position": [0, 0, 8], "initial_motors": "idle", "thrust_enabled": False, "drag_enabled": False, "flight_mode": "manual"},
                {"scenario_id": "hover", "duration_s": 4.0, "initial_position": [0, 0, 1.2], "position_target": [0, 0, 1.2], "flight_mode": "position_hold"},
                {"scenario_id": "climb", "duration_s": 6.0, "initial_position": [0, 0, 1.0], "position_target": [0, 0, 2.0], "flight_mode": "position_hold"},
            ]
            results = []
            for case in cases:
                config = scenario_from_dict(case)
                simulation = Simulation(config)
                try:
                    outcome = simulation.run()
                    metrics = outcome["metrics"]
                    if case["scenario_id"] == "free_fall":
                        passed = metrics["final_position"] is not None and metrics["final_position"][2] < 7.0
                    elif case["scenario_id"] == "hover":
                        passed = metrics["position_rmse_m"] < 0.25
                    else:
                        passed = metrics["final_position"] is not None and metrics["final_position"][2] > 1.6
                    results.append({"name": case["scenario_id"], "passed": passed, "metrics": metrics, "thresholds": "see docs/VALIDATION.md"})
                except Exception as exc:
                    results.append({"name": case["scenario_id"], "passed": False, "error": str(exc)})
                finally:
                    simulation.close()
            self.test_status = {"state": "finished", "results": results}

        threading.Thread(target=work, daemon=True).start()

    def run_monte_carlo(self, config: ScenarioConfig, seeds: list[int]) -> dict:
        summary = run_batch(config, seeds, workers=1)
        summary.pop("runs", None)
        return summary
