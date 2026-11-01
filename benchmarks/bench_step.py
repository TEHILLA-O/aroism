"""Time a single-drone physics step. Run on the machine you are reporting."""

from __future__ import annotations

import time

from engine.config import scenario_from_dict
from engine.simulation.orchestrator import Simulation


def main() -> None:
    config = scenario_from_dict({"scenario_id": "bench", "duration_s": 5, "world": "open_field"})
    simulation = Simulation(config)
    try:
        steps = 2400
        start = time.perf_counter()
        for _ in range(steps):
            simulation.step_once()
        elapsed = time.perf_counter() - start
    finally:
        simulation.close()
    physics_dt = config.physics_hz ** -1
    simulated = steps * physics_dt
    print(f"steps={steps}")
    print(f"wall_s={elapsed:.3f}")
    print(f"steps_per_second={steps / elapsed:.1f}")
    print(f"real_time_factor={simulated / elapsed:.2f}")
    print("This is a single-process measurement, not a hard real-time guarantee.")


if __name__ == "__main__":
    main()
