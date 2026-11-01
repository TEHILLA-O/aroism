"""Batch execution and run comparison."""

from __future__ import annotations

import numpy as np

from engine.config import ScenarioConfig


def summarise(values: list[float]) -> dict:
    array = np.asarray(values, dtype=np.float64)
    count = int(array.size)
    if count == 0:
        return {"n": 0}
    mean = float(np.mean(array))
    std = float(np.std(array, ddof=1)) if count > 1 else 0.0
    error = 1.96 * std / np.sqrt(count) if count > 1 else 0.0
    return {
        "n": count,
        "mean": mean,
        "median": float(np.median(array)),
        "std": std,
        "p05": float(np.percentile(array, 5)),
        "p50": float(np.percentile(array, 50)),
        "p95": float(np.percentile(array, 95)),
        "ci95": [mean - error, mean + error],
        "ci_method": "normal approximation; interpret cautiously for small samples or skewed data",
    }


def rate_summary(flags: list[bool]) -> dict:
    count = len(flags)
    rate = float(np.mean(flags)) if count else 0.0
    # Wilson interval is more honest than a normal interval for rates.
    if count == 0:
        return {"n": 0, "rate": 0.0}
    z = 1.96
    denom = 1.0 + z**2 / count
    centre = (rate + z**2 / (2 * count)) / denom
    margin = z * np.sqrt(rate * (1 - rate) / count + z**2 / (4 * count**2)) / denom
    return {"n": count, "rate": rate, "ci95": [float(centre - margin), float(centre + margin)], "ci_method": "wilson"}


def execute_scenario(config: ScenarioConfig) -> dict:
    from engine.simulation.orchestrator import Simulation

    simulation = Simulation(config)
    try:
        outcome = simulation.run()
        outcome["preview"] = simulation.telemetry.preview(8)
        outcome["seed"] = config.seed
        return outcome
    finally:
        simulation.close()


def run_batch(config: ScenarioConfig, seeds: list[int], workers: int = 1) -> dict:
    configs = []
    for seed in seeds:
        cloned = config.model_copy(deep=True)
        cloned.seed = int(seed)
        configs.append(cloned)
    if workers <= 1:
        runs = [execute_scenario(item) for item in configs]
    else:
        from concurrent.futures import ProcessPoolExecutor

        with ProcessPoolExecutor(max_workers=workers) as pool:
            runs = list(pool.map(execute_scenario, configs))
    rmse = [item["metrics"]["position_rmse_m"] for item in runs]
    energy = [item["metrics"]["energy_j"] for item in runs]
    duration = [item["metrics"]["duration_s"] for item in runs]
    collisions = [item["metrics"]["collision_count"] > 0 for item in runs]
    completed = [bool(item["metrics"].get("mission_completed")) for item in runs]
    return {
        "runs": runs,
        "position_rmse_m": summarise(rmse),
        "energy_j": summarise(energy),
        "duration_s": summarise(duration),
        "collision_rate": rate_summary(collisions),
        "completion_rate": rate_summary(completed),
        "seeds": seeds,
    }


def compare_metrics(left: dict, right: dict) -> dict:
    def delta(key: str) -> float | None:
        a = left.get(key)
        b = right.get(key)
        if a is None or b is None:
            return None
        return float(b) - float(a)

    return {
        "position_rmse_delta_m": delta("position_rmse_m"),
        "energy_delta_j": delta("energy_j"),
        "collision_delta": delta("collision_count"),
        "duration_delta_s": delta("duration_s"),
        "note": "Deltas are right minus left. A small difference is not by itself statistically meaningful.",
    }
