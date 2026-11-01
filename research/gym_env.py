"""Gymnasium interface for controlled learning experiments.

Tasks use the same physics as the interactive simulator. A learned policy is
not included; the PID flight controller is the baseline. No sim-to-real claim
is made.
"""

from __future__ import annotations

from typing import Any

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from engine.config import ScenarioConfig, scenario_from_dict
from engine.math.frames import euler_from_quaternion
from engine.simulation.orchestrator import Simulation


class AeroSimEnv(gym.Env):
    """Hover, waypoint, wind-rejection, and obstacle-avoidance tasks.

    Observation modes:
    - ground_truth: position, velocity, euler, body rates
    - noisy: latest delivered accelerometer, gyro, and GPS, with zeros if missing
    - estimated: estimator position, velocity, and euler

    Action modes:
    - velocity: world velocity and yaw rate. The low-level controller allocates rotors.
    - attitude_rate: body rate and collective thrust fraction. Harder, more direct.
    - motors: four normalised rotor commands. Full allocation responsibility.
    """

    metadata = {"render_modes": []}

    def __init__(
        self,
        task: str = "hover",
        observation: str = "ground_truth",
        action: str = "velocity",
        scenario: dict | None = None,
        max_steps: int = 400,
        physics_substeps: int = 12,
    ) -> None:
        super().__init__()
        self.task = task
        self.observation_mode = observation
        self.action_mode = action
        self.max_steps = max_steps
        self.physics_substeps = physics_substeps
        self.base_scenario = scenario or {}
        self.simulation: Simulation | None = None
        self.steps = 0
        self.target = np.array([0.0, 0.0, 1.2])
        self.action_space = self._action_space()
        self.observation_space = spaces.Box(low=-np.inf, high=np.inf, shape=(12,), dtype=np.float32)

    def _action_space(self) -> spaces.Box:
        if self.action_mode == "motors":
            return spaces.Box(low=0.0, high=1.0, shape=(4,), dtype=np.float32)
        if self.action_mode == "attitude_rate":
            return spaces.Box(low=-1.0, high=1.0, shape=(4,), dtype=np.float32)
        return spaces.Box(low=-1.0, high=1.0, shape=(4,), dtype=np.float32)

    def _scenario(self, seed: int) -> ScenarioConfig:
        overrides = {
            "scenario_id": f"gym-{self.task}",
            "seed": seed,
            "duration_s": 10_000.0,
            "flight_mode": "velocity" if self.action_mode == "velocity" else "manual",
            "initial_position": [0.0, 0.0, 1.2],
            "position_target": self.target.tolist(),
            "initial_motors": "hover",
            "world": "open_field" if self.task != "avoid" else "urban",
            "controller": {"state_source": "estimated" if self.observation_mode == "estimated" else "ground_truth"},
        }
        if self.task == "wind":
            overrides["environment"] = {"wind_velocity": [3.0, 1.0, 0.0], "gust_sigma": 0.6}
        if self.task == "waypoint":
            overrides["position_target"] = [3.0, 2.0, 1.5]
            self.target = np.array([3.0, 2.0, 1.5])
        merged = dict(self.base_scenario)
        merged.update(overrides)
        return scenario_from_dict(merged)

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        super().reset(seed=seed)
        if self.simulation is not None:
            self.simulation.close()
        used = int(seed if seed is not None else np.random.SeedSequence().entropy)
        self.simulation = Simulation(self._scenario(used))
        self.simulation.status = "running"
        self.steps = 0
        observation = self._observe()
        return observation, {"seed": used, "task": self.task}

    def step(self, action):
        if self.simulation is None:
            raise RuntimeError("Call reset() before step()")
        command = np.asarray(action, dtype=np.float64).reshape(-1)
        self._apply_action(command)
        for _ in range(self.physics_substeps):
            self.simulation.step_once()
        self.steps += 1
        observation = self._observe()
        position = np.asarray(self.simulation.snapshot()["position"])
        velocity = np.asarray(self.simulation.snapshot()["linear_velocity"])
        euler = np.asarray(self.simulation.snapshot()["euler_rpy"])
        error = float(np.linalg.norm(position - self.target))
        tilt = float(np.hypot(euler[0], euler[1]))
        reward = -error - 0.05 * float(np.linalg.norm(velocity)) - 0.2 * tilt
        crashed = bool(position[2] < 0.05 or tilt > 1.2 or self.simulation.collisions.count > 0)
        truncated = self.steps >= self.max_steps
        terminated = crashed
        info = {"position_error": error, "tilt": tilt, "task": self.task, "action_mode": self.action_mode}
        return observation, float(reward), terminated, truncated, info

    def _apply_action(self, command: np.ndarray) -> None:
        assert self.simulation is not None
        if self.action_mode == "velocity":
            velocity = np.array([command[0], command[1], command[2]]) * 2.0
            self.simulation.direct_actuator = False
            self.simulation.set_velocity_target(velocity.tolist(), yaw_rate=float(command[3]))
            return
        if self.action_mode == "motors":
            self.simulation.set_direct_motors(command[:4].tolist())
            return
        hover = self.simulation.config.vehicle.mass * self.simulation.config.environment.gravity
        collective = hover * (1.0 + 0.45 * float(command[3]))
        rates = (command[:3] * np.array([2.0, 2.0, 1.2])).tolist()
        self.simulation.set_rate_command(rates, collective)

    def _observe(self) -> np.ndarray:
        assert self.simulation is not None
        snap = self.simulation.snapshot()
        if self.observation_mode == "estimated":
            estimate = snap["estimated"]
            euler = euler_from_quaternion(np.asarray(estimate["quaternion"]))
            values = [*estimate["position"], *estimate["velocity"], *euler.tolist(), *estimate["omega_body"]]
        elif self.observation_mode == "noisy":
            sensors = snap["sensors"]
            accel = sensors["accelerometer"]["delivered"] or [0.0, 0.0, 0.0]
            gyro = sensors["gyroscope"]["delivered"] or [0.0, 0.0, 0.0]
            gps = sensors["gps"]["delivered"] or [0.0, 0.0, 0.0]
            values = [*gps, *accel, *gyro, snap["euler_rpy"][2], 0.0, 0.0]
        else:
            values = [*snap["position"], *snap["linear_velocity"], *snap["euler_rpy"], *snap["angular_velocity_body"]]
        return np.asarray(values, dtype=np.float32)

    def close(self):
        if self.simulation is not None:
            self.simulation.close()
            self.simulation = None
