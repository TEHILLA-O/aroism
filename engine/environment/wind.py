"""Wind, density, and scheduled weather.

The wind model is a steady ENU air-velocity vector plus seeded
Ornstein-Uhlenbeck gusts. It is not a CFD solution. Ground effect and rotor
downwash are not modelled.
"""

from __future__ import annotations

import numpy as np

from engine.config import EnvironmentConfig, WindEvent
from engine.math.quaternions import quat_to_rotation_matrix


class Environment:
    def __init__(self, config: EnvironmentConfig, seed: int, schedule: list[WindEvent] | None = None) -> None:
        self.config = config.model_copy(deep=True)
        self.rng = np.random.default_rng(seed)
        self.gust = np.zeros(3)
        self.turbulence = np.zeros(3)
        self.schedule = list(schedule or [])
        self.applied_events: list[str] = []
        self._event_index = 0

    def update(self, sim_time: float, dt: float, altitude: float) -> np.ndarray:
        while self._event_index < len(self.schedule) and sim_time + 1e-9 >= self.schedule[self._event_index].time_s:
            event = self.schedule[self._event_index]
            self.config.wind_velocity = list(event.wind_velocity)
            if event.gust_sigma is not None:
                self.config.gust_sigma = event.gust_sigma
            if event.turbulence is not None:
                self.config.turbulence = event.turbulence
            self.applied_events.append(
                f"t={event.time_s:.2f}s wind set to {event.wind_velocity}"
            )
            self._event_index += 1
        self.gust = self._ou(self.gust, self.config.gust_sigma, self.config.gust_tau, dt)
        self.turbulence = self._ou(
            self.turbulence,
            self.config.turbulence,
            self.config.turbulence_tau,
            dt,
        )
        steady = np.asarray(self.config.wind_velocity, dtype=np.float64)
        shear = 1.0 + self.config.wind_shear_per_metre * max(altitude, 0.0)
        steady = steady * np.array([shear, shear, 1.0])
        return steady + self.gust + self.turbulence

    def _ou(self, state: np.ndarray, sigma: float, tau: float, dt: float) -> np.ndarray:
        if sigma <= 0.0 or tau <= 1e-4:
            return state * 0.0
        decay = np.exp(-dt / tau)
        variance = sigma**2 * (1.0 - np.exp(-2.0 * dt / tau))
        return decay * state + np.sqrt(max(variance, 0.0)) * self.rng.normal(size=3)

    def set_wind(self, velocity: list[float], gust_sigma: float | None = None, turbulence: float | None = None) -> None:
        self.config.wind_velocity = list(velocity)
        if gust_sigma is not None:
            self.config.gust_sigma = gust_sigma
        if turbulence is not None:
            self.config.turbulence = turbulence

    def drag_force(
        self,
        quaternion: np.ndarray,
        velocity_world: np.ndarray,
        wind_world: np.ndarray,
        drag_coefficient: np.ndarray,
        drag_area: np.ndarray,
    ) -> np.ndarray:
        relative = np.asarray(velocity_world, dtype=np.float64) - np.asarray(wind_world, dtype=np.float64)
        rotation = quat_to_rotation_matrix(quaternion)
        relative_body = rotation.T @ relative
        speed = float(np.linalg.norm(relative_body))
        if speed < 1e-6:
            return np.zeros(3)
        coeff = 0.5 * self.config.air_density * drag_coefficient * drag_area * speed
        force_body = -coeff * relative_body
        return rotation @ force_body
