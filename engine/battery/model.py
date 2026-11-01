"""Empirical rotor power model.

Estimated electrical power of rotor ``i`` is ``k * ω_i³``. Propeller
aerodynamic power scales with the cube of rotor speed, so this is a
documented approximation of electrical power at a fixed motor efficiency.
It is not a measured electrical model and it is not a prediction of real
flight endurance.
"""

from __future__ import annotations

import numpy as np


class Battery:
    def __init__(self, capacity_wh: float, power_coefficient: float, reserve_fraction: float) -> None:
        if capacity_wh <= 0.0:
            raise ValueError("Battery capacity must be positive")
        self.capacity_j = float(capacity_wh) * 3600.0
        self.power_coefficient = float(power_coefficient)
        self.reserve_fraction = float(reserve_fraction)
        self.used_j = 0.0
        self.power_w = 0.0

    def step(self, omega: np.ndarray, dt: float) -> float:
        speeds = np.asarray(omega, dtype=np.float64).reshape(4)
        self.power_w = float(np.sum(self.power_coefficient * np.maximum(speeds, 0.0) ** 3))
        self.used_j += self.power_w * dt
        return self.power_w

    @property
    def state_of_charge(self) -> float:
        return float(np.clip(1.0 - self.used_j / self.capacity_j, 0.0, 1.0))

    @property
    def remaining_wh(self) -> float:
        return self.state_of_charge * self.capacity_j / 3600.0

    @property
    def low(self) -> bool:
        return self.state_of_charge <= self.reserve_fraction

    def snapshot(self) -> dict:
        return {
            "state_of_charge": self.state_of_charge,
            "used_j": self.used_j,
            "used_wh": self.used_j / 3600.0,
            "remaining_wh": self.remaining_wh,
            "power_w": self.power_w,
            "low": self.low,
            "model": "estimated_electrical_power_proportional_to_omega_cubed",
        }
