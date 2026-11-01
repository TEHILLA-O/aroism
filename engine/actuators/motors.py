"""First-order rotor dynamics."""

from __future__ import annotations

import numpy as np

from engine.config import VehicleConfig


class MotorArray:
    """Four independent motors with a first-order speed response and saturation."""

    def __init__(self, vehicle: VehicleConfig, initial_speed: np.ndarray) -> None:
        self.vehicle = vehicle
        self.omega = np.asarray(initial_speed, dtype=np.float64).reshape(4).copy()
        self.omega_cmd = self.omega.copy()
        self.shutdown = np.zeros(4, dtype=bool)

    def set_commands(self, omega_cmd: np.ndarray) -> None:
        command = np.asarray(omega_cmd, dtype=np.float64).reshape(4)
        command = np.clip(command, self.vehicle.min_rotor_speed, self.vehicle.max_rotor_speed)
        command = np.where(self.shutdown, 0.0, command)
        self.omega_cmd = command

    def step(self, dt: float) -> None:
        tau = max(self.vehicle.motor_time_constant, 1e-4)
        alpha = float(np.clip(dt / tau, 0.0, 1.0))
        self.omega = self.omega + alpha * (self.omega_cmd - self.omega)
        self.omega = np.clip(self.omega, self.vehicle.min_rotor_speed, self.vehicle.max_rotor_speed)
        self.omega = np.where(self.shutdown, np.minimum(self.omega, self.omega), self.omega)

    def rpm(self) -> np.ndarray:
        return self.omega * 60.0 / (2.0 * np.pi)
