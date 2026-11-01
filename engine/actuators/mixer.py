"""Quadrotor allocation for an X configuration.

The allocation matrix maps squared rotor speeds to collective thrust and
body torque. Unattainable commands are clipped to the nonnegative rotor
speed range. Clipping is reported; it is not hidden.
"""

from __future__ import annotations

import numpy as np

from engine.config import VehicleConfig


def allocation_matrix(vehicle: VehicleConfig) -> np.ndarray:
    positions = vehicle.rotor_positions()
    signs = vehicle.yaw_signs()
    kf = vehicle.thrust_coefficient
    km = vehicle.torque_coefficient
    matrix = np.zeros((4, 4))
    for index in range(4):
        matrix[0, index] = kf
        matrix[1, index] = positions[index, 1] * kf
        matrix[2, index] = -positions[index, 0] * kf
        matrix[3, index] = signs[index] * km
    return matrix


class Mixer:
    def __init__(self, vehicle: VehicleConfig) -> None:
        self.vehicle = vehicle
        self.matrix = allocation_matrix(vehicle)
        self.inverse = np.linalg.inv(self.matrix)
        self.saturated = False
        self.last_command = np.zeros(4)
        self.last_unclipped = np.zeros(4)

    def mix(self, thrust_n: float, torque_nm: np.ndarray, density_ratio: float = 1.0) -> np.ndarray:
        if thrust_n < 0.0:
            thrust_n = 0.0
            self.saturated = True
        else:
            self.saturated = False
        ratio = max(float(density_ratio), 1e-6)
        wrench = np.array(
            [thrust_n, torque_nm[0], torque_nm[1], torque_nm[2]],
            dtype=np.float64,
        )
        omega_sq = self.inverse @ (wrench / ratio)
        self.last_unclipped = omega_sq.copy()
        omega_sq_min = self.vehicle.min_rotor_speed**2
        omega_sq_max = self.vehicle.max_rotor_speed**2
        if np.any(omega_sq < omega_sq_min - 1e-8) or np.any(omega_sq > omega_sq_max + 1e-8):
            self.saturated = True
        omega_sq = np.clip(omega_sq, omega_sq_min, omega_sq_max)
        # A real propeller does not produce negative thrust in this model.
        omega_sq = np.maximum(omega_sq, 0.0)
        self.last_command = np.sqrt(omega_sq)
        return self.last_command.copy()


def rotor_forces(
    omega: np.ndarray,
    vehicle: VehicleConfig,
    health: np.ndarray,
    density_ratio: float,
) -> tuple[float, np.ndarray, np.ndarray]:
    """Return total body-z thrust, body torque, and per-rotor thrust.

    Health scales delivered thrust and reaction torque. The mixer does not
    know about health, so a degraded motor reduces control authority.
    """
    speeds = np.asarray(omega, dtype=np.float64).reshape(4)
    scale = np.asarray(health, dtype=np.float64).reshape(4) * density_ratio
    thrust = scale * vehicle.thrust_coefficient * np.square(speeds)
    reaction = scale * vehicle.torque_coefficient * np.square(speeds) * vehicle.yaw_signs()
    positions = vehicle.rotor_positions()
    # r × [0, 0, T] = [ry T, -rx T, 0]. Reaction torque is already about body Z.
    torque = np.array(
        [
            float(np.dot(positions[:, 1], thrust)),
            float(-np.dot(positions[:, 0], thrust)),
            float(np.sum(reaction)),
        ]
    )
    return float(np.sum(thrust)), torque, thrust
