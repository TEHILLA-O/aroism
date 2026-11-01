"""Attitude complementary filter and a position/velocity Kalman filter.

Attitude is estimated from the gyroscope, with accelerometer tilt correction
when the specific-force magnitude is near gravity. Position and velocity use
that attitude to rotate the accelerometer, then accept GPS and barometer
updates. During a GPS outage the horizontal covariance grows. This is not a
claim of statistical consistency under every trajectory.
"""

from __future__ import annotations

import numpy as np

from engine.math.frames import gravity_vector, world_to_body
from engine.math.quaternions import (
    integrate_quaternion,
    quat_normalize,
    quat_to_rotation_matrix,
    quaternion_angle,
)


class StateEstimator:
    def __init__(self, gravity: float, initial_position: np.ndarray, initial_quaternion: np.ndarray) -> None:
        self.gravity = float(gravity)
        self.position = np.asarray(initial_position, dtype=np.float64).copy()
        self.velocity = np.zeros(3)
        self.quaternion = quat_normalize(initial_quaternion)
        self.omega = np.zeros(3)
        self.accel_bias = np.zeros(3)
        self.covariance = np.diag([0.5, 0.5, 0.2, 0.2, 0.2, 0.2]).astype(np.float64)
        self.process_noise = np.diag([0.002, 0.002, 0.002, 0.08, 0.08, 0.08])
        self.gps_noise = np.diag([0.4**2, 0.4**2, 0.6**2])
        self.baro_noise = np.array([[0.2**2]])
        self.attitude_gain = 0.8
        self.last_update_time = 0.0
        self.gps_accepted = 0
        self.gps_rejected = 0

    def reset(self, position: np.ndarray, quaternion: np.ndarray) -> None:
        self.position = np.asarray(position, dtype=np.float64).copy()
        self.velocity[:] = 0.0
        self.quaternion = quat_normalize(quaternion)
        self.omega[:] = 0.0
        self.covariance = np.diag([0.5, 0.5, 0.2, 0.2, 0.2, 0.2]).astype(np.float64)

    def predict(self, accel_body: np.ndarray | None, gyro_body: np.ndarray | None, dt: float) -> None:
        if gyro_body is not None:
            self.omega = np.asarray(gyro_body, dtype=np.float64).reshape(3)
            corrected = self.omega.copy()
            if accel_body is not None:
                corrected = corrected + self._tilt_correction(np.asarray(accel_body, dtype=np.float64))
            self.quaternion = integrate_quaternion(self.quaternion, corrected, dt)
        if accel_body is None:
            acceleration = np.zeros(3)
        else:
            specific = np.asarray(accel_body, dtype=np.float64).reshape(3) - self.accel_bias
            acceleration = quat_to_rotation_matrix(self.quaternion) @ specific + gravity_vector(self.gravity)
        self.velocity = self.velocity + acceleration * dt
        self.position = self.position + self.velocity * dt
        transition = np.eye(6)
        transition[0:3, 3:6] = np.eye(3) * dt
        self.covariance = transition @ self.covariance @ transition.T + self.process_noise * dt

    def _tilt_correction(self, accel_body: np.ndarray) -> np.ndarray:
        magnitude = float(np.linalg.norm(accel_body))
        if abs(magnitude - self.gravity) > 1.5:
            return np.zeros(3)
        measured = accel_body / max(magnitude, 1e-6)
        predicted = world_to_body(self.quaternion, np.array([0.0, 0.0, 1.0]))
        # Specific force points up. This rotation takes the estimated up-axis toward the measurement.
        return self.attitude_gain * np.cross(measured, predicted)

    def update_gps(self, measurement: np.ndarray | None) -> None:
        if measurement is None:
            self.gps_rejected += 1
            return
        self.gps_accepted += 1
        observation = np.zeros((3, 6))
        observation[:, 0:3] = np.eye(3)
        self._update(observation, np.asarray(measurement, dtype=np.float64).reshape(3), self.gps_noise)

    def update_barometer(self, measurement: np.ndarray | None) -> None:
        if measurement is None:
            return
        observation = np.zeros((1, 6))
        observation[0, 2] = 1.0
        self._update(observation, np.array([float(measurement[0])]), self.baro_noise)

    def _update(self, observation: np.ndarray, measurement: np.ndarray, noise: np.ndarray) -> None:
        state = np.concatenate([self.position, self.velocity])
        predicted = observation @ state
        innovation = measurement - predicted
        covariance_h = observation @ self.covariance @ observation.T + noise
        gain = self.covariance @ observation.T @ np.linalg.inv(covariance_h)
        updated = state + gain @ innovation
        identity = np.eye(6)
        self.covariance = (identity - gain @ observation) @ self.covariance
        self.position = updated[0:3]
        self.velocity = updated[3:6]

    def snapshot(self) -> dict:
        return {
            "position": self.position.tolist(),
            "velocity": self.velocity.tolist(),
            "quaternion": self.quaternion.tolist(),
            "omega_body": self.omega.tolist(),
            "position_std": np.sqrt(np.clip(np.diag(self.covariance)[0:3], 0.0, None)).tolist(),
            "velocity_std": np.sqrt(np.clip(np.diag(self.covariance)[3:6], 0.0, None)).tolist(),
        }

    def attitude_error(self, quaternion_true: np.ndarray) -> float:
        return quaternion_angle(self.quaternion, quaternion_true)
