"""Cascaded position, velocity, attitude, and rate control.

The controller emits a collective thrust and a body torque. It never writes
the vehicle pose. Motor mixing is a separate stage.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from engine.config import ControllerConfig, VehicleConfig
from engine.controllers.pid import VectorPID
from engine.math.frames import attitude_error, gravity_vector
from engine.math.quaternions import quat_to_rotation_matrix


@dataclass
class ControlCommand:
    mode: str
    position: np.ndarray | None = None
    velocity: np.ndarray | None = None
    yaw: float | None = None
    yaw_rate: float = 0.0
    velocity_feedforward: np.ndarray | None = None
    acceleration_feedforward: np.ndarray | None = None


@dataclass
class ControlOutput:
    thrust: float
    torque: np.ndarray
    desired_acceleration: np.ndarray
    desired_attitude_error: np.ndarray
    position_error: np.ndarray
    velocity_error: np.ndarray
    collective_limit_hit: bool


class FlightController:
    def __init__(self, vehicle: VehicleConfig, config: ControllerConfig, gravity: float) -> None:
        gains = config.gains
        self.vehicle = vehicle
        self.config = config
        self.gravity = gravity
        zeros = np.zeros(3)
        self.position_pid = VectorPID(
            gains.kp_pos,
            gains.ki_pos,
            zeros,
            output_limit=gains.vel_limit,
            integrator_limit=gains.i_limit_pos,
        )
        self.velocity_pid = VectorPID(
            gains.kp_vel,
            gains.ki_vel,
            zeros,
            output_limit=gains.acc_limit,
            integrator_limit=gains.i_limit_vel,
        )
        self.attitude_integral = np.zeros(3)
        self.saturation_events = 0
        self.last_output: ControlOutput | None = None

    def reset(self) -> None:
        self.position_pid.reset()
        self.velocity_pid.reset()
        self.attitude_integral[:] = 0.0
        self.saturation_events = 0

    def update(
        self,
        *,
        position: np.ndarray,
        quaternion: np.ndarray,
        velocity: np.ndarray,
        omega_body: np.ndarray,
        command: ControlCommand,
        dt: float,
        integrate: bool = True,
    ) -> ControlOutput:
        gains = self.config.gains
        position_error = np.zeros(3)
        velocity_error = np.zeros(3)
        acceleration = np.zeros(3)
        target_yaw = 0.0 if command.yaw is None else float(command.yaw)

        if command.mode in {"position_hold", "altitude_hold", "waypoint", "mission", "land"}:
            target = np.asarray(command.position if command.position is not None else position, dtype=np.float64)
            if command.mode == "altitude_hold":
                target = position.copy()
                target[2] = float(command.position[2] if command.position is not None else position[2])
            position_error = target - position
            velocity_sp = self.position_pid.update(position_error, dt, integrate=integrate)
            if command.velocity_feedforward is not None:
                velocity_sp = velocity_sp + command.velocity_feedforward
            velocity_sp = np.clip(velocity_sp, -np.asarray(gains.vel_limit), np.asarray(gains.vel_limit))
            velocity_error = velocity_sp - velocity
            acceleration = self.velocity_pid.update(velocity_error, dt, integrate=integrate)
        elif command.mode in {"velocity", "manual"}:
            velocity_sp = np.zeros(3) if command.velocity is None else np.asarray(command.velocity, dtype=np.float64)
            velocity_error = velocity_sp - velocity
            acceleration = self.velocity_pid.update(velocity_error, dt, integrate=integrate)
        else:
            acceleration = np.zeros(3)

        if command.acceleration_feedforward is not None:
            acceleration = acceleration + command.acceleration_feedforward
        acceleration = np.clip(acceleration, -np.asarray(gains.acc_limit), np.asarray(gains.acc_limit))

        thrust_accel = acceleration - gravity_vector(self.gravity)
        horizontal = float(np.linalg.norm(thrust_accel[:2]))
        vertical = max(float(thrust_accel[2]), 0.5)
        max_horizontal = vertical * np.tan(gains.max_tilt_rad)
        if horizontal > max_horizontal:
            thrust_accel[:2] *= max_horizontal / horizontal
        thrust = float(self.vehicle.mass * np.linalg.norm(thrust_accel))
        max_thrust = 4.0 * self.vehicle.thrust_coefficient * self.vehicle.max_rotor_speed**2
        collective_hit = thrust > max_thrust
        thrust = float(np.clip(thrust, 0.0, max_thrust))

        rotation = quat_to_rotation_matrix(quaternion)
        desired = _desired_rotation(thrust_accel, target_yaw)
        error = attitude_error(rotation, desired)
        if integrate:
            self.attitude_integral += error * dt
            self.attitude_integral = np.clip(
                self.attitude_integral,
                -np.asarray(gains.i_limit_att),
                np.asarray(gains.i_limit_att),
            )
        inertia = self.vehicle.inertia_matrix()
        torque = (
            -np.asarray(gains.kp_att) * error
            - np.asarray(gains.ki_att) * self.attitude_integral
            - np.asarray(gains.kd_att) * omega_body
            + np.cross(omega_body, inertia @ omega_body)
        )
        limit = np.asarray(gains.torque_limit)
        saturated = bool(np.any(np.abs(torque) > limit) or collective_hit)
        torque = np.clip(torque, -limit, limit)
        if saturated:
            self.saturation_events += 1
        output = ControlOutput(
            thrust=thrust,
            torque=torque,
            desired_acceleration=acceleration,
            desired_attitude_error=error,
            position_error=position_error,
            velocity_error=velocity_error,
            collective_limit_hit=collective_hit,
        )
        self.last_output = output
        return output


def _desired_rotation(thrust_accel: np.ndarray, yaw: float) -> np.ndarray:
    norm = float(np.linalg.norm(thrust_accel))
    if norm < 1e-6:
        z_body = np.array([0.0, 0.0, 1.0])
    else:
        z_body = thrust_accel / norm
    x_candidate = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    y_body = np.cross(z_body, x_candidate)
    if float(np.linalg.norm(y_body)) < 1e-6:
        x_candidate = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
        y_body = np.cross(z_body, x_candidate)
    y_body = y_body / np.linalg.norm(y_body)
    x_body = np.cross(y_body, z_body)
    return np.column_stack((x_body, y_body, z_body))
