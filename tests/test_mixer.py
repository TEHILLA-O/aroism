"""Rotor allocation and actuator response."""

from __future__ import annotations

import numpy as np
import pytest

from engine.actuators.mixer import Mixer, rotor_forces
from engine.actuators.motors import MotorArray
from engine.config import EnvironmentConfig, VehicleConfig, hover_omega


def test_hover_allocation_balances_weight_and_cancels_torque():
    vehicle = VehicleConfig()
    environment = EnvironmentConfig()
    omega = np.full(4, hover_omega(vehicle, environment))
    thrust, torque, per_rotor = rotor_forces(omega, vehicle, np.ones(4), environment.density_ratio())
    weight = vehicle.mass * environment.gravity
    assert thrust == pytest.approx(weight)
    assert np.allclose(torque, np.zeros(3), atol=1e-8)
    assert np.all(per_rotor > 0.0)


def test_mixer_hover_command_is_nonnegative_and_matches_trim():
    vehicle = VehicleConfig()
    environment = EnvironmentConfig()
    mixer = Mixer(vehicle)
    command = mixer.mix(vehicle.mass * environment.gravity, np.zeros(3), environment.density_ratio())
    assert np.all(command >= 0.0)
    assert np.allclose(command, hover_omega(vehicle, environment), rtol=1e-6)
    assert mixer.saturated is False


def test_positive_roll_torque_loads_the_left_rotors():
    vehicle = VehicleConfig()
    mixer = Mixer(vehicle)
    hover = vehicle.mass * 9.80665
    baseline = mixer.mix(hover, np.zeros(3)) ** 2
    rolled = mixer.mix(hover, np.array([0.05, 0.0, 0.0])) ** 2
    # FL and RL sit at +Y and must carry more thrust for +X torque.
    assert rolled[1] > baseline[1]
    assert rolled[2] > baseline[2]
    assert rolled[0] < baseline[0]
    assert rolled[3] < baseline[3]


def test_yaw_command_uses_reaction_torque_pairs():
    vehicle = VehicleConfig()
    mixer = Mixer(vehicle)
    hover = vehicle.mass * 9.80665
    command = mixer.mix(hover, np.array([0.0, 0.0, 0.02]))
    _thrust, torque, _per = rotor_forces(command, vehicle, np.ones(4), 1.0)
    assert torque[2] > 0.0
    assert abs(torque[0]) < 1e-6
    assert abs(torque[1]) < 1e-6


def test_mixer_never_returns_negative_speed_when_saturated():
    vehicle = VehicleConfig()
    mixer = Mixer(vehicle)
    command = mixer.mix(0.0, np.array([5.0, -5.0, 2.0]))
    assert np.all(command >= 0.0)
    assert mixer.saturated is True


def test_motor_first_order_response_and_saturation():
    vehicle = VehicleConfig()
    motors = MotorArray(vehicle, np.zeros(4))
    motors.set_commands(np.full(4, vehicle.max_rotor_speed * 2.0))
    for _ in range(40):
        motors.step(0.01)
    assert np.all(motors.omega <= vehicle.max_rotor_speed + 1e-8)
    assert np.all(motors.omega > 0.0)
    assert np.all(motors.omega_cmd <= vehicle.max_rotor_speed)


def test_degraded_motor_loses_thrust():
    vehicle = VehicleConfig()
    omega = np.full(4, 700.0)
    healthy, _, _ = rotor_forces(omega, vehicle, np.ones(4), 1.0)
    degraded, _, per = rotor_forces(omega, vehicle, np.array([1, 1, 0.6, 1]), 1.0)
    assert degraded < healthy
    assert np.isclose(per[2], 0.6 * per[0])
