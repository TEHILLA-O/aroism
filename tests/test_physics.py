"""Physics invariants that do not need a long flight."""

from __future__ import annotations

import numpy as np
import pytest

from engine.config import ScenarioConfig, scenario_from_dict
from engine.simulation.orchestrator import Simulation


def _run(overrides: dict, duration: float) -> tuple[Simulation, dict]:
    config = scenario_from_dict(overrides)
    sim = Simulation(config)
    try:
        result = sim.run(duration)
        return sim, result
    except Exception:
        sim.close()
        raise


def test_free_fall_matches_gravity():
    sim, result = _run(
        {
            "scenario_id": "free_fall",
            "seed": 3,
            "duration_s": 0.6,
            "world": "open_field",
            "initial_position": [0.0, 0.0, 8.0],
            "initial_motors": "idle",
            "thrust_enabled": False,
            "drag_enabled": False,
            "flight_mode": "manual",
            "telemetry_hz": 240,
        },
        0.5,
    )
    try:
        time = sim.telemetry.array("time")
        altitude = sim.telemetry.array("z")
        velocity = sim.telemetry.array("vz")
        gravity = sim.config.environment.gravity
        # Ignore the initial sample and compare with the analytic drop from z0=8.
        mask = time > 0.05
        expected_z = 8.0 - 0.5 * gravity * time[mask] ** 2
        expected_vz = -gravity * time[mask]
        assert np.allclose(altitude[mask], expected_z, atol=0.05)
        assert np.allclose(velocity[mask], expected_vz, atol=0.15)
        assert result["metrics"]["collision_count"] == 0
    finally:
        sim.close()


def test_hover_holds_position():
    sim, result = _run(
        {
            "scenario_id": "hover",
            "seed": 7,
            "duration_s": 6.0,
            "initial_position": [0.0, 0.0, 1.2],
            "position_target": [0.0, 0.0, 1.2],
            "initial_motors": "hover",
            "flight_mode": "position_hold",
            "drag_enabled": True,
        },
        6.0,
    )
    try:
        metrics = result["metrics"]
        assert metrics["position_rmse_m"] < 0.2, metrics
        assert metrics["max_position_error_m"] < 0.45, metrics
        assert metrics["max_tilt_rad"] < 0.35, metrics
        assert metrics["collision_count"] == 0
        final = metrics["final_position"]
        assert final is not None
        assert abs(final[2] - 1.2) < 0.15
    finally:
        sim.close()


def test_altitude_increase():
    sim, _result = _run(
        {
            "scenario_id": "climb",
            "seed": 9,
            "duration_s": 8.0,
            "initial_position": [0.0, 0.0, 1.0],
            "position_target": [0.0, 0.0, 2.2],
            "initial_motors": "hover",
            "flight_mode": "position_hold",
        },
        8.0,
    )
    try:
        final = sim.metrics()["final_position"]
        assert final is not None
        assert final[2] > 1.9
        assert abs(final[0]) < 0.4
        assert abs(final[1]) < 0.4
    finally:
        sim.close()


def test_yaw_torque_turns_the_vehicle():
    config = scenario_from_dict(
        {
            "scenario_id": "yaw",
            "seed": 1,
            "duration_s": 0.8,
            "initial_position": [0.0, 0.0, 1.5],
            "initial_motors": "hover",
            "flight_mode": "manual",
            "thrust_enabled": True,
        }
    )
    sim = Simulation(config)
    try:
        # Bypass the attitude controller and command a pure yaw-torque mix.
        from engine.actuators.mixer import rotor_forces

        hover_thrust = config.vehicle.mass * config.environment.gravity
        speeds = sim.mixer.mix(hover_thrust, np.array([0.0, 0.0, 0.08]), 1.0)
        sim.motors.omega[:] = speeds
        sim.motors.omega_cmd[:] = speeds
        sim._suppress_motors = False
        sim.status = "running"
        yaw_samples = []
        for _ in range(80):
            # Hold the open-loop rotor speeds. step_once would overwrite them.
            total, torque, _ = rotor_forces(sim.motors.omega, config.vehicle, np.ones(4), 1.0)
            sim.world.apply(np.zeros(3), torque, np.array([0.0, 0.0, total]))
            sim.world.step()
            yaw_samples.append(sim.world.read_state().angular_velocity_body[2])
        assert yaw_samples[-1] > 0.2
    finally:
        sim.close()


def test_same_seed_is_repeatable():
    overrides = {
        "scenario_id": "repeat",
        "seed": 21,
        "duration_s": 2.0,
        "initial_position": [0.0, 0.0, 1.2],
        "position_target": [0.2, -0.1, 1.4],
        "environment": {"wind_velocity": [1.0, 0.4, 0.0], "gust_sigma": 0.4, "turbulence": 0.2},
    }
    first, _ = _run(overrides, 2.0)
    second, _ = _run(overrides, 2.0)
    try:
        assert np.allclose(first.telemetry.array("x"), second.telemetry.array("x"), atol=1e-6)
        assert np.allclose(first.telemetry.array("z"), second.telemetry.array("z"), atol=1e-6)
        assert np.allclose(first.telemetry.array("yaw"), second.telemetry.array("yaw"), atol=1e-6)
    finally:
        first.close()
        second.close()


def test_wind_drag_opposes_relative_airflow():
    sim, _ = _run(
        {
            "scenario_id": "wind",
            "seed": 4,
            "duration_s": 1.5,
            "initial_position": [0.0, 0.0, 2.0],
            "position_target": [0.0, 0.0, 2.0],
            "initial_motors": "hover",
            "flight_mode": "manual",
            "environment": {"wind_velocity": [6.0, 0.0, 0.0], "gust_sigma": 0.0},
        },
        0.4,
    )
    try:
        # Stationary airframe in an eastward wind is pushed downwind: drag opposes
        # the vehicle's velocity relative to the air, so the force is eastward.
        assert sim.last_drag[0] > 0.0
    finally:
        sim.close()


def test_invalid_vehicle_is_rejected():
    with pytest.raises(Exception):
        ScenarioConfig.model_validate({"vehicle": {"mass": -1.0}})
