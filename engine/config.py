"""Vehicle, environment, sensor, and scenario configuration.

Units are SI: metres, seconds, kilograms, radians, newtons, newton-metres.
Quaternions are ``[x, y, z, w]``.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import BaseModel, Field, model_validator

from engine import __version__
from engine.math.frames import density_from_temperature

CONFIG_VERSION = "1"


class RotorSpec(BaseModel):
    name: str
    position: list[float] = Field(min_length=3, max_length=3)
    yaw_sign: float
    spin_sign: float


class VehicleConfig(BaseModel):
    name: str = "research-quad-x"
    mass: float = 1.1
    inertia: list[float] = Field(default_factory=lambda: [0.011, 0.011, 0.020])
    arm_length: float = 0.17
    thrust_coefficient: float = 5.50357e-6
    torque_coefficient: float = 1.10071e-7
    motor_time_constant: float = 0.025
    min_rotor_speed: float = 0.0
    max_rotor_speed: float = 1200.0
    drag_coefficient: list[float] = Field(default_factory=lambda: [1.0, 1.0, 1.3])
    drag_area: list[float] = Field(default_factory=lambda: [0.045, 0.045, 0.08])
    rotational_drag: list[float] = Field(default_factory=lambda: [0.002, 0.002, 0.001])
    collision_half_extents: list[float] = Field(default_factory=lambda: [0.20, 0.20, 0.035])
    battery_capacity_wh: float = 44.0
    battery_reserve_fraction: float = 0.20
    power_coefficient: float = 1.166e-7
    rotors: list[RotorSpec] = Field(default_factory=list)

    @model_validator(mode="after")
    def _fill_rotors_and_check(self) -> VehicleConfig:
        if self.mass <= 0.0:
            raise ValueError("Mass must be positive")
        inertia = np.asarray(self.inertia, dtype=np.float64)
        if inertia.shape != (3,) or np.any(inertia <= 0.0):
            raise ValueError("Inertia diagonal must be three positive values")
        if self.arm_length <= 0.0:
            raise ValueError("Arm length must be positive")
        if self.thrust_coefficient <= 0.0 or self.torque_coefficient <= 0.0:
            raise ValueError("Motor coefficients must be positive")
        if self.min_rotor_speed < 0.0 or self.max_rotor_speed <= self.min_rotor_speed:
            raise ValueError("Rotor speed limits are invalid")
        if not self.rotors:
            half = self.arm_length / np.sqrt(2.0)
            # X layout. yaw_sign is the sign of the reaction torque about +Z.
            # spin_sign is the visual propeller direction about +Z.
            layout = [
                ("FR", [half, -half, 0.0], 1.0, -1.0),
                ("FL", [half, half, 0.0], -1.0, 1.0),
                ("RL", [-half, half, 0.0], 1.0, -1.0),
                ("RR", [-half, -half, 0.0], -1.0, 1.0),
            ]
            self.rotors = [
                RotorSpec(name=name, position=pos, yaw_sign=yaw, spin_sign=spin)
                for name, pos, yaw, spin in layout
            ]
        if len(self.rotors) != 4:
            raise ValueError("This build models a quadrotor with exactly four rotors")
        object.__setattr__(
            self,
            "_position_cache",
            np.asarray([rotor.position for rotor in self.rotors], dtype=np.float64),
        )
        object.__setattr__(
            self,
            "_yaw_cache",
            np.asarray([rotor.yaw_sign for rotor in self.rotors], dtype=np.float64),
        )
        return self

    def inertia_matrix(self) -> np.ndarray:
        return np.diag(np.asarray(self.inertia, dtype=np.float64))

    def rotor_positions(self) -> np.ndarray:
        return self._position_cache

    def yaw_signs(self) -> np.ndarray:
        return self._yaw_cache


class ControllerGains(BaseModel):
    kp_pos: list[float] = Field(default_factory=lambda: [1.15, 1.15, 2.4])
    ki_pos: list[float] = Field(default_factory=lambda: [0.08, 0.08, 0.35])
    kp_vel: list[float] = Field(default_factory=lambda: [2.6, 2.6, 4.5])
    ki_vel: list[float] = Field(default_factory=lambda: [0.45, 0.45, 1.1])
    vel_limit: list[float] = Field(default_factory=lambda: [4.0, 4.0, 2.5])
    acc_limit: list[float] = Field(default_factory=lambda: [5.5, 5.5, 7.0])
    kp_att: list[float] = Field(default_factory=lambda: [5.0, 5.0, 2.2])
    ki_att: list[float] = Field(default_factory=lambda: [0.20, 0.20, 0.08])
    kd_att: list[float] = Field(default_factory=lambda: [0.42, 0.42, 0.22])
    torque_limit: list[float] = Field(default_factory=lambda: [0.7, 0.7, 0.25])
    max_tilt_rad: float = 0.55
    i_limit_pos: list[float] = Field(default_factory=lambda: [1.5, 1.5, 1.5])
    i_limit_vel: list[float] = Field(default_factory=lambda: [2.0, 2.0, 3.0])
    i_limit_att: list[float] = Field(default_factory=lambda: [0.4, 0.4, 0.3])


class ControllerConfig(BaseModel):
    name: str = "cascade-pid"
    version: str = "cascade-pid-1"
    gains: ControllerGains = Field(default_factory=ControllerGains)
    state_source: Literal["ground_truth", "estimated"] = "ground_truth"


class EnvironmentConfig(BaseModel):
    wind_velocity: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    gust_sigma: float = 0.0
    gust_tau: float = 1.5
    turbulence: float = 0.0
    turbulence_tau: float = 0.25
    air_density: float = 1.225
    temperature_k: float = 288.15
    derive_density_from_temperature: bool = False
    gravity: float = 9.80665
    wind_shear_per_metre: float = 0.0
    density_scales_thrust: bool = True
    reference_density: float = 1.225

    @model_validator(mode="after")
    def _density(self) -> EnvironmentConfig:
        if self.gravity <= 0.0:
            raise ValueError("Gravity must be positive")
        if self.air_density <= 0.0 or self.reference_density <= 0.0:
            raise ValueError("Air density must be positive")
        if self.derive_density_from_temperature:
            self.air_density = density_from_temperature(self.temperature_k)
        return self

    def density_ratio(self) -> float:
        if not self.density_scales_thrust:
            return 1.0
        return self.air_density / self.reference_density


class SensorChannelConfig(BaseModel):
    hz: float = 100.0
    noise_std: list[float] | float = 0.0
    bias: list[float] | float = 0.0
    bias_random_walk: list[float] | float = 0.0
    resolution: float = 0.0
    saturation: float | None = None
    latency_s: float = 0.0
    jitter_std_s: float = 0.0
    dropout_probability: float = 0.0


class SensorSuiteConfig(BaseModel):
    imu: SensorChannelConfig = Field(
        default_factory=lambda: SensorChannelConfig(
            hz=200.0,
            noise_std=[0.08, 0.08, 0.08],
            bias=[0.0, 0.0, 0.0],
            bias_random_walk=[0.0, 0.0, 0.0],
            saturation=160.0,
        )
    )
    gyro: SensorChannelConfig = Field(
        default_factory=lambda: SensorChannelConfig(
            hz=200.0,
            noise_std=[0.01, 0.01, 0.01],
            saturation=10.0,
        )
    )
    gps: SensorChannelConfig = Field(
        default_factory=lambda: SensorChannelConfig(
            hz=5.0,
            noise_std=[0.35, 0.35, 0.55],
            bias=[0.0, 0.0, 0.0],
            bias_random_walk=[0.002, 0.002, 0.002],
        )
    )
    barometer: SensorChannelConfig = Field(
        default_factory=lambda: SensorChannelConfig(hz=20.0, noise_std=0.15, bias=0.0)
    )
    magnetometer: SensorChannelConfig = Field(
        default_factory=lambda: SensorChannelConfig(hz=50.0, noise_std=[0.4, 0.4, 0.4])
    )
    rangefinder: SensorChannelConfig = Field(
        default_factory=lambda: SensorChannelConfig(hz=30.0, noise_std=0.02, saturation=20.0)
    )
    magnetic_field_ut: list[float] = Field(default_factory=lambda: [18.0, 42.0, -12.0])
    gps_origin_latitude_deg: float = 37.0
    gps_origin_longitude_deg: float = -122.0
    gps_origin_altitude_m: float = 10.0
    estimator_hz: float = 100.0


class Waypoint(BaseModel):
    position: list[float] = Field(min_length=3, max_length=3)
    speed: float = 2.0
    heading_rad: float | None = None
    hold_s: float = 0.0
    command: Literal["goto", "takeoff", "land", "hold", "rtl", "altitude", "heading"] = "goto"


class SafetyConfig(BaseModel):
    max_altitude: float = 20.0
    min_altitude: float = 0.05
    max_speed: float = 8.0
    max_tilt_rad: float = 0.9
    battery_reserve_fraction: float = 0.2
    max_position_uncertainty: float = 8.0


class MissionConfig(BaseModel):
    commands: list[Waypoint] = Field(default_factory=list)
    safety: SafetyConfig = Field(default_factory=SafetyConfig)
    cruise_speed: float = 2.0
    max_acceleration: float = 2.0
    clearance: float = 0.6
    planner: Literal["direct", "astar"] = "direct"


class WindEvent(BaseModel):
    time_s: float
    wind_velocity: list[float] = Field(min_length=3, max_length=3)
    gust_sigma: float | None = None
    turbulence: float | None = None


class FaultConfig(BaseModel):
    motor_health: list[float] = Field(default_factory=lambda: [1.0, 1.0, 1.0, 1.0])
    gps_mode: Literal["normal", "high_noise", "denied", "intermittent"] = "normal"
    imu_accel_bias: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    imu_gyro_bias: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    control_latency_s: float = 0.0
    battery_capacity_scale: float = 1.0
    wind_schedule: list[WindEvent] = Field(default_factory=list)
    unexpected_obstacle: dict | None = None

    @model_validator(mode="after")
    def _health(self) -> FaultConfig:
        if len(self.motor_health) != 4 or any(value < 0.0 for value in self.motor_health):
            raise ValueError("motor_health must contain four nonnegative scales")
        return self


class ScenarioConfig(BaseModel):
    scenario_id: str = "hover"
    description: str = ""
    seed: int = 1
    duration_s: float | None = 20.0
    physics_hz: float = 240.0
    control_hz: float = 100.0
    telemetry_hz: float = 50.0
    stream_hz: float = 30.0
    world: str = "open_field"
    gui: bool = False
    initial_position: list[float] = Field(default_factory=lambda: [0.0, 0.0, 1.0])
    initial_velocity: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    initial_rpy: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    initial_motors: Literal["hover", "idle"] = "hover"
    flight_mode: Literal[
        "manual",
        "position_hold",
        "altitude_hold",
        "velocity",
        "waypoint",
        "mission",
        "land",
    ] = "position_hold"
    position_target: list[float] = Field(default_factory=lambda: [0.0, 0.0, 1.0])
    yaw_target: float = 0.0
    thrust_enabled: bool = True
    drag_enabled: bool = True
    vehicle: VehicleConfig = Field(default_factory=VehicleConfig)
    environment: EnvironmentConfig = Field(default_factory=EnvironmentConfig)
    sensors: SensorSuiteConfig = Field(default_factory=SensorSuiteConfig)
    controller: ControllerConfig = Field(default_factory=ControllerConfig)
    mission: MissionConfig = Field(default_factory=MissionConfig)
    faults: FaultConfig = Field(default_factory=FaultConfig)

    @model_validator(mode="after")
    def _rates(self) -> ScenarioConfig:
        if self.physics_hz <= 0.0 or self.control_hz <= 0.0:
            raise ValueError("Simulation rates must be positive")
        if self.control_hz - self.physics_hz > 1e-6:
            raise ValueError("Controller rate cannot exceed the physics rate")
        return self

    def fingerprint(self) -> str:
        payload = self.model_dump(mode="json")
        raw = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
        return hashlib.sha256(raw).hexdigest()[:16]

    def metadata(self) -> dict:
        return {
            "scenario_id": self.scenario_id,
            "config_version": CONFIG_VERSION,
            "config_fingerprint": self.fingerprint(),
            "seed": self.seed,
            "physics_hz": self.physics_hz,
            "physics_timestep": 1.0 / self.physics_hz,
            "controller_version": self.controller.version,
            "simulator_version": __version__,
            "world": self.world,
            "environment": self.environment.model_dump(mode="json"),
            "initial_position": self.initial_position,
            "initial_velocity": self.initial_velocity,
            "initial_rpy": self.initial_rpy,
            "duration_s": self.duration_s,
            "state_source": self.controller.state_source,
        }


WEATHER_PRESETS: dict[str, dict] = {
    "calm": {"wind_velocity": [0.0, 0.0, 0.0], "gust_sigma": 0.0, "turbulence": 0.0},
    "light_breeze": {"wind_velocity": [1.6, 0.8, 0.0], "gust_sigma": 0.15, "turbulence": 0.05},
    "strong_crosswind": {"wind_velocity": [8.0, 0.0, 0.0], "gust_sigma": 0.3, "turbulence": 0.1},
    "intermittent_gusts": {"wind_velocity": [3.0, 1.0, 0.0], "gust_sigma": 2.2, "turbulence": 0.2},
    "turbulent": {"wind_velocity": [4.0, -2.0, 0.0], "gust_sigma": 1.0, "turbulence": 1.4},
    "low_density": {
        "wind_velocity": [0.0, 0.0, 0.0],
        "gust_sigma": 0.0,
        "turbulence": 0.0,
        "air_density": 0.9,
        "temperature_k": 310.0,
    },
}


def deep_merge(base: dict, override: dict) -> dict:
    merged = dict(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = deep_merge(merged[key], value)
        else:
            merged[key] = value
    return merged


def default_scenario_dict() -> dict:
    return ScenarioConfig().model_dump(mode="json")


def scenario_from_dict(data: dict) -> ScenarioConfig:
    merged = deep_merge(default_scenario_dict(), data)
    return ScenarioConfig.model_validate(merged)


def load_scenario(path: str | Path) -> ScenarioConfig:
    import yaml

    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    if not isinstance(raw, dict):
        raise ValueError(f"Scenario file must be a mapping: {path}")
    return scenario_from_dict(raw)


def hover_omega(vehicle: VehicleConfig, environment: EnvironmentConfig) -> float:
    """Rotor speed that balances weight when the vehicle is level and stationary."""
    thrust_each = vehicle.mass * environment.gravity / 4.0
    coefficient = vehicle.thrust_coefficient * environment.density_ratio()
    return float(np.sqrt(thrust_each / coefficient))
