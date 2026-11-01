"""Shared sensor sampling: noise, bias, latency, dropout, and saturation.

Each sensor owns a private random generator. Nothing reads the process-wide
NumPy random state.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from engine.config import SensorChannelConfig


@dataclass
class Sample:
    time: float
    ideal: np.ndarray | None
    noisy: np.ndarray | None
    delivered: np.ndarray | None
    status: str
    delivered_time: float | None = None


def _as_vector(value: list[float] | float | np.ndarray, width: int) -> np.ndarray:
    array = np.asarray(value, dtype=np.float64)
    if array.ndim == 0:
        return np.full(width, float(array))
    array = array.reshape(-1)
    if array.size == 1 and width != 1:
        return np.full(width, float(array[0]))
    if array.size != width:
        raise ValueError(f"Expected {width} values, got {array.size}")
    return array


class Sensor:
    def __init__(self, name: str, width: int, config: SensorChannelConfig, seed: int) -> None:
        self.name = name
        self.width = width
        self.config = config
        self.rng = np.random.default_rng(seed)
        self.bias = _as_vector(config.bias, width)
        self.walk = _as_vector(config.bias_random_walk, width)
        self.noise = _as_vector(config.noise_std, width)
        self.queue: deque[tuple[float, np.ndarray | None, np.ndarray | None, str]] = deque()
        self.latest = Sample(time=0.0, ideal=None, noisy=None, delivered=None, status="inactive")
        self.samples: list[Sample] = []
        self._ever_sampled = False

    def reset(self) -> None:
        self.bias = _as_vector(self.config.bias, self.width)
        self.queue.clear()
        self.latest = Sample(time=0.0, ideal=None, noisy=None, delivered=None, status="inactive")
        self.samples.clear()
        self._ever_sampled = False

    def configure(self, **changes: float | list[float]) -> None:
        data = self.config.model_dump()
        data.update(changes)
        self.config = SensorChannelConfig.model_validate(data)
        self.noise = _as_vector(self.config.noise_std, self.width)
        self.walk = _as_vector(self.config.bias_random_walk, self.width)

    def get_metadata(self) -> dict:
        return {
            "name": self.name,
            "width": self.width,
            "hz": self.config.hz,
            "noise_std": self.noise.tolist(),
            "bias": self.bias.tolist(),
            "latency_s": self.config.latency_s,
            "dropout_probability": self.config.dropout_probability,
            "units": self.units,
        }

    @property
    def units(self) -> str:
        return "unspecified"

    def get_status(self) -> str:
        return self.latest.status

    def ideal(self, truth: dict) -> np.ndarray:
        raise NotImplementedError

    def sample(self, truth: dict, sim_time: float, dt: float) -> Sample:
        self._ever_sampled = True
        if np.any(self.walk > 0.0):
            self.bias = self.bias + self.walk * np.sqrt(max(dt, 1e-6)) * self.rng.normal(size=self.width)
        ideal = np.asarray(self.ideal(truth), dtype=np.float64).reshape(self.width)
        if self.config.dropout_probability > 0.0 and self.rng.random() < self.config.dropout_probability:
            noisy = None
            status = "dropped"
        else:
            noisy = ideal + self.bias + self.rng.normal(size=self.width) * self.noise
            if self.config.resolution > 0.0:
                noisy = np.round(noisy / self.config.resolution) * self.config.resolution
            if self.config.saturation is not None:
                noisy = np.clip(noisy, -self.config.saturation, self.config.saturation)
            status = "ok"
        jitter = 0.0
        if self.config.jitter_std_s > 0.0:
            jitter = float(self.rng.normal(0.0, self.config.jitter_std_s))
        ready_at = sim_time + max(0.0, self.config.latency_s + jitter)
        self.queue.append((ready_at, ideal, noisy, status))
        delivered, delivered_status, stamp = self._deliver(sim_time)
        sample = Sample(
            time=sim_time,
            ideal=ideal,
            noisy=None if noisy is None else noisy.copy(),
            delivered=None if delivered is None else delivered.copy(),
            status=delivered_status,
            delivered_time=stamp,
        )
        self.latest = sample
        return sample

    def _deliver(self, sim_time: float) -> tuple[np.ndarray | None, str, float | None]:
        delivered = None
        status = "delayed" if self.queue else "inactive"
        stamp = None
        while self.queue and self.queue[0][0] <= sim_time + 1e-12:
            ready_at, _ideal, noisy, raw_status = self.queue.popleft()
            delivered = None if noisy is None else noisy.copy()
            status = "unavailable" if raw_status == "dropped" else "ok"
            stamp = ready_at
        if delivered is None and self.latest.delivered is not None and status == "delayed":
            return self.latest.delivered, "delayed", self.latest.delivered_time
        return delivered, status, stamp


class IMUAccelerometer(Sensor):
    units = "m/s^2"

    def __init__(self, config: SensorChannelConfig, seed: int) -> None:
        super().__init__("accelerometer", 3, config, seed)

    def ideal(self, truth: dict) -> np.ndarray:
        return np.asarray(truth["specific_force"], dtype=np.float64)


class Gyroscope(Sensor):
    units = "rad/s"

    def __init__(self, config: SensorChannelConfig, seed: int) -> None:
        super().__init__("gyroscope", 3, config, seed)

    def ideal(self, truth: dict) -> np.ndarray:
        return np.asarray(truth["angular_velocity_body"], dtype=np.float64)


class GPS(Sensor):
    """Simplified local-frame GNSS. Not a satellite signal simulator."""

    units = "m"

    def __init__(self, config: SensorChannelConfig, seed: int, mode: str = "normal") -> None:
        super().__init__("gps", 3, config, seed)
        self.mode = mode
        self._intermittent_open = True

    def ideal(self, truth: dict) -> np.ndarray:
        return np.asarray(truth["position"], dtype=np.float64)

    def sample(self, truth: dict, sim_time: float, dt: float) -> Sample:
        if self.mode == "denied":
            sample = Sample(time=sim_time, ideal=self.ideal(truth), noisy=None, delivered=None, status="unavailable")
            self.latest = sample
            return sample
        if self.mode == "intermittent":
            # Deterministic on/off windows of one second, seeded by the clock and stream.
            window = int(np.floor(sim_time)) % 4
            if window == 0:
                sample = Sample(
                    time=sim_time,
                    ideal=self.ideal(truth),
                    noisy=None,
                    delivered=None,
                    status="unavailable",
                )
                self.latest = sample
                return sample
        saved = self.noise.copy()
        if self.mode == "high_noise":
            self.noise = saved * 8.0
        try:
            return super().sample(truth, sim_time, dt)
        finally:
            self.noise = saved


class Barometer(Sensor):
    """Direct altitude sensor with an ISA pressure companion value.

    The altitude channel is what the estimator consumes. Pressure is reported
    in metadata of the latest sample through ``pressure_pa``.
    """

    units = "m"

    def __init__(self, config: SensorChannelConfig, seed: int) -> None:
        super().__init__("barometer", 1, config, seed)
        self.pressure_pa: float | None = None

    def ideal(self, truth: dict) -> np.ndarray:
        return np.array([truth["position"][2]])

    def sample(self, truth: dict, sim_time: float, dt: float) -> Sample:
        from engine.math.frames import isa_pressure_pa

        sample = super().sample(truth, sim_time, dt)
        altitude = truth["position"][2]
        if sample.noisy is not None:
            altitude = float(sample.noisy[0])
        self.pressure_pa = isa_pressure_pa(altitude)
        return sample


class Magnetometer(Sensor):
    """Body-frame measurement of a configurable reference field.

    The reading is the field rotated into the body, not a copy of yaw.
    """

    units = "uT"

    def __init__(self, config: SensorChannelConfig, seed: int, field_ut: np.ndarray) -> None:
        super().__init__("magnetometer", 3, config, seed)
        self.field_ut = np.asarray(field_ut, dtype=np.float64)

    def ideal(self, truth: dict) -> np.ndarray:
        from engine.math.frames import world_to_body

        return world_to_body(truth["quaternion"], self.field_ut)


class Rangefinder(Sensor):
    units = "m"

    def __init__(self, config: SensorChannelConfig, seed: int, axis: str) -> None:
        super().__init__(f"range_{axis}", 1, config, seed)
        self.axis = axis
        self.max_range = config.saturation if config.saturation is not None else 20.0

    def ideal(self, truth: dict) -> np.ndarray:
        key = "range_down" if self.axis == "down" else "range_forward"
        value = truth.get(key)
        if value is None:
            return np.array([self.max_range])
        return np.array([float(value)])

    def sample(self, truth: dict, sim_time: float, dt: float) -> Sample:
        key = "range_down" if self.axis == "down" else "range_forward"
        if truth.get(key) is None:
            sample = Sample(
                time=sim_time,
                ideal=None,
                noisy=None,
                delivered=None,
                status="no_return",
            )
            self.latest = sample
            return sample
        return super().sample(truth, sim_time, dt)


@dataclass
class SensorSuite:
    accelerometer: IMUAccelerometer
    gyroscope: Gyroscope
    gps: GPS
    barometer: Barometer
    magnetometer: Magnetometer
    range_down: Rangefinder
    range_forward: Rangefinder
    history: dict[str, list[Sample]] = field(default_factory=dict)

    def all_sensors(self) -> list[Sensor]:
        return [
            self.accelerometer,
            self.gyroscope,
            self.gps,
            self.barometer,
            self.magnetometer,
            self.range_down,
            self.range_forward,
        ]

    def record(self, sensor: Sensor, sample: Sample) -> None:
        bucket = self.history.setdefault(sensor.name, [])
        bucket.append(sample)
        if len(bucket) > 4000:
            del bucket[:1000]
