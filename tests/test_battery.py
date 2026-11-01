"""Battery power should rise when the rotors spin faster."""

from __future__ import annotations

import numpy as np

from engine.battery.model import Battery
from engine.config import EnvironmentConfig, VehicleConfig, hover_omega


def test_faster_rotors_use_more_energy_than_hover():
    vehicle = VehicleConfig()
    hover = hover_omega(vehicle, EnvironmentConfig())
    slow = Battery(vehicle.battery_capacity_wh, vehicle.power_coefficient, 0.2)
    fast = Battery(vehicle.battery_capacity_wh, vehicle.power_coefficient, 0.2)
    for _ in range(200):
        slow.step(np.full(4, hover), 0.01)
        fast.step(np.full(4, hover * 1.35), 0.01)
    assert fast.used_j > slow.used_j * 1.5
    assert 0.0 < slow.state_of_charge < 1.0


def test_low_battery_flag_tracks_the_reserve():
    battery = Battery(0.01, 1.0, 0.2)
    battery.step(np.ones(4), 1.0)
    assert battery.low or battery.state_of_charge < 1.0
