"""Contact log. Severity is a proxy from normal force and speed, not structural damage."""

from __future__ import annotations

import numpy as np


class CollisionLog:
    def __init__(self) -> None:
        self.events: list[dict] = []
        self._last_time: dict[str, float] = {}

    def observe(self, contacts: list[dict], velocity: np.ndarray, sim_time: float) -> list[dict]:
        fresh = []
        speed = float(np.linalg.norm(velocity))
        for contact in contacts:
            name = contact["object"]
            previous = self._last_time.get(name)
            if previous is not None and sim_time - previous < 0.35:
                self._last_time[name] = sim_time
                continue
            self._last_time[name] = sim_time
            event = {
                "time": sim_time,
                "object": name,
                "position": contact["position_on_vehicle"],
                "normal_force_n": contact["normal_force"],
                "impact_speed_m_s": speed,
                "severity_proxy": contact["normal_force"] * max(speed, 0.05),
                "note": "Severity is a recorded proxy, not a structural-damage model.",
            }
            self.events.append(event)
            fresh.append(event)
        return fresh

    @property
    def count(self) -> int:
        return len(self.events)
