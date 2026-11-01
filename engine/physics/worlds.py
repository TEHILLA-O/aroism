"""Synthetic worlds shared by physics, planning, and the 3D client.

Geometry is generated procedurally. There are no external copyrighted meshes.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class BoxObstacle:
    name: str
    center: list[float]
    half_extents: list[float]
    color: list[float] = field(default_factory=lambda: [0.35, 0.38, 0.42, 1.0])


@dataclass
class LandingPad:
    name: str
    center: list[float]
    radius: float
    color: list[float] = field(default_factory=lambda: [0.15, 0.55, 0.45, 1.0])


@dataclass
class WorldDefinition:
    name: str
    description: str
    bounds_min: list[float]
    bounds_max: list[float]
    obstacles: list[BoxObstacle] = field(default_factory=list)
    pads: list[LandingPad] = field(default_factory=list)
    terrain: dict | None = None

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "description": self.description,
            "bounds_min": self.bounds_min,
            "bounds_max": self.bounds_max,
            "obstacles": [
                {
                    "name": item.name,
                    "center": item.center,
                    "half_extents": item.half_extents,
                    "color": item.color,
                }
                for item in self.obstacles
            ],
            "pads": [
                {"name": pad.name, "center": pad.center, "radius": pad.radius, "color": pad.color}
                for pad in self.pads
            ],
            "terrain": self.terrain,
        }


def _mountain_terrain(size: float = 40.0, resolution: int = 41) -> dict:
    axis = np.linspace(-size / 2.0, size / 2.0, resolution)
    heights = np.zeros((resolution, resolution))
    for row, y in enumerate(axis):
        for col, x in enumerate(axis):
            ridge = 3.2 * np.exp(-((x - 6.0) ** 2) / 40.0) * np.exp(-((y + 2.0) ** 2) / 55.0)
            hill = 2.4 * np.exp(-((x + 8.0) ** 2 + (y - 7.0) ** 2) / 30.0)
            ripple = 0.35 * np.sin(0.45 * x) * np.cos(0.38 * y)
            heights[row, col] = max(0.0, ridge + hill + ripple)
    return {
        "kind": "heightfield",
        "xs": axis.tolist(),
        "ys": axis.tolist(),
        "heights": heights.tolist(),
        "size": size,
    }


def build_world(name: str) -> WorldDefinition:
    catalogs = {
        "open_field": WorldDefinition(
            name="open_field",
            description="Flat ground and clear airspace for hover and control tests.",
            bounds_min=[-25.0, -25.0, 0.0],
            bounds_max=[25.0, 25.0, 25.0],
            pads=[LandingPad("origin", [0.0, 0.0, 0.01], 1.2)],
        ),
        "wind_field": WorldDefinition(
            name="wind_field",
            description="Open field used for wind and disturbance experiments.",
            bounds_min=[-30.0, -30.0, 0.0],
            bounds_max=[30.0, 30.0, 25.0],
            pads=[LandingPad("origin", [0.0, 0.0, 0.01], 1.2)],
        ),
        "urban": WorldDefinition(
            name="urban",
            description="Simple buildings and a navigable corridor. Synthetic geometry.",
            bounds_min=[-24.0, -24.0, 0.0],
            bounds_max=[24.0, 24.0, 30.0],
            obstacles=[
                BoxObstacle("block-a", [-8.0, 4.0, 4.0], [3.0, 3.0, 4.0], [0.32, 0.36, 0.42, 1]),
                BoxObstacle("block-b", [-8.0, -6.0, 6.0], [3.0, 2.5, 6.0], [0.28, 0.32, 0.38, 1]),
                BoxObstacle("block-c", [2.0, 8.0, 5.0], [4.0, 2.2, 5.0], [0.40, 0.38, 0.36, 1]),
                BoxObstacle("block-d", [7.0, -2.0, 7.0], [2.4, 4.0, 7.0], [0.30, 0.34, 0.40, 1]),
                BoxObstacle("block-e", [6.0, -12.0, 3.0], [3.5, 2.0, 3.0], [0.36, 0.34, 0.32, 1]),
                BoxObstacle("tower", [-2.0, -8.0, 8.0], [1.4, 1.4, 8.0], [0.25, 0.30, 0.36, 1]),
            ],
            pads=[LandingPad("origin", [0.0, 0.0, 0.01], 1.0), LandingPad("east-pad", [14.0, 8.0, 0.01], 1.1)],
        ),
        "warehouse": WorldDefinition(
            name="warehouse",
            description="Walls, columns, and a constrained interior path.",
            bounds_min=[-12.0, -16.0, 0.0],
            bounds_max=[12.0, 16.0, 8.0],
            obstacles=[
                BoxObstacle("wall-north", [0.0, 15.5, 2.5], [12.0, 0.25, 2.5], [0.33, 0.34, 0.36, 1]),
                BoxObstacle("wall-south", [0.0, -15.5, 2.5], [12.0, 0.25, 2.5], [0.33, 0.34, 0.36, 1]),
                BoxObstacle("wall-east", [11.7, 0.0, 2.5], [0.25, 16.0, 2.5], [0.33, 0.34, 0.36, 1]),
                BoxObstacle("wall-west", [-11.7, 0.0, 2.5], [0.25, 16.0, 2.5], [0.33, 0.34, 0.36, 1]),
                BoxObstacle("col-1", [-4.0, 6.0, 2.5], [0.45, 0.45, 2.5], [0.45, 0.42, 0.32, 1]),
                BoxObstacle("col-2", [4.0, 6.0, 2.5], [0.45, 0.45, 2.5], [0.45, 0.42, 0.32, 1]),
                BoxObstacle("col-3", [-4.0, -4.0, 2.5], [0.45, 0.45, 2.5], [0.45, 0.42, 0.32, 1]),
                BoxObstacle("col-4", [4.0, -4.0, 2.5], [0.45, 0.45, 2.5], [0.45, 0.42, 0.32, 1]),
                BoxObstacle("rack", [0.0, 0.5, 1.2], [1.2, 3.5, 1.2], [0.42, 0.38, 0.30, 1]),
            ],
            pads=[LandingPad("dock", [0.0, -12.0, 0.01], 1.0)],
        ),
        "precision_landing": WorldDefinition(
            name="precision_landing",
            description="Landing targets with boundary obstacles.",
            bounds_min=[-15.0, -15.0, 0.0],
            bounds_max=[15.0, 15.0, 15.0],
            obstacles=[
                BoxObstacle("boundary-n", [0.0, 8.0, 0.4], [6.0, 0.2, 0.4], [0.55, 0.42, 0.22, 1]),
                BoxObstacle("boundary-s", [0.0, -2.0, 0.4], [6.0, 0.2, 0.4], [0.55, 0.42, 0.22, 1]),
                BoxObstacle("boundary-e", [6.0, 3.0, 0.4], [0.2, 5.0, 0.4], [0.55, 0.42, 0.22, 1]),
                BoxObstacle("boundary-w", [-6.0, 3.0, 0.4], [0.2, 5.0, 0.4], [0.55, 0.42, 0.22, 1]),
            ],
            pads=[
                LandingPad("start", [0.0, 0.0, 0.01], 0.8, [0.2, 0.45, 0.55, 1]),
                LandingPad("target", [0.0, 5.0, 0.01], 0.7, [0.15, 0.62, 0.42, 1]),
            ],
        ),
        "mountain": WorldDefinition(
            name="mountain",
            description="Synthetic elevation built from smooth radial hills. Not survey data.",
            bounds_min=[-20.0, -20.0, 0.0],
            bounds_max=[20.0, 20.0, 25.0],
            terrain=_mountain_terrain(),
            pads=[LandingPad("valley", [-14.0, -14.0, 0.02], 1.3)],
        ),
    }
    if name not in catalogs:
        raise KeyError(f"Unknown world '{name}'. Known: {', '.join(sorted(catalogs))}")
    return catalogs[name]


def list_worlds() -> list[dict]:
    return [
        {"name": item.name, "description": item.description}
        for item in (
            build_world("open_field"),
            build_world("urban"),
            build_world("warehouse"),
            build_world("mountain"),
            build_world("precision_landing"),
            build_world("wind_field"),
        )
    ]
