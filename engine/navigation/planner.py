"""Grid A* planning on a synthetic occupancy volume."""

from __future__ import annotations

import heapq
from dataclasses import dataclass, field

import numpy as np

from engine.physics.worlds import WorldDefinition


@dataclass
class PlanResult:
    success: bool
    path: list[list[float]] = field(default_factory=list)
    reason: str = ""
    expanded: int = 0

    def to_dict(self) -> dict:
        return {
            "success": self.success,
            "path": self.path,
            "reason": self.reason,
            "expanded": self.expanded,
            "waypoints": len(self.path),
        }


def _segment_hits_box(start: np.ndarray, end: np.ndarray, center: np.ndarray, half: np.ndarray) -> bool:
    direction = end - start
    t_min = 0.0
    t_max = 1.0
    for axis in range(3):
        if abs(float(direction[axis])) < 1e-9:
            if abs(float(start[axis] - center[axis])) > float(half[axis]):
                return False
            continue
        inv = 1.0 / float(direction[axis])
        low = (float(center[axis] - half[axis]) - float(start[axis])) * inv
        high = (float(center[axis] + half[axis]) - float(start[axis])) * inv
        if low > high:
            low, high = high, low
        t_min = max(t_min, low)
        t_max = min(t_max, high)
        if t_min > t_max:
            return False
    return True


def terrain_height(world: WorldDefinition, x: float, y: float) -> float:
    if not world.terrain:
        return 0.0
    xs = np.asarray(world.terrain["xs"], dtype=np.float64)
    ys = np.asarray(world.terrain["ys"], dtype=np.float64)
    heights = np.asarray(world.terrain["heights"], dtype=np.float64)
    if x < xs[0] or x > xs[-1] or y < ys[0] or y > ys[-1]:
        return 0.0
    col = int(np.clip(np.searchsorted(xs, x) - 1, 0, len(xs) - 2))
    row = int(np.clip(np.searchsorted(ys, y) - 1, 0, len(ys) - 2))
    tx = (x - xs[col]) / (xs[col + 1] - xs[col])
    ty = (y - ys[row]) / (ys[row + 1] - ys[row])
    h00 = heights[row, col]
    h10 = heights[row, col + 1]
    h01 = heights[row + 1, col]
    h11 = heights[row + 1, col + 1]
    return float((1 - tx) * (1 - ty) * h00 + tx * (1 - ty) * h10 + (1 - tx) * ty * h01 + tx * ty * h11)


def segment_is_clear(start: np.ndarray, end: np.ndarray, world: WorldDefinition, clearance: float) -> bool:
    start = np.asarray(start, dtype=np.float64)
    end = np.asarray(end, dtype=np.float64)
    for obstacle in world.obstacles:
        center = np.asarray(obstacle.center, dtype=np.float64)
        half = np.asarray(obstacle.half_extents, dtype=np.float64) + clearance
        if _segment_hits_box(start, end, center, half):
            return False
    lower = np.asarray(world.bounds_min, dtype=np.float64)
    upper = np.asarray(world.bounds_max, dtype=np.float64)
    vertical_climb = abs(float(end[0] - start[0])) < 0.25 and abs(float(end[1] - start[1])) < 0.25
    samples = int(np.linalg.norm(end - start) / 0.25) + 1
    for index in range(samples + 1):
        point = start + (end - start) * (index / max(samples, 1))
        if np.any(point < lower - 1e-6) or np.any(point > upper + 1e-6):
            return False
        surface = terrain_height(world, float(point[0]), float(point[1]))
        required = surface + (0.12 if vertical_climb else clearance)
        if point[2] < required:
            return False
    return True


class OccupancyGrid:
    def __init__(self, world: WorldDefinition, clearance: float, resolution: float = 0.5) -> None:
        self.world = world
        self.clearance = clearance
        self.resolution = resolution
        self.origin = np.asarray(world.bounds_min, dtype=np.float64)
        upper = np.asarray(world.bounds_max, dtype=np.float64)
        self.dimensions = np.maximum(1, np.ceil((upper - self.origin) / resolution).astype(int))
        self.blocked = np.zeros(tuple(int(v) for v in self.dimensions), dtype=bool)
        self._paint()

    def _paint(self) -> None:
        for obstacle in self.world.obstacles:
            center = np.asarray(obstacle.center, dtype=np.float64)
            half = np.asarray(obstacle.half_extents, dtype=np.float64) + self.clearance
            low = self.index(center - half)
            high = self.index(center + half)
            slices = tuple(
                slice(max(0, int(low[axis])), min(int(self.dimensions[axis]), int(high[axis]) + 1))
                for axis in range(3)
            )
            self.blocked[slices] = True
        if self.world.terrain:
            xs = range(int(self.dimensions[0]))
            ys = range(int(self.dimensions[1]))
            for ix in xs:
                for iy in ys:
                    center = self.center((ix, iy, 0))
                    ground = terrain_height(self.world, float(center[0]), float(center[1])) + self.clearance
                    max_iz = int((ground - self.origin[2]) / self.resolution)
                    max_iz = int(np.clip(max_iz, 0, self.dimensions[2]))
                    self.blocked[ix, iy, :max_iz] = True

    def index(self, point: np.ndarray) -> tuple[int, int, int]:
        raw = np.floor((np.asarray(point, dtype=np.float64) - self.origin) / self.resolution).astype(int)
        return int(raw[0]), int(raw[1]), int(raw[2])

    def center(self, index: tuple[int, int, int]) -> np.ndarray:
        return self.origin + (np.asarray(index, dtype=np.float64) + 0.5) * self.resolution

    def inside(self, index: tuple[int, int, int]) -> bool:
        return all(0 <= index[axis] < self.dimensions[axis] for axis in range(3))

    def occupied_point(self, point: np.ndarray) -> bool:
        index = self.index(point)
        if not self.inside(index):
            return True
        return bool(self.blocked[index])


def plan_path(
    start: np.ndarray,
    goal: np.ndarray,
    world: WorldDefinition,
    clearance: float,
    *,
    resolution: float = 0.5,
    method: str = "astar",
) -> PlanResult:
    start = np.asarray(start, dtype=np.float64).reshape(3)
    goal = np.asarray(goal, dtype=np.float64).reshape(3)
    if method == "direct":
        if segment_is_clear(start, goal, world, clearance):
            return PlanResult(True, [start.tolist(), goal.tolist()], "direct segment is clear")
        return PlanResult(False, [], "direct segment intersects an obstacle or boundary")

    grid = OccupancyGrid(world, clearance, resolution)
    start_index = _nearest_free(grid, start)
    goal_index = _nearest_free(grid, goal)
    if start_index is None or goal_index is None:
        return PlanResult(False, [], "start or goal has no nearby free cell")

    neighbours = []
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                if dx == dy == dz == 0:
                    continue
                neighbours.append((dx, dy, dz))

    open_heap: list[tuple[float, int, tuple[int, int, int]]] = []
    heapq.heappush(open_heap, (0.0, 0, start_index))
    came: dict[tuple[int, int, int], tuple[int, int, int] | None] = {start_index: None}
    cost = {start_index: 0.0}
    expansions = 0
    goal_center = grid.center(goal_index)
    while open_heap:
        _priority, _tie, current = heapq.heappop(open_heap)
        expansions += 1
        if expansions > 250_000:
            return PlanResult(False, [], "planner exceeded the expansion budget", expansions)
        if current == goal_index:
            path = _reconstruct(came, current, grid, start, goal)
            path = _smooth(path, world, clearance)
            return PlanResult(True, path, "path found", expansions)
        for step in neighbours:
            nxt = (current[0] + step[0], current[1] + step[1], current[2] + step[2])
            if not grid.inside(nxt) or grid.blocked[nxt]:
                continue
            if abs(step[0]) + abs(step[1]) + abs(step[2]) > 1:
                orthogonal = []
                if step[0]:
                    orthogonal.append((current[0] + step[0], current[1], current[2]))
                if step[1]:
                    orthogonal.append((current[0], current[1] + step[1], current[2]))
                if step[2]:
                    orthogonal.append((current[0], current[1], current[2] + step[2]))
                if any((not grid.inside(item)) or grid.blocked[item] for item in orthogonal):
                    continue
            step_cost = float(np.linalg.norm(step)) * resolution
            new_cost = cost[current] + step_cost
            if new_cost + 1e-9 < cost.get(nxt, 1e18):
                cost[nxt] = new_cost
                came[nxt] = current
                heuristic = float(np.linalg.norm(grid.center(nxt) - goal_center))
                heapq.heappush(open_heap, (new_cost + heuristic, expansions, nxt))
    return PlanResult(False, [], "no path exists inside the flight bounds", expansions)


def _nearest_free(grid: OccupancyGrid, point: np.ndarray) -> tuple[int, int, int] | None:
    index = grid.index(point)
    if grid.inside(index) and not grid.blocked[index]:
        return index
    for radius in range(1, 4):
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                for dz in range(-radius, radius + 1):
                    candidate = (index[0] + dx, index[1] + dy, index[2] + dz)
                    if grid.inside(candidate) and not grid.blocked[candidate]:
                        return candidate
    return None


def _reconstruct(came, current, grid: OccupancyGrid, start, goal) -> list[list[float]]:
    nodes = []
    while current is not None:
        nodes.append(grid.center(current).tolist())
        current = came[current]
    nodes.reverse()
    if nodes:
        nodes[0] = start.tolist()
        nodes[-1] = goal.tolist()
    return nodes


def _smooth(path: list[list[float]], world: WorldDefinition, clearance: float) -> list[list[float]]:
    if len(path) < 3:
        return path
    smoothed = [path[0]]
    anchor = 0
    while anchor < len(path) - 1:
        cursor = len(path) - 1
        while cursor > anchor + 1 and not segment_is_clear(
            np.asarray(path[anchor]),
            np.asarray(path[cursor]),
            world,
            clearance * 0.85,
        ):
            cursor -= 1
        smoothed.append(path[cursor])
        anchor = cursor
    return smoothed
