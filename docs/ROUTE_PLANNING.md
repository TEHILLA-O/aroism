# Route planning

`plan_path` either tests the straight segment or runs 3D A* on an occupancy grid.

Obstacles are inflated by the requested clearance. The grid also blocks cells below synthetic terrain plus that clearance. Diagonal steps are rejected when they would cut a blocked orthogonal neighbour. If the expansion budget is hit, or the goal is sealed off, the result is `success: false` with a reason. A blocked route is not returned as a path.

Smoothing pulls the polyline with line-of-sight checks. Vertical climbs are allowed to pass through the clearance layer above the ground, because takeoff starts there. Cruise segments are not.

The geometric path is then timed with a trapezoidal speed profile. Cruise speed, corner slowdown, and the acceleration limit are enforced in the sampler. A segment that is too short for the requested end speed is marked infeasible and the end speed is reduced. The vehicle still has to track the trajectory with its real acceleration limits; the sampler does not teleport it.
