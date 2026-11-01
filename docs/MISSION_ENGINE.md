# Mission engine

States: draft, validated, ready, arming, takeoff, en route, holding, landing, completed, aborted, failed.

Illegal transitions raise. Validation plans every segment before arming. If a segment hits an obstacle or leaves the volume, the mission fails before the vehicle is told to fly there.

Commands: takeoff, goto, hold, altitude, heading, return to launch, land. Goto builds a trajectory and publishes position, velocity, and acceleration feedforward. Landing descends and, on contact or a short downward range, cuts the motors and completes.

Safety checks, while a mission is active:

- outside the world bounds or above the altitude ceiling: failed
- tilt beyond the limit for more than 0.6 s: failed
- battery below the reserve during cruise: abort, then return and land
- estimated position standard deviation above the scenario limit: abort
- a non-ground contact with a meaningful normal force: failed

These are scenario constraints. They are not a flight-safety system for a real vehicle.

The mission never assigns the vehicle pose to a waypoint.
