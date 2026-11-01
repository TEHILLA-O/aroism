# Coordinate systems

## Frames

World frame, ENU:

- +X East
- +Y North
- +Z Up

Body frame, FLU:

- +X Forward
- +Y Left
- +Z Up

Units are SI. Angles used by the integrator are radians. The HUD shows yaw in degrees and labels it as measured from East toward North, because that is the mathematical yaw in this frame. It is not a compass heading from North.

## Attitude

The active rotation from body to world is

```
R = Rz(yaw) Ry(pitch) Rx(roll)
```

A positive pitch tilts thrust toward +X body when the vehicle is otherwise level. A positive roll tilts thrust toward -Y body (to the right). Yaw of `π/2` points the nose North.

Quaternions are `[x, y, z, w]`, the same order PyBullet and current SciPy use. They are normalised after every integration step. `q` and `-q` represent the same rotation; interpolation flips the sign when the dot product is negative so the short path is taken.

## Singularities

Euler angles are for display and for a few setpoints. Pitch near ±90° makes roll and yaw indistinguishable. The estimator and the physics state do not integrate Euler angles. The conversion in `engine/math/frames.py` sets roll to zero and folds the remaining angle into yaw when `cos(pitch)` is near zero. Do not feed that fallback back into a controller as if it were unique.

## Gravity and specific force

Gravity in the world frame is `[0, 0, -g]`.

An ideal accelerometer measures specific force

```
f_body = R^T (a_world - g_world)
```

A stationary level vehicle reads about `[0, 0, +g]`. A vehicle in free fall reads about zero. Tests lock both cases down so a sign error cannot be hidden with a display offset.

PyBullet reports angular velocity in the world frame. Body rate is `R^T ω_world`.

## Local geodetic conversion

GPS can report a latitude, longitude, and altitude relative to a configurable origin using the WGS84 meridional and prime-vertical radii at that latitude. One degree is not treated as a constant distance. The conversion is a local tangent-plane model for flights of a few kilometres, not a global geodesy library.
