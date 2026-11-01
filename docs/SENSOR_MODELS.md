# Sensors

Every sensor reads the rigid-body state and then applies its own seeded noise, bias, random walk, resolution, saturation, latency, jitter, and dropout. Ideal, noisy, and delivered samples are kept separate. A dropped or denied sample is an explicit status (`dropped`, `unavailable`, `delayed`, `no_return`), not a zero disguised as a measurement.

| Sensor | Ideal quantity | Unit |
| --- | --- | --- |
| Accelerometer | Specific force in the body frame | m/s² |
| Gyroscope | Body angular velocity | rad/s |
| GPS | ENU position | m |
| Barometer | Geometric altitude, plus ISA pressure | m, Pa |
| Magnetometer | Reference field rotated into the body | µT |
| Rangefinders | Ray cast down the body -Z and +X axes | m |

The accelerometer uses kinematic acceleration from the previous physics step, so the first sample of a free-fall run can still show +g. Tests ignore that one-step delay.

GPS is a simplified local-frame GNSS model. Modes are `normal`, `high_noise`, `denied`, and `intermittent` (one second off in every four). It does not simulate satellite geometry or ionospheric delay.

The magnetometer does not return yaw. Heading, if needed, has to be inferred from the body-frame field.

Rays start outside the collision box so the vehicle does not immediately hit itself. No hit is a no-return, not a maximum-range reading pretending to be valid.
