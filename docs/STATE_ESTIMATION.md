# State estimation

Two estimators run together.

## Attitude

A complementary filter integrates the gyroscope and adds a correction from the accelerometer when the specific-force magnitude is near `g`:

```
ω_corr = ω + k (â × ẑ_body)
```

`ẑ_body` is the estimated world-up axis expressed in the body. The correction is disabled during large specific-force transients so a real acceleration is not treated as tilt.

## Position and velocity

A linear Kalman filter uses the attitude estimate to rotate specific force into the world and remove gravity:

```
a = R f_body + g_world
```

Prediction is a constant-acceleration step. GPS updates position. The barometer updates altitude only. During a GPS outage the horizontal covariance grows because process noise keeps integrating and the position update is skipped. The filter is not claimed to be statistically consistent on every trajectory; the outage test only checks that the reported variance increases.

The controller can close the loop on this estimate instead of the truth state. That is how `scenarios/gps_outage.yaml` is meant to be read: the estimate will drift, and the covariance is part of the result, not a guarantee of position.
