# Demo

1. Start the API and the Vite app as in the README.
2. The default scenario is `hover`. The vehicle is already at 1.2 m with the hover rotor speed. Press Start. It should stay near that point. The HUD altitude is the physics `z`.
3. Switch the camera to chase, then top, then back to orbit.
4. Hold W. The drone pitches and accelerates forward because the controller asked for a forward velocity. Release W. It is commanded to hold the new position.
5. Open Environment and raise the crosswind. The amber drag arrow in the physics workspace, and the motion of the vehicle, should agree with an eastward or westward push.
6. Open Sensor Lab and increase accelerometer noise. The chart is the noisy specific force. The status row is the sensor's own status, not a decorative light.
7. Load `square_mission` or `urban_mission`, press Start, and watch the flown path against the planned line.
8. Load `free_fall` and press Start. With thrust disabled the vehicle drops. That scenario is the gravity check, not a flight mode to recover from.
9. After a run, the catalogue stores telemetry when the simulation stops. Replay lists those runs. Export a PDF from `POST /api/v1/reports/{id}`.

If the page says the physics engine is offline, the API is not reachable on port 8000. Fix that before judging the vehicle.
