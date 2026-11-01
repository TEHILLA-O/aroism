# Architecture

`Simulation` in `engine/simulation/orchestrator.py` owns one PyBullet client, the vehicle, the environment, the sensors, the estimator, the controller, the mission, and the telemetry buffers. Callers share it through a re-entrant lock because the HTTP thread reads snapshots while the worker thread steps.

The worker in `backend/simulation_manager/manager.py` is a thread per simulation, not a thread per request. A WebSocket subscription does not construct a new world. Reset closes the client and builds another one from the same scenario so the seed starts again from the initial state.

Rates are scheduled with `RateDivider`. It accumulates ideal periods, so a 100 Hz controller inside a 240 Hz physics loop does not drift. The firing time is quantised to the physics grid, which means the control instant can be up to one physics step late. The PID uses the actual elapsed simulation time.

Headless `run()` does not sleep. Interactive mode sleeps after a chunk of steps so the simulation clock stays near the wall clock when the machine can keep up.

Parallel batches use processes. Each process constructs its own `Simulation`. There is no shared PyBullet connection.
