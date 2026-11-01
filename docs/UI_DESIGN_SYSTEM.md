# Interface

The laboratory is a full-viewport 3D scene. Navigation is a horizontal workspace strip, not a sidebar.

Workspaces: Flight Deck, Mission Studio, Sensor Lab, Physics Lab, Environment, Experiments, Replay, Research.

The ribbon carries the scenario, the simulation state, the simulation clock, and the render rate. The timeline starts, pauses, resets, and lands. Ctrl/Cmd+K opens the command palette. The inspector can be hidden.

Colour is restrained: graphite background, off-white type, cyan for the live simulation, violet for batch tools, amber for caution, coral for a failed state, emerald for a healthy one. Telemetry uses tabular numerals.

Force arrows in the physics workspace are a display scale. Changing their length does not change the newtons applied in PyBullet.

The disconnected state says the physics engine is offline. It does not animate a stand-in vehicle.
