# Vehicle configuration

The default research quadrotor is `VehicleConfig` in `engine/config.py`. See `docs/PHYSICS_MODEL.md` for the numerical values and the hover-trim equation.

Changing mass through the physics inspector calls `changeDynamics` and updates the controller's mass so the thrust feedforward matches. Inertia, arm length, and motor coefficients are part of the scenario file. Editing them during a run without rebuilding the allocation matrix would desynchronise the mixer, so those fields are scenario inputs rather than live sliders.

Parameter checks reject non-positive mass, a non-positive inertia diagonal, a non-positive arm, and a rotor-speed limit that is inverted or negative. The model is a quadrotor: exactly four rotors.

Battery capacity is watt-hours. Power is `k Σ ω³` and is labelled as an estimated electrical power, not shaft power and not a manufacturer discharge curve.
