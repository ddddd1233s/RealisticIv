# RealisticIV

Experimental replacement physics layer for Immersive Vehicles (MTS) 24.0.0 on Minecraft Forge 1.12.2.

> Status: integration prototype. This is not yet a drop-in replacement for the original MTS JAR. Compatibility and in-game multiplayer behavior must be validated against the exact 24.0.0 runtime.

## Target
- Minecraft 1.12.2
- Forge 14.23.5.2860
- Java 8
- Immersive Vehicles / MTS 24.0.0

## Build
Use JDK 8 and Gradle 7.3.3 (the CI workflow installs this version):

```bash
gradle build
```

Artifacts are written to `build/libs/`.

## Current implementation
- Deterministic 60 Hz planar vehicle dynamics in SI units.
- Four-corner spring/damper load and tire-force solver.
- Per-wheel longitudinal/lateral tire forces with combined-slip friction-circle limiting.
- Wheel rotational inertia and brake torque.
- Surface grip scaling, tire steering rotation and yaw-moment aggregation.
- Baseline engine torque, gearing, braking, rolling resistance, aerodynamic drag and collision impulse.
- Reflection-only MTS 24.0.0 runtime bridge, registered on Forge's server world-tick event.
- Runtime bridge identifies real `EntityVehicleF_Physics` instances and reads their public `getMass()` API.
- Read-only MTS contact adapter traverses `groundDeviceCollective.groundedGroundDevices` and snapshots `PartGroundDevice` local position, contact state, angular velocity, dimensions, and motive/lateral friction values.
- Server diagnostics log the first grounded contact snapshot per vehicle; this is telemetry only and does not yet feed the replacement solver.
- No MTS classes or vehicle-pack assets are redistributed.

## Integration boundary
The runtime bridge is intentionally observational in this commit. It does not replace MTS movement, alter entity velocity, or claim to have completed multiplayer synchronization. This avoids applying two competing physics solvers before the MTS update lifecycle, wheel-contact data, and authoritative network-delta path have been fully traced.

The exact 24.0.0 JAR is inspected by `.github/workflows/inspect-mts-24.yml`. Confirmed API points include `EntityVehicleF_Physics.getMass()`, protected `getForcesAndMotions()`, and `AEntityVehicleD_Moving.addToServerDeltas(...)`. The next integration stage is to hook the server-authoritative vehicle update and map actual ground-device contact data into `FourWheelSolver`.

## License
Project source is provided under MIT. Immersive Vehicles/MTS and third-party vehicle packs retain their own licenses.
