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
- Forge 1.12.2 coremod transformer targets the exact MTS `AEntityVehicleD_Moving.update()` method.
- It injects a read-only callback immediately before `getForcesAndMotions()`, after MTS has refreshed its ground-device collision state.
- The callback reads `groundDeviceCollective.groundedGroundDevices` and groups contacting `PartGroundDevice` entries through MTS's front-left, front-right, rear-left, and rear-right ground-device boxes.
- Each stable corner slot contains averaged local position, angular velocity, dimensions, friction values, and contact count.
- A weak-keyed per-vehicle snapshot cache exposes the latest four-corner data to the next adapter stage.
- The transformer has a bytecode regression test proving the hook is inserted before the MTS force calculation.
- No MTS classes or vehicle-pack assets are redistributed.

## Integration boundary
The injected hook is intentionally observational in this commit. It does not replace MTS movement, alter entity velocity, or claim to have completed multiplayer synchronization. This avoids applying two competing physics solvers before force mapping and the authoritative network-delta path have been fully traced.

The exact 24.0.0 JAR is inspected by `.github/workflows/inspect-mts-24.yml`. Confirmed API points include `EntityVehicleF_Physics.getMass()`, `AEntityVehicleD_Moving.getForcesAndMotions()`, `groundDeviceCollective.groundedGroundDevices`, and `PartGroundDevice` contact fields. The next integration stage is to map the live MTS contacts and vehicle kinematics into the replacement solver, then route its output through MTS movement and server deltas.

## License
Project source is provided under MIT. Immersive Vehicles/MTS and third-party vehicle packs retain their own licenses.
