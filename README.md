# RealisticIV

Experimental replacement physics layer for Immersive Vehicles (MTS) 24.0.0 on Minecraft Forge 1.12.2.

> Status: integration prototype. This is not yet a drop-in replacement for the original MTS JAR. Compatibility and in-game multiplayer behavior must be validated against the exact 24.0.0 source and runtime.

## Target
- Minecraft 1.12.2
- Forge 14.23.5.2860
- Java 8
- Immersive Vehicles / MTS 24.0.0 (runtime integration target)

## Build
Use JDK 8 and Gradle 7.3.3 (the CI workflow installs this version):

```bash
gradle build
```

Artifacts are written to `build/libs/`.

## Planned physics
- Fixed-step baseline dynamics (60 Hz)
- Four-corner suspension spring/damper loads (`FourWheelSolver`)
- Per-wheel longitudinal and lateral tire forces with a combined-slip friction circle
- Surface grip scaling, tire steering rotation and yaw-moment aggregation
- Baseline engine torque, gearing, braking, rolling resistance, aerodynamic drag and collision impulse

The Forge entry point is kept separate from MTS internals until the exact 24.0.0 API signatures are verified. No MTS classes are redistributed here.

## License
Project source is provided under MIT. Immersive Vehicles/MTS and third-party vehicle packs retain their own licenses.