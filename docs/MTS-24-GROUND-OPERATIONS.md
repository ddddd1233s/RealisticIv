# MTS 24.0.0 ground-operation bytecode notes

Target artifact: `Immersive Vehicles-1.12.2-24.0.0.jar`

Verified source artifact:
- Repository: `ddddd1233s/ivvs`
- Commit: `dc5cbb83f7519e808b0c9beb8abe668f7212426f`
- JAR SHA-1: `064c5c744c156e8f676769b0a51860dda3749b34`
- Class inspected: `minecrafttransportsimulator.entities.instances.AEntityVehicleD_Moving`

This document records bytecode behavior, not a claim that the MTS-native values are SI units.

## Update order

In `AEntityVehicleD_Moving.update()V`, the relevant sequence is:

1. `getForcesAndMotions()`
2. `performGroundOperations()`
3. `moveVehicle()`

The current RealisticIV observer records chassis state after steps 1 and 2. This boundary isolates the net state change caused by ground operations before MTS performs world movement/collision handling in `moveVehicle()`.

## Braking path

At the start of `performGroundOperations()`, when the vehicle is not towed, MTS obtains:

```text
brakeInput = parkingBrakeVar.isActive ? 1 : brakeVar.currentValue
brakingForce = sum(grounded PartGroundDevice.motiveFrictionVar.currentValue)
             + 0.15 * brakeInput * groundDeviceCollective.getNumberBoxesInLiquid()
```

The force is multiplied by `brakingFactorVar.currentValue`. The resulting per-update speed reduction is:

```text
brakingDelta = 20 * brakingForce / currentMass
```

If `brakingDelta > velocity`, MTS zeros `motion.x`, `motion.z`, and the yaw angle in `rotation.angles.y`. Otherwise it scales the horizontal motion components by subtracting a fraction proportional to `brakingDelta / velocity`. MTS then rebuilds `normalizedGroundVelocityVector` and `groundVelocity` from the updated horizontal motion.

Implications:
- `motiveFrictionVar` is an input to MTS's aggregate braking-force formula, not a tire coefficient of friction.
- `brakingForce`, `brakingDelta`, `velocity`, and `currentMass` are MTS-native quantities. Do not label the force as newtons or the delta as m/s² without independent calibration.
- Replacing braking requires bypassing this entire stock braking application, not merely adding another brake force after it; otherwise braking is applied twice.
- Towing changes this path: a towed vehicle receives zero local braking force here.

## Lateral/skidding path

MTS calculates its aggregate skidding input as:

```text
skiddingForce = max(0,
    sum(grounded PartGroundDevice.lateralFrictionVar.currentValue)
    + 0.5 * groundDeviceCollective.getNumberBoxesInLiquid())
```

The value is then used by the remaining `performGroundOperations()` logic when ground speed exceeds the small threshold. The method derives the slip angle from the cross product of normalized ground-velocity and heading vectors, with reverse-direction handling, and applies the resulting correction to vehicle motion/rotation. The exact MTS calculation remains native-unit behavior; it is not a calibrated tire-force model.

Implications:
- `lateralFrictionVar` is an aggregate MTS input, not a dimensionless `mu`.
- A replacement lateral solver must not add its output on top of the stock skidding correction. The stock correction must be conditionally bypassed as one coherent operation.
- Liquid-box terms are explicit additive contributions and must be considered separately from wheel contact.

## Steering path

`getTurningForce()` derives a steering angle from `getSteeringAngle() * 45`, divides by turning wheelbase (or uses the permanent skid-steer special case), then applies MTS speed/steering-factor logic. The resulting value is added to `rotation.angles.y` in `performGroundOperations()`. This is a separate yaw path from the lateral/skidding correction.

A future replacement must explicitly decide whether to own both yaw steering and tire-generated yaw moment. Leaving this stock steering increment active while applying a new yaw moment can double-count yaw response.

## Integration constraints

- Keep `moveVehicle()` intact for now. It performs collision updates and world movement; changing it before mapping all movement and server-delta behavior risks breaking collision resolution and multiplayer synchronization.
- The current transformer observes the post-ground boundary and does not change stock behavior.
- Do not feed MTS aggregate motive/lateral friction values directly into the SI solver's `surfaceGrip`.
- Before replacing stock ground operations, add a guarded server-only mode switch and a bytecode test proving that only the intended call/path is suppressed. Keep the default mode observational until an in-game server/client validation exists.
- Vehicle mass, velocities, steering angles, and force accumulators still need calibration against controlled runtime measurements before SI conversion is asserted.

## Evidence

The notes above were derived from the `javap -c -p` output for the exact JAR listed above, especially `performGroundOperations()`, `getBrakingForce()`, `getSkiddingForce()`, and `getTurningForce()` in `AEntityVehicleD_Moving`. The full inspection report is produced by `.github/workflows/inspect-mts-24.yml`.
