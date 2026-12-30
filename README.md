# RealisticIV

Experimental replacement physics layer for Immersive Vehicles (MTS) 25.0.0 on Minecraft Forge 1.12.2.

> Status: integration prototype. This is not yet a drop-in replacement for the original MTS JAR. Compatibility and in-game multiplayer behavior must be validated against the exact 25.0.0 runtime.

## Target
- Minecraft 1.12.2
- Forge 14.23.5.2860
- Java 8
- Immersive Vehicles / MTS 25.0.0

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
- MTS 24.0.0 bytecode confirms `getHeight()` is the scaled wheel diameter (the stock angular-speed calculation divides ground speed by `PI * height`); the adapter therefore exposes radius as `height / 2`.
- MTS `angularVelocity` is accumulated directly into wheel angular position once per vehicle update, so the SI adapter converts the per-tick angular increment to rad/s at the standard 20 TPS rate. Raw MTS values remain available for diagnostics.
- MTS motive/lateral friction variables are aggregate force inputs in the stock braking/skidding routines (the vehicle sums them across grounded devices); they are not dimensionless tire coefficients. The adapter deliberately does not feed them directly into the solver's `surfaceGrip` parameter.
- A weak-keyed per-vehicle snapshot cache exposes the latest four-corner data to the next adapter stage.
- The transformer has a bytecode regression test proving the hook is inserted before the MTS force calculation.
- No MTS classes or vehicle-pack assets are redistributed.

## Integration boundary
The injected hook is intentionally observational in this commit. It does not replace MTS movement, alter entity velocity, or claim to have completed multiplayer synchronization. This avoids applying two competing physics solvers before force mapping and the authoritative network-delta path have been fully traced.

The exact 24.0.0 JAR is inspected by `.github/workflows/inspect-mts-24.yml`. Confirmed API points include `EntityVehicleF_Physics.getMass()`, `AEntityVehicleD_Moving.getForcesAndMotions()`, `groundDeviceCollective.groundedGroundDevices`, and `PartGroundDevice` contact fields. The inspection workflow also archives `PartGroundDevice`, `PartEngine`, and `VehicleGroundDeviceBox` bytecode for unit and update-order verification. The next integration stage is to map the live MTS contacts and vehicle kinematics into the replacement solver, then route its output through MTS movement and server deltas.

## License
Project source is provided under MIT. Immersive Vehicles/MTS and third-party vehicle packs retain their own licenses.


## MTS chassis and engine trace (24.0.0)
The pre-force adapter now also captures a read-only chassis snapshot: MTS-reported mass, current mass, axial velocity, ground velocity, heading-vector components, and the three raw rotation-angle components. These are deliberately exposed in MTS-native form; the adapter does not assume that MTS velocity fields are meters/second or that rotation components map to yaw/pitch/roll without a separate axis/sign verification. The snapshot is cached per vehicle alongside the four wheel groups.

Bytecode inspection of `EntityVehicleF_Physics.getForcesAndMotions()` shows that MTS iterates vehicle parts and calls `PartEngine.addToForceOutput(thrustForce, thrustTorque)` for engines before continuing its own force and motion calculations. The engine routine derives its intermediate output from target RPM, current RPM, gear ratio, axle ratio, fuel/supercharger factors, wheel friction, and driven-wheel state, and updates driven-wheel angular behavior. That intermediate scalar is an MTS internal force quantity, not yet proven to be SI newtons or wheel torque in N·m. RealisticIV therefore records chassis inputs only at this stage and does not substitute its SI tire solver or reinterpret engine output until the remaining unit conversions and force application path are verified.


## Post-force telemetry
The transformer now places a second read-only callback immediately after the virtual `getForcesAndMotions()` call in `AEntityVehicleD_Moving.update()`. The callback snapshots MTS `thrustForce`, `thrustTorque`, `thrustForceValue`, `totalForce`, `totalTorque`, and the resulting `motion` vector. This is intentionally a telemetry boundary: it lets the next adapter stage compare the engine/propeller contribution with MTS's net force and pre-ground-operation motion change without writing into private fields.

The 24.0.0 bytecode shows `getForcesAndMotions()` builds `totalForce` by adding the thrust vector and aerodynamic/gravitational terms, then adds `totalForce / currentMass` to `motion`. It also normalizes the accumulated torque by MTS moment terms before applying it to its rotation state. Therefore these values are MTS-native per-update quantities, not automatically SI newtons, N·m, or rad/s. The next update stage performs `performGroundOperations()` and then `moveVehicle()`; the post-force snapshot occurs before those ground and movement stages. RealisticIV still does not override movement or alter the stock force accumulators.

## Post-ground-operation boundary
The update transformer now also places a read-only callback immediately after the verified `performGroundOperations()` call in `AEntityVehicleD_Moving.update()`. It captures a second chassis snapshot (mass, native velocity fields, heading, rotation and orientation) after MTS has performed its stock brake, lateral/skid and steering work, while still preceding `moveVehicle()`. The pre-force and post-ground snapshots can therefore be compared without guessing how much of the observed motion change came from MTS engine/aero/gravity integration versus ground-device operations. This is telemetry only: it does not modify the stock motion vector or bypass MTS's movement and server-delta path. If the expected ground-operation invocation is absent at runtime, the transformer retains force telemetry and logs that the additional boundary was not installed.

The boundary snapshots now include the raw `motion` vector as well as MTS's axial/ground velocity fields and rotation/orientation angles. Comparing the pre-force, post-force and post-ground snapshots exposes the actual per-update motion-vector change across the stock ground-operation stage; the components remain MTS-native and are not relabeled as m/s or SI accelerations.

A `MtsVehicleKinematicsDelta` helper now computes the component-wise difference between the post-force and post-ground snapshots. `MtsPhysicsHook.getLatestGroundOperationDelta(entity)` exposes the measured motion, axial/ground velocity and rotation/orientation changes across the stock ground-operation stage. These are same-update MTS-native deltas, not SI accelerations or a force estimate; they provide an empirical boundary for the later replacement adapter without modifying the vehicle.


## Guarded MTS ground-operation replacement

The transformer now checks `MtsPhysicsHook.shouldRunStockGroundOperations()` immediately before the MTS `performGroundOperations()` call. The default dispatcher has no replacement registered and therefore always allows stock MTS physics to run.

A server-side integration can register an implementation of `MtsGroundOperationOverride` through `MtsGroundOperationDispatcher.register(...)`. The implementation must apply the complete replacement for braking, lateral grip/skid, and steering/yaw, then return `true` only after successful application. Returning `false`, throwing an exception, running on a client, or having no registered implementation leaves the stock MTS call enabled.

This is deliberately fail-safe. RealisticIV does not register a replacement automatically, and the current solver is not yet wired to this contract. Do not register a partial implementation: skipping the MTS method also skips its complete ground-operation behavior. The post-ground telemetry callback remains at the same update boundary and observes either the successful replacement result or stock MTS result.


## Conservative four-wheel solver input bridge

`MtsWheelSolverInputAdapter` now maps the four stable MTS corner slots (FL, FR, RL, RR) into the SI `FourWheelSolver` DTOs and is cached by the server-side update hook. It transfers only the values whose conversions are currently supported by the 24.0.0 bytecode inspection: wheel radius (MTS height is diameter) and wheel angular speed (radians per 20-TPS update, converted to rad/s). Empty or invalid contacts are marked as not in contact.

This bridge is intentionally **diagnostic-only**, not a force-ready tire adapter. It leaves suspension travel, compression velocity, slip ratio, slip angle, wheel position/orientation, and tire friction uncalibrated. In particular, MTS `motiveFrictionVar` and `lateralFrictionVar` are aggregate ground-operation inputs, not dimensionless tire coefficients; they are not copied into solver grip. The adapted input therefore sets `surfaceGrip = 0`, preventing guessed forces. The MTS animation angular velocity is not copied into `WheelInput.wheelAngularVelocityRadps`; physical spin must come from the separate `WheelSpinState`. The next integration step must establish these missing quantities from verified MTS runtime state or a validated contact model before a replacement can safely be registered.


The bridge also derives each contacting wheel's tread circumferential speed as `radius × angularSpeed` in m/s and exposes it in `AdaptedWheels.wheelCircumferentialSpeedMps`. Invalid/non-contact slots are `NaN`. This is a measured wheel-surface speed, not chassis speed and not a slip ratio: tire slip cannot be inferred until the chassis velocity's MTS units, axes, and reference frame are verified.

## Signed chassis-local velocity bridge (MTS 24.0.0)

The exact-JAR bytecode report now records the relevant EntityVehicleF_Physics.update() and AEntityVehicleD_Moving.performGroundOperations() instructions. In 24.0.0, axialVelocity is assigned from abs(motion · headingVector), while the speed display multiplies it by 20 and the configured speed factor. Ground speed is assigned from the length of the horizontal motion vector. The moving-vehicle code also projects motion onto both headingVector and sideVector for its local movement calculations.

MtsVehicleKinematicsReader now captures sideVector as well. MtsChassisVelocityAdapter converts the per-update motion components to blocks/meters per second at 20 TPS, then projects the signed vector onto normalized heading and side basis vectors. Unlike MTS's absolute axialVelocity, the signed longitudinal value preserves reverse motion. MtsPhysicsHook.getLatestChassisVelocity(entity) exposes this result on the server.

This is a kinematics bridge, not yet a tire-force input. It assumes the standard Minecraft mapping of one block to one meter and the normal 20-TPS vehicle update. The adapter rejects missing, non-finite, or zero-length basis vectors instead of guessing. Runtime validation is still required for rotated vehicles, custom tick rates, airborne motion, and multiplayer synchronization. Wheel tread speed and chassis-local speed are now independently available for a later slip calculation, but slip ratio is not yet wired into the solver and tire grip remains zero.

## Wheel/chassis speed mismatch telemetry

`MtsWheelSpeedMismatchTelemetry` compares the displayed/animated wheel tread circumferential speed (`wheel radius × angular velocity`) with chassis-center longitudinal speed and exposes the magnitude difference through `MtsPhysicsHook.getLatestWheelSpeedMismatch(entity)`. This is a **kinematic consistency diagnostic only**, not a tire-slip measurement.

The exact 24.0.0 `PartGroundDevice.update()` bytecode assigns `angularVelocity` from `getDesiredAngularVelocity()` for grounded wheels. For ordinary wheels, `getDesiredAngularVelocity()` derives the value from vehicle `groundVelocity` and `goingInReverse` (the ground-speed term divided by `PI × wheel diameter`, with reverse sign). Thus MTS wheel angular velocity is derived from chassis speed rather than an independent simulation of wheel spin. Comparing it back to chassis speed is inherently circular and cannot reveal traction loss, wheelspin, or braking lockup. The measurement is retained only to validate MTS's wheel-animation convention and unit conversion.

It has no per-wheel yaw-rate correction and must not be used as signed tire slip, solver slip input, or tire-force input. A real slip model needs an independent wheel angular state integrated from drive/brake torque and wheel inertia. Tire grip remains zero and the stock MTS ground-operation path remains active.


## Independent wheel spin and tire slip foundation

`WheelSpinState` stores an independent wheel angular velocity in rad/s and advances it from drive torque, brake torque, road-reaction torque, wheel inertia, and timestep in SI units. Its one-time rolling seed accepts signed longitudinal speed and radius; it must not be re-seeded every tick because that would erase wheelspin and lockup state.

`TireSlipKinematics` computes signed longitudinal slip ratio and slip angle from that independent wheel spin and contact-patch velocity expressed in the steered wheel's local frame. The contact velocity supplied to it must already include chassis translation and yaw-rate contribution at the wheel location. A low-speed reference prevents singular behavior near standstill.

These are tested physics primitives, not yet live MTS integration. The current MTS adapter now explicitly keeps animation-derived tread speed as diagnostic telemetry and sets solver physical wheel angular velocity to neutral zero. The MTS local coordinate mapping, per-contact velocity including yaw rate, SI drive/brake torque extraction, and tire grip still require validation. Stock MTS ground operations remain enabled.

`ContactPointVelocity` now provides the rigid-body contact-point equation `v_contact = v_reference + omega × r` in world-space SI units, then projects the result onto the steered wheel's forward/lateral axes. It is independent of MTS's unverified rotation-angle component mapping: callers must supply a validated world angular-velocity vector, world contact offset, and wheel axes. Unit tests cover translation-only motion, yaw-rate tangential velocity, steered-axis projection, and invalid inputs. It is not yet called from the MTS hook because the exact 24.0.0 runtime mapping from its rotation/orientation fields to world angular velocity and wheel contact offsets has not been validated.


## Composed wheel-contact slip calculation

`WheelContactSlipAdapter` now composes `ContactPointVelocity` and `TireSlipKinematics`: it first calculates rigid-body contact-point velocity (including the angular-velocity cross offset term), projects it onto the steered wheel axes, and then compares that contact velocity with the independent wheel's circumferential speed. Tests cover yaw-corrected pure rolling, independent wheelspin, and lateral slip angle. This is a connected, tested pure-physics path; it is deliberately not wired to MTS telemetry until MTS world angular velocity, contact offsets, and wheel axes have been verified in a live 24.0.0 runtime. The MTS animation angular velocity remains excluded from physical wheel spin.


## MTS world angular-velocity telemetry

`MtsBasisAngularVelocityEstimator` derives a world-space angular-velocity vector from consecutive `headingVector`/`sideVector` basis snapshots. It reconstructs the third basis axis as `heading × side`, validates the frame, computes the relative rotation matrix, and converts its axis-angle to rad/s using world tick time (20 TPS). `MtsPhysicsHook` now maintains one estimator per server-side vehicle and exposes `getLatestBasisAngularVelocity`. The first sample, invalid basis, and unreasonable time gaps deliberately produce an invalid result rather than fabricated zero angular velocity. This is read-only telemetry; it does not yet feed tire forces or replace MTS ground operations. Runtime validation is still required to confirm that the MTS heading/side vectors are consistently world-space orthonormal basis axes across pitch, roll, and all vehicle types.


## Verified MTS wheel geometry bridge

The 24.0.0 bytecode inspection now supports an evidence-based local-axis mapping. `VehicleGroundDeviceBox.updateMembers()` classifies wheel positions by positive `wheelbasePoint.z` (front) and positive `wheelbasePoint.x` (left). `EntityVehicleF_Physics.update()` rotates local `(0,1,0)` into `verticalVector` and computes `sideVector = verticalVector x headingVector`. Consequently the local MTS wheel-reference point maps into the chassis frame as `heading=z, side=x, up=y`. The wheelbase point itself is initialized from the part definition position multiplied by part scale, then transformed by its parent part placement rotation/position where applicable.

`MtsWheelContactReader.readCornerWheelbasePoints()` reads all devices assigned to the four MTS corner boxes, including airborne/non-grounded wheels. `MtsVehicleGeometryAdapter` transforms these four local reference points through the live MTS heading/side basis and world vehicle origin, and supplies per-wheel forward/lateral axes. The geometry is cached through `MtsPhysicsHook.getLatestVehicleGeometry()`.

This output is explicitly wheel reference/attachment geometry, not the tire-road contact patch. The bridge currently uses zero steering angles because the per-wheel MTS steering angle/sign source has not yet been verified; the pure adapter accepts explicit steering angles and tests their axis rotation. It remains read-only telemetry and does not change stock MTS movement.



## MTS ground-box contact probes (24.0.0)

The exact 24.0.0 `VehicleGroundDeviceBox.updateCollisionStatuses()` bytecode assigns each box's `contactPoint` from `solidBox.localCenter` and subtracts the box height radius from its local Y coordinate. In the same routine, MTS separately rotates/translates `solidBox.globalCenter` using vehicle orientation, rotation, position, and motion offset; the `contactPoint` field itself is not passed through those world transforms. RealisticIV therefore records it as a **vehicle-local lower probe point**, not as a world-space terrain hit or measured tire contact patch.

`MtsGroundContactReader` captures the four stable MTS box slots (FL, FR, RL, RR), their local probe coordinates, and the stock flags `isGrounded`, `isAirborne`, `isBlockedVertically`, `isAbleToDoGroundOperations`, and `isCollided`. The snapshot is cached server-side and exposed through `MtsPhysicsHook.getLatestGroundContacts()`. Zero is treated as MTS's no-point sentinel, consistent with the stock collection's `Point3D.isZero()` checks.

The reader intentionally keeps the flags separate. `collisionDepth` is retained as raw MTS telemetry and is **not** interpreted as suspension compression; the bytecode only assigns it on a specific contacted-entity path. The current result is a contact-probe/state bridge for the suspension stage, not a raycast, terrain-normal measurement, spring displacement, or force-ready tire contact. Stock MTS collision and ground operations remain unchanged.


The next geometry layer, `MtsGroundContactGeometryAdapter`, converts those local lower probes through the same validated MTS heading/side/up frame used by the wheel-reference adapter and caches their world coordinates in `MtsPhysicsHook.getLatestGroundContactGeometry()`. This provides a consistent world-space probe location for later terrain/contact work while preserving all four corner slots and the MTS ground-state flags. Invalid or zero-sentinel points remain invalid; the adapter does not fabricate a position for airborne/missing corners. The result is still only transformed MTS box geometry: no terrain normal, surface material, suspension displacement, or physical contact force is inferred.


### Solid, liquid, and entity contacts are distinct

The 24.0.0 ground-box bytecode resets `isGrounded`, `isAirborne`, `isCollided`, `isAbleToDoGroundOperations`, `isUsingLiquidBoxes`, and `collisionDepth` at the start of each `updateCollisionStatuses()` call. A solid-box entity or block collision can set `isGrounded`; the entity path is tracked separately by `contactedEntity`. Liquid-box collision is evaluated later, sets `isCollided`, updates `collisionDepth` from the liquid box's `currentCollisionDepth.y`, and can also set `isGrounded`. Thus `isGrounded` alone does not mean a tire has a road contact patch, and `collisionDepth` is not a general solid-road suspension displacement.

The reader now captures `contactedEntity` and `isUsingLiquidBoxes` as separate flags. Its conservative `isUsableGroundContact()` gate excludes liquid-box and entity contacts. The world-geometry adapter also refuses to publish the box's local `contactPoint` as a current world probe while liquid boxes are active, because that field is populated by the solid-box detection path and may be stale in a liquid-only tick. This avoids turning water contact or another vehicle collision into tire-road normal load. No compression, road normal, or spring force is inferred from these flags.


## SI suspension travel and damper kinematics

`SuspensionKinematics` converts a measured suspension-axis distance between fixed body-side and moving wheel-side reference points into raw compression, travel-limited compression, and compression velocity in SI units. Positive compression means the wheel has moved toward the body from its configured rest length. The first valid sample seeds history; later samples use the actual supplied timestep. Invalid measurement periods can call `invalidate()` so the next valid sample does not create a false damper-velocity spike. Raw travel remains available separately from the clamped solver input.

This is a tested physics primitive, not a live MTS suspension sensor. Its input must be a real measured suspension length; MTS `collisionDepth`, `contactPoint`, and transformed ground-box probes are not valid substitutes. The current 24.0.0 reader still lacks a verified terrain hit point and suspension-axis displacement, so this class is not yet wired into `MtsPhysicsHook` or `FourWheelSolver`. Until a real measurement source is verified, suspension compression and damping must remain neutral rather than guessed.



## MTS terrain-query API audit (24.0.0)

The exact 24.0.0 JAR exposes terrain-query entry points on `AWrapperWorld`: `getBlockHit(start, end)`, `getHeight(position)`, `isBlockSolid(position, axis)`, and `getBlockSlipperiness(position)`. The ground-device collision path also calls `checkForCollisions(BoundingBox, offset, ...)`, but its boolean result is only a collision decision; it does not itself provide a tire contact point or surface normal.

The ground-box bytecode's `contactPoint` remains a local lower probe derived from the box center and height radius. Its `currentCollisionDepth` is used in the separate entity-overlap path; it is not a general block-terrain suspension measurement. Therefore neither value is promoted to measured suspension travel.

This audit identifies a viable next data source for a terrain-contact stage: query a block hit along a validated wheel/suspension direction, then validate the returned hit position and face/normal against solid-block and liquid rules. It does **not** yet establish suspension displacement. The vehicle wheel reference point is still definition/parent-placement geometry, and the JAR does not expose a proven dynamic suspension-axis endpoint in the currently inspected fields. A terrain ray hit alone cannot distinguish rigid wheel mounting from actual suspension movement. The inspection workflow now archives the bytecode for `BlockHitResult` and `BoundingBoxHitResult` so their exact hit-position/face semantics can be verified before implementation.


## MTS block-ray terrain contact bridge

`MtsTerrainContactAdapter` now calls the exact 24.0.0 `AWrapperWorld.getBlockHit(start, end)` API for eligible solid ground-box probes. It locates the MTS world wrapper reflectively, casts a short world-down ray from just above each lower probe, and records the returned block position, hit position, face-axis token, and block slipperiness. Liquid and non-solid hits are rejected; misses, invalid probes, and non-ground candidates remain invalid. The ray length and start offset are explicit adapter parameters so vehicle-specific calibration can be tested without changing the solver.

The exact-JAR API audit confirms that `BlockHitResult` contains `blockPosition`, `hitPosition`, and `side` fields. The side value is retained as an axis token; it is not promoted to an oriented world normal because the inspected result type does not itself encode a signed normal vector. Surface slipperiness is telemetry only and is not yet converted into tire grip.

This bridge provides a real block-ray hit location for the eligible MTS probe ray, but it does **not** measure the wheel's suspension endpoint, tire contact patch, normal load, or suspension travel. It remains read-only and the stock MTS physics path is unchanged. The live wrapper lookup and ray behavior still require in-game validation against MTS 24.0.0.


### Terrain-clearance rate telemetry

The integration now keeps a per-vehicle, per-corner history of the measured probe-to-hit vertical clearance. When two valid samples have a monotonic interval between 1 microsecond and 0.5 seconds, it reports the clearance change per second in `rateMps`. The first sample, a missing/invalid terrain hit, a backwards timestamp, or an excessive time gap invalidates the rate and reseeds history rather than emitting a spike. This rate describes movement of the chassis-mounted lower probe relative to the sampled terrain; it is **not** suspension damper velocity or wheel travel and is diagnostic only. Access it through `MtsPhysicsHook.getLatestTerrainClearance(vehicle)`.

### Probe-to-terrain clearance telemetry

Each accepted block-ray result now also carries `probeToTerrainVerticalDistanceM`: the signed world-Y difference between the transformed MTS lower ground-box probe and the exact block-ray hit position. Positive values mean the probe is above the hit; negative values are preserved rather than clamped so geometry anomalies remain observable. This is a geometric clearance measurement along the world vertical, not wheel travel, suspension compression, tire deflection, or normal load. It must not be fed into the spring/damper solver as suspension displacement. The value is available per FL/FR/RL/RR corner through the existing cached terrain-contact snapshot. Unit tests cover the measured distance and maintain the exact ray/hit geometry.

### Signed terrain-face normals

The terrain bridge now resolves a signed world-axis unit normal from the MTS hit axis plus the hit coordinate relative to the hit block's unit-cell bounds. It supports all six axis-aligned block faces. Because `BlockHitResult.side` is only an unsigned X/Y/Z axis, a hit whose coordinate is not within tolerance of a corresponding cell face is retained as a geometric hit but marked `normalValid=false`; no normal is guessed. Tests cover all six signed normals and the ambiguous-face case. These normals describe block-face orientation, not a smoothed terrain normal or tire contact patch.


### Terrain-normal clearance geometry

Each accepted block-ray hit now exposes a second signed geometric clearance: the probe-to-hit displacement projected onto the resolved signed block-face normal. It is valid only when the hit coordinate unambiguously identifies one of the six block faces; ambiguous faces keep the normal clearance invalid/NaN. The earlier world-vertical clearance remains available and unchanged. This normal-projected distance is a block-face geometric measurement, not suspension travel, tire deflection, or spring compression; it is not wired into the solver.


The clearance tracker now maintains two independent per-corner time series: world-vertical probe clearance and signed probe clearance projected onto the resolved block-face normal. Each series has its own validity and rate fields and its own history. An ambiguous face normal invalidates only the normal-projected series; it does not discard a valid vertical clearance sample. Both rates retain the same bounded timestep and reseeding rules. These remain geometric diagnostics, not suspension travel or damper velocity.


### Terrain telemetry invalidation

Terrain-hit and clearance caches are now invalidated when a pre-force sample cannot be completed, when vehicle geometry or kinematics are unavailable, or when the reflective MTS block-ray query fails. The per-corner clearance histories are explicitly broken at that boundary, so consumers cannot mistake a previous tick's hit for current contact and the next valid sample seeds a fresh rate instead of spanning an unobserved interval. This is still read-only telemetry; it does not alter stock MTS movement or suspension behavior.

### Terrain-normal test fixture correction

The normal-clearance test fixture now places the ray hit at the upper face of the declared block cell (block Y=-2, hit Y=-1). This keeps the fixture's face axis, block coordinates, and signed outward normal geometrically consistent.


## Suspension-source audit for MTS 24.0.0

The API-inspection workflow now enumerates and disassembles every class in the exact 24.0.0 JAR whose name contains `suspension`, `spring`, `shock`, `grounddevice`, or `wheel`. The resulting candidate list contains only ground-device, wheel-definition, item, and packet classes; there is no dedicated suspension, spring, or shock implementation class in the JAR.

The inspected `PartGroundDevice` state includes `angularPosition`, `prevAngularPosition`, `angularVelocity`, `groundPosition`, `wheelbasePoint`, `contactThisTick`, `zeroReferencePosition`, and `prevLocalOffset`. The bytecode initializes `wheelbasePoint` from the part definition position and scale, then applies parent-part placement transforms. `zeroReferencePosition` and `prevLocalOffset` are seeded from the initial part state. These fields do not provide a moving wheel-side suspension endpoint or a measured spring length. The wheel animation state is not suspension travel.

`VehicleGroundDeviceBox` continues to expose collision geometry and flags (`solidBox`, `liquidBox`, `contactPoint`, `collisionDepth`, `isGrounded`, and related state). Its contact point is derived from the collision box, and its collision depth is not a general spring displacement. The audit therefore confirms that MTS 24.0.0 does not expose a verified native per-wheel suspension-travel measurement through these ground-device APIs.

**Integration decision:** do not wire terrain clearance, `collisionDepth`, `wheelbasePoint`, or wheel animation into `SuspensionKinematics` as measured suspension length. The existing SI spring/damper primitive remains ready for a real length measurement, but a live sensor requires a new independently defined wheel/hub suspension geometry and a calibrated rest length/travel model (or an external vehicle-pack data source). Until that model exists and is validated in-game, suspension travel and damper velocity remain unavailable to the live MTS bridge.

The expanded inspection report is archived by the `Inspect Immersive Vehicles 24.0.0 API` workflow. It includes the candidate class list, signatures, bytecode, and focused suspension/contact evidence.


## Virtual wheel-hub suspension geometry

`VirtualSuspensionGeometry` adds the next independent geometry primitive for a virtual per-wheel suspension. At configuration time it captures a fixed chassis-side mount, a rest hub position, and the resulting normalized suspension travel axis/rest length. Each update must provide the current hub world position from an independently simulated wheel/hub state. The adapter projects mount-to-hub displacement onto the configured axis, rejects samples whose lateral deviation exceeds the configured tolerance, and passes the projected length to `SuspensionKinematics` for raw/clamped travel and damper velocity. Missing or geometrically invalid samples break velocity history so the next valid sample seeds instead of producing a spike.

This is deliberately **not** wired to the current MTS wheel reference points or terrain telemetry. MTS 24.0.0 exposes no verified dynamic hub endpoint; its `wheelbasePoint` remains a static attachment reference in the inspected API. The new class therefore does not manufacture hub movement from block clearance, collision depth, wheel animation, or ground-box probes. A vehicle-pack/configuration layer and an independent hub integrator must supply calibrated mount/rest-hub coordinates and live hub positions before this can become a per-vehicle suspension input. It is a tested geometry/kinematics primitive, not a live MTS suspension sensor or active force path.

## Four-wheel solver input hardening

The solver now neutralizes non-finite per-wheel configuration values as well as non-finite telemetry before they can contaminate tire forces, suspension loads, wheel acceleration, or chassis moments. In particular, invalid steering angles resolve to zero steer, and invalid spring/damper rates and tire stiffnesses contribute no force. Vehicle sprung mass and timestep remain strict required inputs and are rejected when non-finite or non-positive. Regression coverage exercises NaN/infinite steering, tire stiffness, spring/damper rates, and brake torque, and asserts finite outputs across all four corners. This is numerical fault containment; it does not validate physical parameter calibration or activate the solver in MTS.

## Vehicle-state fault containment

Before either planar physics step, `VehicleState.clampInputs()` now replaces non-finite position, velocity, yaw, and yaw-rate values with a stationary/zero fallback. Invalid physical parameters are restored to documented baseline defaults, while finite but out-of-range controls and positive-only parameters are bounded. This prevents corrupted state from propagating NaN/Infinity through integration. Regression tests cover corrupted dynamic state, every tunable scalar, bounded controls, and a complete physics step. The fallback is a numerical safety net, not a substitute for validating upstream MTS telemetry or tuning a vehicle's physical parameters.


## Four-wheel chassis integration regression coverage

`PhysicsEngine.stepWithWheels()` now has direct regression coverage for the solver-to-chassis boundary: forward tire force follows the documented world-axis mapping at zero yaw, an off-center tire force produces the expected yaw-moment sign, airborne/no-contact wheels do not add tire acceleration or yaw, and corrupted chassis state is sanitized before integration. These tests verify force-frame wiring and numerical containment; they do not calibrate the tire model or establish live MTS runtime compatibility.


## Collision-impulse input validation

The planar collision-normal impulse now sanitizes the vehicle state before applying an impulse, ignores missing/non-finite or zero-length contact normals, and treats non-finite restitution as a fully inelastic fallback. Regression tests cover normalized contact response, invalid normals, zero normals, invalid restitution, and corrupted vehicle state. This protects the numerical boundary only; it does not add collision-shape detection, contact-point torque, or a full rigid-body collision solver.


## Contact-point velocity numerical bounds

The rigid-body contact-velocity adapter now normalizes wheel axes with scale-first arithmetic, avoiding overflow when the supplied finite axis components are very large. It also rejects non-finite derived contact velocities or projected longitudinal/lateral speeds instead of returning a result containing infinities or NaNs. Regression tests cover large finite axes, cross-product overflow, projection overflow, and an axis whose true magnitude cannot be represented as a finite double. These checks do not change the rigid-body kinematics model or establish runtime MTS sensor validity.


## Tire-slip numerical bounds

Tire-slip kinematics now rejects overflow in the derived wheel circumferential speed and verifies finite slip outputs. Longitudinal slip ratio is evaluated as the difference of individually normalized speeds, avoiding an intermediate subtraction overflow for finite, opposite-sign extreme speeds. Slip-angle calculation continues to use `atan2`, which remains well-defined for very large finite lateral speed. Tests cover each boundary. This is numerical hardening, not a change to tire-force calibration or a claim that upstream wheel-spin/contact measurements are available in live MTS.


## Wheel-spin integration numerical bounds

The independent wheel-spin state now validates the result of rolling initialization and every intermediate integration quantity: combined non-brake torque, net torque, angular acceleration, per-step angular-velocity change, and next angular velocity. A rejected overflow leaves the previous wheel state unchanged; the state is committed only after the candidate step is fully validated. Regression tests cover seed division overflow and overflow at each integration boundary, including the no-partial-mutation guarantee. This is numerical fault containment and does not establish calibrated drive/brake torque inputs or activate wheel spin in the live MTS path.


## Suspension geometry numerical bounds

Suspension travel now rejects a non-finite raw compression or damper velocity before advancing its sample history, so a failed extreme timestep cannot corrupt the next valid velocity measurement. Virtual mount-to-hub geometry uses scale-safe vector length and a direct orthogonal residual for lateral deviation, avoiding squared-magnitude overflow and cancellation. Invalid or unrepresentable hub displacement breaks history and forces the next valid sample to reseed. These are numerical safeguards for explicitly supplied geometry; they do not create a live MTS suspension sensor.


## Collision impulse numerical bounds

Planar collision normals are normalized with scale-first arithmetic, so large finite normal components do not overflow during length calculation. The impulse response is evaluated directly as a velocity change (mass cancels), avoiding an unnecessary intermediate impulse magnitude. Candidate velocities are validated before either component is committed; an unrepresentable response is ignored without partially changing chassis velocity. This remains a planar normal-impulse primitive, not a full rigid-body contact solver.


## Four-wheel solver derived-value bounds

The four-wheel solver now checks every force, torque, load, force-circle magnitude, chassis-frame projection, wheel angular acceleration, and aggregate force/moment after arithmetic. Non-finite telemetry and configuration values continue to use the documented neutral fallback; however, finite extreme inputs that produce an unrepresentable derived value now fail the solve with an `IllegalArgumentException` naming the failed quantity. This prevents a solver result containing infinity or NaN from escaping after arithmetic overflow. Regression tests cover spring/damper products, combined tire-force magnitude, wheel yaw moment, and aggregate normal load. This is numerical fault containment only; it does not calibrate the tire model or activate the solver in the live MTS path.


## Transactional physics integration steps

Both `PhysicsEngine.step()` and `stepWithWheels()` now sanitize and integrate a private working copy of `VehicleState`. Derived values that become non-finite during force, acceleration, velocity, position, or yaw calculations reject the step with `IllegalArgumentException`. The caller's state is committed only after the complete integration succeeds; on failure, neither partial motion nor input sanitization is published. A successful step still commits the sanitized parameters together with the new dynamic state.

The wheel path also leaves the vehicle state unchanged if the four-wheel solver rejects malformed inputs or an unrepresentable result. This transaction boundary covers these two integration methods; the separate collision impulse API retains its own existing behavior. Regression tests cover overflow rollback, solver-input rejection, preservation of unsanitized state on failure, and successful commit behavior.

This protects the local physics state from partial updates. It does not add persistence/network transactions or activate the solver in the live MTS movement path.


## MTS telemetry freshness and fail-closed invalidation

The update hook now removes cached pre-force snapshots when a required capture fails or chassis kinematics are unavailable. This includes wheel contacts, conservative solver inputs, chassis velocity, basis-derived angular velocity history, wheel-speed diagnostics, wheel geometry, ground-probe geometry, and terrain-contact/clearance data. If only wheel geometry is unavailable, the geometry and terrain snapshots are cleared while independently valid chassis telemetry is retained.

Post-force and post-ground capture failures now clear their respective cached snapshots instead of leaving a previous update's values visible. This prevents diagnostic consumers from treating stale telemetry as a current-tick measurement after reflection/API failures. The change is fail-closed telemetry handling only: it does not activate the replacement solver or alter stock MTS movement.

The same invalidation path also runs when a hook is invoked without a live server-side world (null or remote world). It clears post-force kinematics, post-ground snapshots, and force-output snapshots as well, so callers cannot accidentally combine data from an earlier server tick with an entity that is no longer being sampled server-side.


### MTS wheel telemetry averaging bounds

Grounded-device corner telemetry and static wheel-reference positions are averaged with an incremental weighted mean instead of summing all samples before division. This avoids overflow when several individually finite MTS values have a sum outside the representable double range, and also handles large samples with opposite signs without an overflowing subtraction. Invalid/non-finite source samples remain excluded by the existing reader checks. This protects the telemetry aggregation boundary; it does not change wheel physics, infer suspension travel, or make the MTS animation speed an independent wheel-speed sensor.


### MTS wheel tread-speed diagnostic overflow handling

The animation-derived tread-speed diagnostic now checks the product of converted wheel radius and angular speed. If both source values are finite but their product is outside the representable double range, the diagnostic slot is marked invalid (NaN) rather than exposing infinity to mismatch telemetry or downstream diagnostics. The independent physical wheel-spin input remains zero and is not seeded from this MTS animation value. This is diagnostic fault containment, not a measured tire-slip or physical wheel-speed sensor.


### Independent validity for averaged MTS wheel fields

Each grounded-wheel corner field now maintains its own finite-sample count and incremental mean. A missing or non-finite optional value (for example, an unavailable friction accumulator) is excluded only from that field's mean; it no longer aborts the complete corner read or discards otherwise valid wheel position, diameter, or animation telemetry. A field with no finite samples remains unavailable (NaN). The overall grounded contact count remains the number of accepted contact devices, not the sample count of any individual optional field. Regression tests cover mixed finite/missing samples and fields with no valid samples.


### Post-step telemetry freshness

MTS post-force and post-ground capture now clears the corresponding cached snapshot when the reader returns no sample, rather than retaining a previous update's data. Client-side or detached-entity callbacks also clear those boundary snapshots. A shared publish-or-clear helper is covered by tests for null invalidation, replacement by a current sample, and isolation between vehicles. This prevents a missing current read from being mistaken for current force or chassis state.


### Numerically stable MTS force-vector magnitudes

The force-output snapshot computes thrust and torque magnitudes with nested `Math.hypot` rather than squaring components and summing them. This avoids avoidable overflow for a representable large single-axis vector and underflow for very small components; a magnitude still becomes positive infinity when the true Euclidean norm exceeds the `double` range, and NaN inputs remain visible as NaN. Regression tests cover both numeric extremes and non-finite propagation.


### Null-safe optional MTS vector telemetry

The chassis-kinematics reader now treats absent vector groups and absent nested angle containers as unavailable measurements (NaN) instead of dereferencing null and aborting the whole snapshot. The force-output reader already maps null vector components to NaN; regression coverage now explicitly verifies that missing optional force, torque, and motion vectors do not hide otherwise readable thrust data. Required scalar fields and missing reflected field names remain hard failures so an incompatible MTS object layout is not silently accepted.


### Numerically stable MTS chassis velocity conversion

The chassis velocity adapter now normalizes heading and side vectors with scale-first arithmetic, so finite basis vectors remain usable even when their unscaled Euclidean norm is outside the representable `double` range. Local velocity projections are also evaluated after scaling motion components, avoiding intermediate overflow when large terms cancel. The resulting world-space velocity and both local projections must still be finite; genuinely unrepresentable output is reported as invalid rather than clamped or guessed.


### Safe MTS kinematics snapshot deltas

MTS snapshot differences now preserve unavailable samples as `NaN` and reject subtraction results that overflow to infinity. This is applied independently to motion, velocity, rotation, and orientation components, so one bad or unavailable component does not discard the remaining valid deltas. The delta remains in native MTS units; no angle wrapping or unit conversion is inferred.


### Per-update MTS post-step telemetry isolation

At the beginning of each server-side vehicle update, force-output, post-force, and post-ground snapshots from the preceding update are cleared before new measurements are captured. This prevents a missing or delayed transformer callback from exposing a mixed-tick ground-operation delta or stale force output as if it belonged to the current update. The reset is scoped to the current vehicle and does not affect other vehicles. Stock MTS physics execution is unchanged.


## Per-step four-wheel rotational integration

The four-wheel solver now completes the wheel-spin step instead of returning angular acceleration alone. Each corner result includes angular acceleration, end-of-step angular velocity, and signed angular displacement computed with the supplied timestep (trapezoidal integration of the start/end angular speeds). Drive and brake torque continue to act on all wheels, including airborne wheels; road-reaction torque is applied only while that wheel is in contact. Tire reaction torque is calculated from the already friction-circle-limited longitudinal tire force, so the wheel and chassis paths use the same bounded tire-force result. Every derived rotational value is checked before it is returned. Regression tests cover airborne drive/braking and rotation, plus contact reaction and timestep-based integration. This is a solver capability; the live MTS bridge still does not provide calibrated drive/brake torque or independent physical wheel spin, so it is not yet active in-game.


## Persistent wheel rotation in the chassis step

The four-wheel solver's rotational result is now carried into the next physics tick by the wheel input state: angular velocity is updated and angular displacement is accumulated as wheel angle in radians. PhysicsEngine.stepWithWheels prepares all four next wheel angles and validates them before committing the chassis. It publishes wheel speeds and accumulated angles only after the chassis step succeeds, so a failed chassis integration or unrepresentable wheel angle leaves both chassis and wheel state unchanged. This makes wheel spin/lockup persistent across calls rather than a disposable per-step result. The MTS bridge still needs validated per-wheel drive/brake torque and a persistent per-vehicle wheel-state owner before this can drive in-game wheel animation or replace MTS ground physics.


## Per-vehicle wheel rotation persistence in the MTS adapter

The MTS hook now owns a weakly keyed four-corner `WheelRotationState` per vehicle entity. Each fresh contact/telemetry adaptation restores the physical angular velocity and accumulated angle into the new solver inputs; it does not initialize them from `PartGroundDevice.angularVelocity`, which remains animation-derived diagnostic data. After a successful external solver transaction, `commitLatestSolvedWheelRotation` can publish the adapted input state back to that vehicle's persistent store. Captures validate all four corners before replacing any stored value, so malformed wheel data cannot partially corrupt a vehicle's rotation state. The state is isolated per entity and does not become a live physics override by itself: calibrated torque/contact inputs and an actual solver invocation are still required.


## Validated chassis-to-solver state adapter

`MtsChassisStateAdapter` now transfers the verified world-space position (provided by the caller), SI world velocity from `MtsChassisVelocityAdapter`, horizontal heading from the MTS +Z-forward basis, and a separately validated yaw rate into an existing `VehicleState`. It validates the complete sample before writing any dynamic field, so invalid heading, velocity, position, or angular rate leaves the target unchanged.

The adapter intentionally preserves mass, engine torque, gear/final-drive ratios, brake capacity, steering controls, tire grip, and suspension parameters. Those values are not silently inferred from MTS-native accumulators or unverified units. This is a tested state-conversion boundary for the future live solver bridge; it does not yet invoke `PhysicsEngine.stepWithWheels` from MTS or apply replacement motion to the entity.


## Per-vehicle live MTS chassis-state hydration

The server-side pre-force hook now assembles a per-entity `VehicleState` from the current MTS update when both signed linear velocity and the basis-derived angular-velocity sample are valid. World X/Z position comes from the Minecraft entity position, velocity is converted by the verified 20-TPS MTS motion adapter, heading is mapped from the MTS +Z-forward basis, and planar yaw rate uses the estimated world-up angular component. The hook clears this cached state whenever the required current-tick sample is invalid, and exposes only a detached copy so an external consumer cannot mutate the cache.

This is the first per-vehicle runtime state hydration path at the live MTS update boundary. It intentionally does **not** call `PhysicsEngine.stepWithWheels`, invent throttle/gear/engine torque/brake/grip/suspension values, or write velocity/position back to the entity. Those inputs and the authoritative movement/network commit still need validated adapters before stock ground operations can safely be replaced. The `VehicleState` physical-parameter defaults are placeholders until a pack-aware configuration source is implemented.


## MTS 24.0.0 engine and gearbox telemetry bridge

`MtsEngineTelemetryReader` now reads the powered-vehicle engine list after the MTS force-update boundary. It captures per-engine RPM, running state, current gear, current gear ratio, configured forward/reverse gear counts, propeller gearbox ratio, and the engine's internal force accumulator. Vehicle throttle and aggregate engine-on/running flags are captured separately. Optional/missing per-engine values remain explicitly invalid rather than being replaced with invented defaults.

`MtsPhysicsHook.afterMtsForces()` publishes this snapshot for the current server update and clears it on a failed read. Consumers can access it through `getLatestEngineTelemetry()`. Multiple engines preserve MTS list order.

**Important unit boundary:** these are MTS telemetry values. The internal `engineForceValue` is exposed only as `engineForceValueNative`; it is not treated as N·m or newtons. RPM and gear ratio alone do not determine engine torque. The reader does not write `VehicleState.engineTorqueNm`, choose a drive axle, or assign wheel drive torque. Those require pack-defined torque curves, engine/drivetrain configuration, and a validated mapping from the MTS gear/wheel linkage to solver wheel indices.


## MTS engine-to-driven-wheel topology bridge

`MtsDrivetrainLayoutReader` now matches each `PartEngine.drivenWheels` object reference against the four `VehicleGroundDeviceBox` device lists in stable FL, FR, RL, RR order. The server post-force hook publishes the per-vehicle snapshot through `getLatestDrivetrainLayout()` alongside engine RPM/gear telemetry.

The snapshot reports, per engine, which solver corners are driven, how many wheel objects were matched, and how many driven wheel objects fall outside the four supported corner groups. It also exposes aggregate driven-corner flags and the number of engines mapped to each corner. Matching is by object identity, not wheel position heuristics. Missing/ambiguous MTS structures clear the sample instead of guessing.

This allows the integration to distinguish front-, rear-, and all-wheel-drive layouts from MTS's actual engine linkage, including multiple engines and additional/unmapped driven wheels. It is still **topology telemetry only**: no engine torque is fabricated, no torque is divided between wheels, and no `WheelConfig.driveTorqueNm` is written. The MTS engine's internal force accumulator has not been proven to be SI torque, so a separate validated torque conversion remains required before the solver can receive drive torque or replace stock movement.


## SI engine torque curves and driven-wheel torque distribution

The solver now includes `PowertrainTorqueDistributor`. It evaluates an explicitly supplied engine torque curve (RPM → N·m) using linear interpolation, scales crank torque by throttle, applies gearbox ratio, final-drive ratio, drivetrain efficiency and forward/reverse direction, then distributes output torque evenly over the engine's mapped driven corners in FL, FR, RL, RR order. Contributions from multiple engines are accumulated independently on the wheels they actually drive. The result can be applied atomically to the four `FourWheelSolver.WheelConfig.driveTorqueNm` inputs.

Curve points must be finite, non-negative and strictly increasing in RPM. Gear ratios and efficiency are explicit inputs; reverse direction is supplied separately so a gear index is never guessed to be a sign. Neutral, stopped engines, zero throttle, disconnected drivetrains and engines with no driven corners produce no wheel torque. Overflow is rejected rather than publishing partial wheel values.

**Integration boundary:** this is a tested SI powertrain calculation core, not yet an automatic MTS torque source. The current MTS telemetry exposes RPM, throttle, gear and driven-wheel topology, but the native `engineForceValue` has not been proven to be N·m and is deliberately not used as torque. Pack-specific torque curves, validated gear direction/final-drive mapping and drivetrain efficiency still need to be supplied before the MTS hook can safely call this distributor.


## MTS runtime powertrain adapter

`MtsPowertrainAdapter` combines the existing read-only MTS engine telemetry and identity-mapped driven-wheel topology into the SI torque distributor. It requires one explicit engine profile per MTS engine, in the same list order. Each profile supplies a torque curve, final-drive ratio, drivetrain efficiency, and the MTS gear values that mean reverse and neutral. The adapter uses live MTS RPM, throttle, current gear, gearbox ratio, engine-running state and actual driven-wheel references; gearbox ratio magnitude is used while direction comes only from the explicit profile mapping.

The adapter fails closed (returns no result) if telemetry is missing/non-finite, the profile count differs from the engine count, or any driven wheel cannot be mapped to one of the four supported corners. It never uses the unverified MTS `engineForceValue` accumulator as torque. Tests cover MTS-shaped FWD/RWD fixtures, reverse, neutral, engine-off, unknown driven wheels and missing telemetry.

**Remaining integration boundary:** the adapter is callable against a live MTS vehicle object, but pack profiles are not yet automatically extracted/registered and the hook does not yet apply its result to the running MTS force pipeline. Real pack-specific torque curves and final-drive/efficiency values must be supplied rather than guessed.

## Per-vehicle live MTS powertrain runtime bridge

MtsPowertrainRuntime now stores explicit engine profiles and the latest calculated SI wheel-torque result per live vehicle using weak keys. MtsPhysicsHook.registerPowertrainProfiles() and unregisterPowertrainProfiles() provide the vehicle-facing registration API. During each server-side afterMtsForces() boundary, the hook recalculates from current MTS RPM, throttle, gear and identity-mapped driven wheels, then exposes a detached FL, FR, RL, RR result through getLatestPowertrainResult().

Profiles are copied on registration. Missing or invalid telemetry clears the previous result; unregistering removes both configuration and output. A failed current-tick sample clears only the result and retains the profile for the next valid tick. Result arrays are defensively copied.

Safety boundary: this stage connects live MTS telemetry to per-vehicle SI wheel-torque calculation, but it does not yet assign torque to FourWheelSolver.WheelConfig, advance PhysicsEngine, or write forces/velocity to the MTS entity. Pack-specific profiles remain explicit inputs; no universal torque curve, final-drive ratio or efficiency is fabricated. Stock MTS physics continues unchanged.


## Live MTS powertrain torque handoff to solver wheel inputs

After the server-side MTS force boundary refreshes engine telemetry and driven-wheel topology, the per-vehicle powertrain runtime copies its current SI torque result into that vehicle's four `FourWheelSolver.WheelConfig.driveTorqueNm` values. The FL/FR/RL/RR distribution therefore reaches the live solver input DTOs built from the current pre-force wheel sample. Front-, rear-, and all-wheel-drive layouts are respected through the existing identity-mapped MTS wheel topology.

If the current engine sample is missing, invalid, unavailable on a client/detached entity, or fails during capture, all four staged drive-torque values are reset to zero. A previous tick's torque cannot remain latched. The operation validates the complete four-wheel target before writing any corner, and it never interprets MTS's unverified native force accumulator as SI torque.

**Boundary:** this completes the powertrain-to-wheel-config handoff, not the live physics replacement. `PhysicsEngine.stepWithWheels()` is still not invoked by the MTS hook, and the current MTS adapter still lacks calibrated tire grip, measured suspension travel, tire slip, brake torque, and validated force/network writeback. Stock MTS movement remains active.


## Tick-bound four-wheel solver execution bridge (shadow mode)

A new per-vehicle runtime can execute `PhysicsEngine.stepWithWheels()` from the transformed MTS server update boundary. An integration adapter must explicitly submit a complete SI `VehicleState`, four `WheelConfig` objects and four `WheelInput` contact samples for the exact `World#getTotalWorldTime()` tick using `MtsPhysicsHook.submitFourWheelSolverSample(...)`. The hook consumes that sample after MTS force/engine telemetry is refreshed and passes the current validated powertrain result into the wheel configs. Samples from a different tick are discarded; each tick is integrated at most once; failed transactions publish no result. Per-vehicle inputs and outputs are detached copies and held in weak-keyed storage.

The runtime exposes the predicted chassis state, per-corner tire/suspension forces, and physical wheel angular velocities/positions through `getLatestFourWheelSolverResult()`. It is deliberately **shadow-only**: it does not mutate the Entity, suppress stock MTS operations, or write velocity/position/network state. This is the safe boundary until calibrated per-pack suspension, tire grip/slip, brakes, vertical motion and a validated MTS writeback transaction exist. The existing stock vehicle behavior is unchanged by default.


## Persistent four-wheel solver rotation handoff

After a successful tick-bound shadow solver transaction, its four physical wheel angular velocities and accumulated angles are committed atomically into the existing weak-keyed per-vehicle `WheelRotationState`. The next MTS pre-force adaptation restores those values into the solver wheel inputs, so wheel inertia and rotation continue across ticks rather than restarting from zero. The commit accepts detached result arrays, validates all eight values before changing state, and leaves the previous wheel state intact on invalid input. This remains RealisticIV-only wheel state; it does not overwrite MTS animation fields or entity motion.


## Explicit per-vehicle SI calibration profiles

External pack integrations can register a `FourWheelVehicleProfile` for an MTS entity through `MtsPhysicsHook.registerVehiclePhysicsProfile(entity, profile)`. A profile requires a positive sprung mass and yaw inertia plus exactly four fully validated wheel calibrations in FL/FR/RL/RR order: axle position, spring/damper rates, compression/droop limits, tire stiffness, wheel radius and wheel rotational inertia. Profiles are immutable and stored in a weak-keyed entity registry. The pre-force adapter applies their static chassis and wheel constants while preserving live steering and drivetrain/brake torque inputs. Passing null to the registration method or calling `clearVehiclePhysicsProfile` removes the calibration.

No values are guessed from MTS friction accumulators or animation speed. A profile alone does not make the sample force-ready: measured suspension travel, tire slip and calibrated surface grip are still required before a complete SI sample can be submitted to the shadow solver. The original MTS movement remains active.


### Profile application at solver submission

The registered vehicle profile is applied to detached chassis and wheel-config copies at the exact SI sample submission boundary. Calibrated sprung mass and yaw inertia therefore reach the solver transaction itself, not only a telemetry-side preview. The original runtime overload remains compatible for callers without a profile. Caller-owned DTOs are never mutated.


### Validated four-corner SI contact sample contract

External integrations can now submit a `FourWheelContactSample` through the MTS hook/runtime overload. It requires exactly four immutable FL/FR/RL/RR corner measurements: suspension compression and compression velocity, longitudinal slip ratio, tire slip angle, explicitly calibrated surface friction coefficient, physical wheel angular velocity/position, and contact state. The conversion validates finite values, conservative physical input bounds, and each corner's compression/droop travel against its matching `WheelConfig` before the runtime sample is replaced. The contact DTO copies its corner array and creates fresh solver inputs, so callers cannot mutate a queued sample. Invalid input is rejected atomically; the existing raw DTO API remains available for compatibility.

This is a strict SI ingestion contract, not an automatic MTS sensor bridge: MTS collision probe depth, friction accumulators, and animation speed are not promoted to suspension travel, tire slip, or friction coefficient. A pack/runtime integration must supply measured travel, relative tire slip, and calibrated surface grip. Solver execution remains shadow-only and stock MTS movement is unchanged.


### Four-corner suspension geometry and damper velocity

`FourWheelSuspensionKinematics` now differentiates four measured suspension lengths independently in FL/FR/RL/RR order. Each update validates all four corners and the tick/dt before committing any history, clamps travel to the calibrated compression/droop limits, and calculates damper velocity from the measured timestep. The first sample after initialization or invalidation seeds history with zero velocity; duplicate or older ticks are rejected. Its immutable result can be combined with a `FourWheelContactSample` using `withSuspension(...)`, preserving tire/contact channels while replacing only suspension compression and velocity.

The MTS hook exposes a weak-keyed per-entity tracker API for integrations that can measure body-to-wheel distance along each suspension axis. This is not a claim that stock MTS currently exposes those measurements: collision probe depth, ground-box coordinates, and wheel animation are not accepted as suspension travel. The solver remains shadow-only until a real geometry source and validated force writeback are implemented.


### Progressive combined-slip tire forces

The four-wheel solver now routes contact-patch force generation through `TireForceModel`. Longitudinal and lateral force build progressively from the calibrated stiffness at small slip, then smoothly approach the measured/calibrated μ·Fz limit using a brush-style tanh response. Longitudinal and lateral demand share one friction circle, so cornering consumes grip otherwise available for acceleration/braking and vice versa. This removes the abrupt linear-force clipping transition while preserving the explicit SI stiffness and surface-grip inputs.

No surface coefficient is inferred from Minecraft block slipperiness or MTS friction accumulators. The model only becomes representative when a real adapter supplies measured slip and calibrated grip. It remains part of the shadow solver; this commit does not activate force writeback into stock MTS movement.


## Four-corner dynamic load transfer

`WheelLoadTransfer` calculates calibrated FL/FR/RL/RR normal loads from the wheel rectangle, center-of-gravity position and height, and explicit longitudinal/lateral acceleration in SI units. Acceleration transfers load rearward, braking transfers it forward, and cornering transfers it to the outside wheels. The four-wheel solver uses these corner loads before calculating each tire's friction limit, so reduced wheel load also reduces available tire force and sufficiently high transfer can lift a wheel.

The acceleration and CG values must come from a calibrated adapter; they are not guessed from MTS-native telemetry. The legacy solver overload remains compatible and retains equal static loads. This is solver-side functionality only, not live MTS force writeback.


## Sprung-body roll and pitch response

`FourWheelSolver` now reports roll and pitch moments from the four individual vertical suspension reactions. `ChassisAttitudeModel` integrates those moments into sprung-body roll/pitch angles and angular rates using calibrated roll/pitch inertia and damping, with configurable angular travel limits. Unequal left/right compression creates body roll; unequal front/rear compression creates pitch. Symmetric compression produces no artificial attitude moment.

This is a calibrated attitude dynamics stage, not a full multibody suspension geometry solver. It requires valid wheel positions and suspension travel in SI units; the model does not infer suspension motion from MTS wheel animation. The attitude state is a standalone per-vehicle component for a future runtime bridge.


## Vertical chassis dynamics, free fall and landing

VerticalChassisDynamics integrates sprung-body heave from the sum of four per-wheel normal reactions. When all four corners lose contact, the body follows ballistic gravity; when contact returns, the current spring/damper solver reactions decelerate the fall. The runtime reports support force, contact count, airborne state and touchdown transition. Updates are tick-ordered and transactional: invalid wheel samples or duplicate ticks do not mutate history.

This is a calibrated SI heave state component. It does not invent ground height or collision geometry and is not yet wired to MTS entity vertical motion. Landing response depends on real suspension compression and damper velocity being supplied to FourWheelSolver; MTS probe clearance alone is not suspension travel.


## Per-vehicle runtime integration of heave and body attitude

The shadow four-wheel runtime now keeps independent weak-keyed vertical and roll/pitch model state for each vehicle. After a valid four-corner solver transaction, it advances heave from total normal support and body attitude from suspension reaction moments using the same fixed timestep. The immutable result publishes tire/suspension forces, vertical state and attitude together. Both stateful models are copied before stepping and committed only when the complete transaction succeeds, preventing partial per-tick state advancement. This remains diagnostic/shadow output: no vertical position, roll or pitch is written to the live MTS entity until a verified MTS movement adapter is available.


## Per-vehicle sprung-body attitude calibration

`FourWheelVehicleProfile` optionally carries explicit roll/pitch inertia, damping and angular travel limits alongside mass, yaw inertia and four wheel calibrations. Existing profile constructors remain compatible and use conservative defaults. The profile stores a validated defensive copy, and each solver sample snapshots that calibration before the tick executes, so caller-owned settings cannot affect an in-flight transaction. Different vehicles can therefore use different body roll/pitch response without sharing mutable configuration. Values must be measured or tuned per vehicle; defaults are not claimed to match every pack vehicle.


## Per-vehicle CG and dynamic wheel-load transfer

A vehicle profile can now opt into load-transfer calibration by supplying measured CG coordinates (forward/left from the chassis origin) and CG height in metres. The runtime estimates longitudinal and lateral chassis acceleration from consecutive SI velocity samples, projects that acceleration into the current body frame, and passes the resulting transfer input into the same four-wheel solve that advances the chassis. The exact axle result is reused for heave and attitude, eliminating the previous duplicate solve. Acceleration history is per-vehicle, copied before each transaction, and committed only after the complete physics step succeeds. Legacy profiles remain compatible and do not silently enable CG transfer; they retain the prior equal-static-load path. The CG must lie inside the calibrated wheel footprint. This remains shadow output and requires real per-vehicle mass/CG measurements before activation.


## Guarded planar writeback bridge

An opt-in MTS ground-operation replacement is available through
`MtsPhysicsHook.enableFourWheelGroundReplacement(yawUnitsPerRadian, yawOffset)`.
It writes solver world X/Z velocity back to MTS motion in blocks per update
(20 TPS conversion), and maps solver yaw through an explicitly calibrated MTS
rotation-angle scale and offset. MTS `moveVehicle()` collision/world movement
is left intact.

Stock braking/skid/steering is suppressed only when a same-tick solver result
exists, a per-vehicle SI profile is registered, all four wheel samples contain
finite measured slip/suspension/rotation values and positive calibrated tire
grip/stiffness, and at least two wheels are in contact. The stock MTS wheel
reader intentionally supplies zero grip, so it cannot pass this gate. Missing,
stale, invalid or failed writeback keeps stock operations enabled. Replacement
is disabled by default; yaw units/offset require calibration before enabling.


## Force-input provenance gate

The live MTS replacement now distinguishes numeric placeholders from measured
physics inputs. Each wheel input carries explicit provenance for suspension
travel, tire slip, calibrated grip, and independent wheel rotation. The MTS
24.0.0 adapter currently supplies only contact geometry and animation-derived
diagnostics; its neutral zero placeholders cannot pass the replacement gate.
A complete SI `FourWheelContactSample` marks its measured channels, while
solver-owned wheel rotation is marked separately. Missing provenance on even
one corner keeps stock MTS ground operations active. This is a safety gate,
not a claim that stock MTS already exposes suspension travel or tire slip.


## Explicit terrain-to-tire grip calibration

MTS block slipperiness is exposed as a terrain property, not as a tire friction
coefficient. RealisticIV therefore never treats slipperiness as `mu` directly.
A vehicle may register an explicit `MtsSurfaceGripCalibration` table mapping
known MTS slipperiness values to calibrated dimensionless tire-road grip
coefficients. The resolver applies a value only when the corresponding FL/FR/RL/RR
ground box is a usable solid-road contact and a solid block ray hit exists.
Unknown values, liquid contacts, entity contacts, and missing ray hits remain
un calibrated (NaN at the resolver and zero/false in solver input). This feeds
measured/calibrated road grip into the wheel solver without pretending MTS
provides suspension travel or tire slip; those independent provenance gates
remain mandatory for live replacement.


## Four-corner tire-slip kinematics

The hook derives longitudinal slip ratio and slip angle from solver-owned wheel
angular speed, MTS chassis velocity, world angular velocity, and each measured
solid-terrain ray-hit position. It includes the rigid-body `omega x r` contact
velocity term, so yaw changes inner/outer wheel contact speeds. Wheel axes use
explicit FL/FR/RL/RR steering-angle calibration; straight-ahead steering is
never silently assumed. Slip remains unavailable until wheel-spin history has
been initialized by a completed solver step and the required telemetry exists.
MTS animation-derived wheel speed is never promoted to physical wheel spin.
Register calibrated angles with
`MtsPhysicsHook.registerWheelSteeringAngles(entity, anglesRadians)`.


## MTS 25.0.0 compatibility audit

The active target is Immersive Vehicles 25.0.0 for Forge 1.12.2 (CurseForge file ID 10155435). The dedicated `.github/workflows/inspect-mts-25.yml` workflow downloads that exact release from CurseForge, validates that the JAR is readable and contains the expected vehicle-physics class, and archives signatures plus bytecode for the vehicle update, ground-device, terrain-contact, and suspension-related classes. The older 24.0.0 inspection workflow is retained only as a historical comparison; its bytecode findings are not treated as proof of 25.0.0 compatibility. The workflow runs `scripts/verify-mts-25-api.sh` against the downloaded JAR's `javap` report. It checks the exact mod/game metadata, all reflected wheel/contact/terrain/powertrain members used by the current adapters, and the bytecode order of `getForcesAndMotions()`, `performGroundOperations()`, and `moveVehicle()` in `AEntityVehicleD_Moving.update()`. The 25.0.0 audit must pass and its report must be reviewed before runtime compatibility is claimed.

## Automatic MTS pack-parameter extraction

The server-side update hook now reads the live vehicle's MTS-reported mass, `dragCoefficientVar.currentValue`, and `axleRatioVar.currentValue`, and combines those values with the existing driven-wheel topology reader to expose front/rear/all-wheel-drive layout when the wheel mapping is complete. The snapshot is available through `MtsPhysicsHook.getLatestVehicleParameters(entity)`.

These extracted values intentionally remain MTS-native. The adapter does not assume that MTS mass is a calibrated SI sprung mass, nor does it turn axle ratio or drag coefficient into suspension rates, tire stiffness, wheel inertia, center of gravity, or tire grip. Missing fields are marked invalid rather than filled with guessed values. Therefore this stage automates pack-backed metadata collection across supported MTS vehicles; it does not automatically create a force-ready SI solver profile or enable physics replacement by itself.


## Automatic per-corner pack wheel geometry

The server update hook now exposes `MtsPhysicsHook.getLatestPackWheelGeometry(entity)`.
For each stable MTS corner slot (front-left, front-right, rear-left, rear-right), the
reader samples the installed ground-device group rather than only devices grounded
on the current tick. It records the mean installed wheel width and diameter plus the
corner's local wheel reference point. This keeps wheel dimensions available when a
vehicle is airborne and avoids treating a temporary loss of road contact as missing
vehicle geometry.

The snapshot preserves MTS-native dimensions and labels each corner independently.
Missing, non-positive, or non-finite dimensions remain invalid; no default wheel
sizes are substituted. The derived radius is only half of the reported MTS diameter.
This is geometry metadata, not tire stiffness, inertia, suspension travel, tire-road
friction, or a measured contact patch. A pack with multiple devices in one corner
group receives an arithmetic mean for that group, so unusual multi-wheel layouts
still require profile-level validation before using the values in force calculations.


## Pack geometry now hydrates the wheel solver

The automatically read four-corner pack geometry is now applied to the live
per-vehicle solver input before any explicit `FourWheelVehicleProfile` is
applied. The adapter maps MTS local axes (x=left, y=up, z=forward) to the
solver's documented axes (x=forward, y=left), and converts the MTS wheel
diameter to an SI radius using the same verified conversion used by the
existing grounded-wheel telemetry adapter.

This makes pack-authored wheelbase positions and wheel radius available as
actual solver geometry defaults, not merely diagnostics. A registered
vehicle profile is applied afterwards and therefore retains authority to
override those defaults. Missing or invalid pack geometry leaves the existing
solver config unchanged. Wheel width remains available in the snapshot for
future tire/contact modelling; it is not currently converted into tire
stiffness or grip.


## Pack-derived four-corner load-transfer geometry

The load-transfer solver now derives wheelbase and track from the opposing-corner averages of the four pack-backed wheel mount positions. Real vehicle packs can contain small left/right or front/rear mount offsets, so the geometry validator accepts deviations up to the greater of 2 cm or 2% of the corresponding wheelbase/track. Larger asymmetry, reversed axes, invalid geometry, or a CG outside the measured footprint still rejects the load-transfer calculation. This only relaxes geometric validation; it does not invent a center-of-gravity position or height, and the live MTS hook does not enable load transfer without an explicitly calibrated SI vehicle profile.


## Vertical-load conservation through wheel lift and lost contact

The four-corner load-transfer path now clamps a lifted wheel's negative reaction to zero and renormalizes the remaining positive corner reactions so their sum remains the vehicle weight. The solver then applies the current FL/FR/RL/RR contact mask: airborne corners receive zero road normal load, and their predicted support is redistributed across the corners that remain in contact. If no wheel is in contact, the chassis has zero road support, preserving free-fall behavior. The redistribution retains the predicted relative load shares where possible and falls back to equal shares only when all contacting corners have zero predicted support.

This is a quasi-static support-conservation approximation, not a full constrained rigid-body contact solver: after multiple wheels leave the ground it preserves total vertical support but does not independently solve all roll/pitch equilibrium moments or transient impact impulses. Those still require a measured chassis/contact state and a later constrained-contact stage.
