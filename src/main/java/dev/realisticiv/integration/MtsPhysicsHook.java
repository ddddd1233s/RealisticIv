package dev.realisticiv.integration;

import java.util.Collections;
import java.util.Map;
import java.util.Set;
import java.util.WeakHashMap;

import dev.realisticiv.physics.VehicleState;
import dev.realisticiv.physics.PowertrainTorqueDistributor;
import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.WheelRotationState;
import dev.realisticiv.physics.FourWheelVehicleProfile;
import dev.realisticiv.physics.FourWheelSuspensionKinematics;
import net.minecraft.entity.Entity;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

/**
 * Read-only callbacks invoked from the transformed MTS vehicle update().
 * Captures state at force and post-ground-operation boundaries without changing motion.
 */
public final class MtsPhysicsHook {
    private static final Logger LOGGER = LogManager.getLogger("realisticiv/physics-hook");
    private static final Map<Entity, MtsWheelContactReader.CornerContact[]> LATEST =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsWheelContactReader.CornerContact[]>());
    private static final Map<Entity, MtsGroundContactReader.CornerContact[]> GROUND_CONTACTS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsGroundContactReader.CornerContact[]>());
    private static final Map<Entity, MtsWheelSolverInputAdapter.AdaptedWheels> SOLVER_WHEELS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsWheelSolverInputAdapter.AdaptedWheels>());
    /** Per-vehicle SI chassis state hydrated from the current MTS server tick. */
    private static final Map<Entity, VehicleState> SOLVER_CHASSIS_STATE =
            Collections.synchronizedMap(new WeakHashMap<Entity, VehicleState>());
    /** Explicit calibrated profiles keyed weakly by live MTS vehicle entity. */
    private static final Map<Entity, double[]> STEERING_ANGLES = Collections.synchronizedMap(new WeakHashMap<Entity, double[]>());
    private static final Map<Entity, MtsTireSlipTelemetry.Snapshot> TIRE_SLIP_TELEMETRY = Collections.synchronizedMap(new WeakHashMap<Entity, MtsTireSlipTelemetry.Snapshot>());
    private static final Map<Entity, MtsSurfaceGripCalibration> SURFACE_GRIP_CALIBRATIONS =
            Collections.synchronizedMap(new WeakHashMap<Entity, MtsSurfaceGripCalibration>());
    private static final Map<Entity, FourWheelVehicleProfile> VEHICLE_PROFILES =
            Collections.synchronizedMap(new WeakHashMap<Entity, FourWheelVehicleProfile>());
    /** Independent per-vehicle suspension travel history, fed only by measured geometry. */
    private static final Map<Entity, FourWheelSuspensionKinematics> SUSPENSION_KINEMATICS =
            Collections.synchronizedMap(new WeakHashMap<Entity, FourWheelSuspensionKinematics>());
    private static final Map<Entity, MtsSuspensionTravelSensor.Calibration> SUSPENSION_CALIBRATIONS =
            Collections.synchronizedMap(new WeakHashMap<Entity, MtsSuspensionTravelSensor.Calibration>());
    private static final Map<Entity, MtsSuspensionTravelSnapshot> SUSPENSION_TELEMETRY =
            Collections.synchronizedMap(new WeakHashMap<Entity, MtsSuspensionTravelSnapshot>());
    /** Persistent physical wheel rotation survives per-tick telemetry re-adaptation. */
    private static final Map<Entity, WheelRotationState> WHEEL_ROTATION =
            Collections.synchronizedMap(new WeakHashMap<Entity, WheelRotationState>());
    private static final Map<Entity, MtsChassisVelocityAdapter.Velocity> CHASSIS_VELOCITY =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsChassisVelocityAdapter.Velocity>());
    private static final Map<Entity, MtsWheelSpeedMismatchTelemetry> WHEEL_SPEED_MISMATCH =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsWheelSpeedMismatchTelemetry>());
    private static final Map<Entity, MtsBasisAngularVelocityEstimator> BASIS_ANGULAR_ESTIMATORS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsBasisAngularVelocityEstimator>());
    private static final Map<Entity, MtsBasisAngularVelocityEstimator.Result> BASIS_ANGULAR_VELOCITY =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsBasisAngularVelocityEstimator.Result>());
    private static final Map<Entity, MtsGroundContactGeometryAdapter.Snapshot> GROUND_CONTACT_GEOMETRY =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsGroundContactGeometryAdapter.Snapshot>());
    private static final Map<Entity, MtsTerrainContactAdapter.Snapshot> TERRAIN_CONTACTS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsTerrainContactAdapter.Snapshot>());
    private static final Map<Entity, MtsTerrainClearanceTracker> TERRAIN_CLEARANCE_TRACKERS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsTerrainClearanceTracker>());
    private static final Map<Entity, MtsTerrainClearanceTracker.Snapshot> TERRAIN_CLEARANCE =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsTerrainClearanceTracker.Snapshot>());
    private static final Set<Entity> TERRAIN_QUERY_REPORTED =
            Collections.newSetFromMap(new WeakHashMap<Entity, Boolean>());
    private static final Map<Entity, MtsVehicleGeometryAdapter.Snapshot> VEHICLE_GEOMETRY =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsVehicleGeometryAdapter.Snapshot>());
    private static final Map<Entity, MtsVehicleKinematicsReader.Snapshot> KINEMATICS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsVehicleKinematicsReader.Snapshot>());
    private static final Map<Entity, MtsVehicleKinematicsReader.Snapshot> POST_FORCE_KINEMATICS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsVehicleKinematicsReader.Snapshot>());
    private static final Map<Entity, MtsVehicleKinematicsReader.Snapshot> POST_GROUND =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsVehicleKinematicsReader.Snapshot>());
    private static final Map<Entity, MtsForceOutputReader.Snapshot> FORCE_OUTPUT =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsForceOutputReader.Snapshot>());
    private static final Map<Entity, MtsEngineTelemetryReader.Snapshot> ENGINE_TELEMETRY =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsEngineTelemetryReader.Snapshot>());
    private static final Map<Entity, MtsDrivetrainLayoutReader.Snapshot> DRIVETRAIN_LAYOUT =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsDrivetrainLayoutReader.Snapshot>());
    /** Explicit SI conversion profiles; absent calibration means no pack-to-SI write. */
    private static final Map<Entity, MtsPackVehiclePhysicsCalibration> PACK_PHYSICS_CALIBRATIONS =
            Collections.synchronizedMap(new WeakHashMap<Entity, MtsPackVehiclePhysicsCalibration>());
    private static final Map<Entity, MtsVehicleParameterReader.Snapshot> VEHICLE_PARAMETERS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsVehicleParameterReader.Snapshot>());
    /** Latest pack-derived four-corner wheel geometry, retained weakly per live vehicle. */
    private static final Map<Entity, MtsWheelPackGeometryReader.Snapshot> PACK_WHEEL_GEOMETRY =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsWheelPackGeometryReader.Snapshot>());
    private static final Set<Entity> REPORTED =
            Collections.newSetFromMap(new WeakHashMap<Entity, Boolean>());
    private static final Map<Entity, String> SOLVER_READINESS_REASONS =
            Collections.synchronizedMap(new WeakHashMap<Entity, String>());

    private MtsPhysicsHook() { }

    /** Publishes only a current snapshot; null always clears the previous sample. */
    static <K, V> void publishOrClear(Map<K, V> snapshots, K key, V snapshot) {
        if (snapshot == null) snapshots.remove(key);
        else snapshots.put(key, snapshot);
    }

    /**
     * Starts a new MTS update sample. Post-force and post-ground snapshots from
     * the previous update must not be combined with this update's measurements.
     */
    static <K> void clearPostStepTelemetry(Map<K, ?> forceOutput,
                                           Map<K, ?> postForce,
                                           Map<K, ?> postGround,
                                           K vehicle) {
        forceOutput.remove(vehicle);
        postForce.remove(vehicle);
        postGround.remove(vehicle);
    }

    /** Removes a suspension snapshot and breaks its differentiator history for one vehicle. */
    static <K, V> void clearSuspensionTelemetry(
            Map<K, V> snapshots, Map<K, FourWheelSuspensionKinematics> trackers, K vehicle) {
        snapshots.remove(vehicle);
        FourWheelSuspensionKinematics tracker = trackers.get(vehicle);
        if (tracker != null) tracker.invalidate();
    }

    public static void beforeMtsForces(Object candidate) {
        if (!(candidate instanceof Entity)) return;
        Entity vehicle = (Entity) candidate;
        clearPostStepTelemetry(FORCE_OUTPUT, POST_FORCE_KINEMATICS, POST_GROUND, vehicle);
        if (vehicle.world == null || vehicle.world.isRemote) {
            invalidatePreForceTelemetry(vehicle);
            return;
        }
        try {
            MtsWheelContactReader.CornerContact[] corners =
                    MtsWheelContactReader.readCorners(vehicle);
            MtsGroundContactReader.CornerContact[] groundContacts =
                    MtsGroundContactReader.read(vehicle);
            GROUND_CONTACTS.put(vehicle, groundContacts);
            LATEST.put(vehicle, corners);
            double[][] wheelbasePoints = MtsWheelContactReader.readCornerWheelbasePoints(vehicle);
            MtsWheelPackGeometryReader.Snapshot packGeometry =
                    MtsWheelPackGeometryReader.read(vehicle, wheelbasePoints);
            publishOrClear(PACK_WHEEL_GEOMETRY, vehicle, packGeometry);
            MtsWheelSolverInputAdapter.AdaptedWheels adaptedWheels =
                    MtsWheelSolverInputAdapter.adapt(corners, getOrCreateWheelRotationState(vehicle));
            if (packGeometry != null) {
                MtsWheelPackGeometryReader.applyToSolverConfigs(packGeometry, adaptedWheels.configs);
            }
            SOLVER_WHEELS.put(vehicle, adaptedWheels);
            FourWheelVehicleProfile registeredProfile = VEHICLE_PROFILES.get(vehicle);
            if (registeredProfile != null) {
                MtsWheelSolverInputAdapter.AdaptedWheels adapted = SOLVER_WHEELS.get(vehicle);
                registeredProfile.applyWheelCalibrationTo(adapted.configs);
            }
            MtsVehicleKinematicsReader.Snapshot kinematics =
                    MtsVehicleKinematicsReader.read(vehicle);
            if (kinematics != null) {
                KINEMATICS.put(vehicle, kinematics);
                MtsVehicleGeometryAdapter.Snapshot geometry =
                        MtsVehicleGeometryAdapter.read(vehicle, kinematics, wheelbasePoints);
                if (geometry != null) {
                    VEHICLE_GEOMETRY.put(vehicle, geometry);
                    MtsGroundContactGeometryAdapter.Snapshot groundGeometry =
                            MtsGroundContactGeometryAdapter.adapt(
                                    geometry.originX, geometry.originY, geometry.originZ,
                                    kinematics, groundContacts);
                    GROUND_CONTACT_GEOMETRY.put(vehicle, groundGeometry);
                    try {
                        Object mtsWorld = MtsTerrainContactAdapter.findWorldWrapper(vehicle);
                        MtsTerrainContactAdapter.Snapshot terrain =
                                MtsTerrainContactAdapter.query(mtsWorld, groundGeometry);
                        TERRAIN_CONTACTS.put(vehicle, terrain);
                        MtsWheelSolverInputAdapter.AdaptedWheels wheelInputs = SOLVER_WHEELS.get(vehicle);
                        MtsSurfaceGripCalibration gripCalibration = SURFACE_GRIP_CALIBRATIONS.get(vehicle);
                        if (wheelInputs != null && gripCalibration != null) {
                            gripCalibration.applyToInputs(terrain, groundContacts, wheelInputs.inputs);
                        }
                        MtsTerrainClearanceTracker tracker;
                        synchronized (TERRAIN_CLEARANCE_TRACKERS) {
                            tracker = TERRAIN_CLEARANCE_TRACKERS.get(vehicle);
                            if (tracker == null) {
                                tracker = new MtsTerrainClearanceTracker();
                                TERRAIN_CLEARANCE_TRACKERS.put(vehicle, tracker);
                            }
                        }
                        TERRAIN_CLEARANCE.put(vehicle, tracker.update(
                                terrain, vehicle.world.getTotalWorldTime() / 20.0));
                        updateSuspensionTravel(vehicle, kinematics, geometry, groundContacts,
                                terrain, vehicle.world.getTotalWorldTime());
                    } catch (ReflectiveOperationException | RuntimeException terrainError) {
                        invalidateTerrainTelemetry(vehicle);
                        synchronized (TERRAIN_QUERY_REPORTED) {
                            if (TERRAIN_QUERY_REPORTED.add(vehicle)) {
                                LOGGER.warn("MTS block-ray terrain query unavailable; terrain telemetry invalidated.", terrainError);
                            }
                        }
                    }
                } else {
                    VEHICLE_GEOMETRY.remove(vehicle);
                    GROUND_CONTACT_GEOMETRY.remove(vehicle);
                    invalidateTerrainTelemetry(vehicle);
                }
                MtsChassisVelocityAdapter.Velocity velocity =
                        MtsChassisVelocityAdapter.adapt(kinematics);
                CHASSIS_VELOCITY.put(vehicle, velocity);
                // Estimate angular velocity from successive world-space basis snapshots,
                // not from unverified Euler-angle fields. World time is measured in ticks.
                MtsBasisAngularVelocityEstimator estimator;
                synchronized (BASIS_ANGULAR_ESTIMATORS) {
                    estimator = BASIS_ANGULAR_ESTIMATORS.get(vehicle);
                    if (estimator == null) {
                        estimator = new MtsBasisAngularVelocityEstimator();
                        BASIS_ANGULAR_ESTIMATORS.put(vehicle, estimator);
                    }
                }
                MtsBasisAngularVelocityEstimator.Result angularVelocity = estimator.update(
                        kinematics.headingX, kinematics.headingY, kinematics.headingZ,
                        kinematics.sideX, kinematics.sideY, kinematics.sideZ,
                        vehicle.world.getTotalWorldTime() / 20.0);
                BASIS_ANGULAR_VELOCITY.put(vehicle, angularVelocity);
                // Hydrate a per-entity solver state only after both linear and
                // angular kinematics are valid for this server update.
                if (velocity.valid && angularVelocity.valid) {
                    VehicleState solverState;
                    synchronized (SOLVER_CHASSIS_STATE) {
                        solverState = SOLVER_CHASSIS_STATE.get(vehicle);
                        if (solverState == null) {
                            solverState = new VehicleState();
                            SOLVER_CHASSIS_STATE.put(vehicle, solverState);
                        }
                    }
                    if (!MtsChassisStateAdapter.apply(kinematics, velocity,
                            vehicle.posX, vehicle.posZ,
                            angularVelocity.worldYRadPerSecond, solverState)) {
                        SOLVER_CHASSIS_STATE.remove(vehicle);
                    } else {
                        FourWheelVehicleProfile profile = VEHICLE_PROFILES.get(vehicle);
                        if (profile != null) {
                            profile.applyTo(solverState,
                                    SOLVER_WHEELS.get(vehicle).configs);
                        }
                        MtsPackVehiclePhysicsCalibration packCalibration =
                                PACK_PHYSICS_CALIBRATIONS.get(vehicle);
                        MtsVehicleParameterReader.Snapshot packParameters =
                                VEHICLE_PARAMETERS.get(vehicle);
                        if (packCalibration != null && packParameters != null) {
                            packCalibration.apply(MtsPackVehicleSnapshot.read(vehicle), solverState);
                        }
                    }
                } else {
                    SOLVER_CHASSIS_STATE.remove(vehicle);
                }
                WHEEL_SPEED_MISMATCH.put(vehicle,
                        MtsWheelSpeedMismatchTelemetry.calculate(
                                SOLVER_WHEELS.get(vehicle), velocity));
                applyLatestTireSlipTelemetry(vehicle, kinematics, velocity, angularVelocity);
            } else {
                invalidatePreForceTelemetry(vehicle);
            }

            int contactCount = 0;
            MtsWheelContactReader.CornerContact first = null;
            for (MtsWheelContactReader.CornerContact corner : corners) {
                if (corner != null && corner.contactCount > 0) {
                    contactCount += corner.contactCount;
                    if (first == null) first = corner;
                }
            }
            if (first != null) {
                synchronized (REPORTED) {
                    if (REPORTED.add(vehicle)) {
                        LOGGER.info("MTS pre-force hook active for vehicle {}: {} grounded "
                                        + "devices across four corner groups; first corner={} "
                                        + "localPos=[{}, {}, {}], angularVelocity={}, friction=[{}, {}].",
                                vehicle.getEntityId(), contactCount, first.cornerIndex,
                                first.x, first.y, first.z, first.angularVelocity,
                                first.motiveFriction, first.lateralFriction);
                    }
                }
            }
        } catch (ReflectiveOperationException | RuntimeException error) {
            invalidatePreForceTelemetry(vehicle);
            LOGGER.warn("MTS pre-force contact capture failed; original physics is unchanged.", error);
        }
    }

    /**
     * Clears every snapshot derived from the current pre-force sample. A failed
     * capture must not leave callers observing a previous tick as current data.
     */
    private static void invalidatePreForceTelemetry(Entity vehicle) {
        LATEST.remove(vehicle);
        GROUND_CONTACTS.remove(vehicle);
        SOLVER_WHEELS.remove(vehicle);
        CHASSIS_VELOCITY.remove(vehicle);
        SOLVER_CHASSIS_STATE.remove(vehicle);
        WHEEL_SPEED_MISMATCH.remove(vehicle);
        TIRE_SLIP_TELEMETRY.remove(vehicle);
        BASIS_ANGULAR_ESTIMATORS.remove(vehicle);
        BASIS_ANGULAR_VELOCITY.remove(vehicle);
        GROUND_CONTACT_GEOMETRY.remove(vehicle);
        VEHICLE_GEOMETRY.remove(vehicle);
        KINEMATICS.remove(vehicle);
        POST_FORCE_KINEMATICS.remove(vehicle);
        POST_GROUND.remove(vehicle);
        FORCE_OUTPUT.remove(vehicle);
        ENGINE_TELEMETRY.remove(vehicle);
        DRIVETRAIN_LAYOUT.remove(vehicle);
        VEHICLE_PARAMETERS.remove(vehicle);
        PACK_WHEEL_GEOMETRY.remove(vehicle);
        MtsPowertrainRuntime.clearSample(vehicle);
        MtsFourWheelSolverRuntime.clear(vehicle);
        invalidateTerrainTelemetry(vehicle);
    }

    /**
     * Breaks terrain-clearance history and removes cached hits whenever the
     * current update cannot produce a complete terrain sample. This prevents
     * callers from observing a previous tick's contact as if it were current.
     */
    private static void invalidateTerrainTelemetry(Entity vehicle) {
        TERRAIN_CONTACTS.remove(vehicle);
        invalidateSuspensionTelemetry(vehicle);
        if (vehicle.world == null) {
            TERRAIN_CLEARANCE.remove(vehicle);
            return;
        }
        MtsTerrainClearanceTracker tracker;
        synchronized (TERRAIN_CLEARANCE_TRACKERS) {
            tracker = TERRAIN_CLEARANCE_TRACKERS.get(vehicle);
            if (tracker == null) {
                tracker = new MtsTerrainClearanceTracker();
                TERRAIN_CLEARANCE_TRACKERS.put(vehicle, tracker);
            }
        }
        TERRAIN_CLEARANCE.put(vehicle, tracker.update(
                null, vehicle.world.getTotalWorldTime() / 20.0));
    }

    /** Captures the engine/propeller accumulator after MTS has calculated it. */
    public static void afterMtsForces(Object candidate) {
        if (!(candidate instanceof Entity)) return;
        Entity vehicle = (Entity) candidate;
        if (vehicle.world == null || vehicle.world.isRemote) {
            FORCE_OUTPUT.remove(vehicle);
            POST_FORCE_KINEMATICS.remove(vehicle);
            MtsPowertrainRuntime.clearSample(vehicle);
            MtsFourWheelSolverRuntime.clear(vehicle);
            MtsWheelSolverInputAdapter.AdaptedWheels solverWheels = SOLVER_WHEELS.get(vehicle);
            if (solverWheels != null) {
                MtsPowertrainRuntime.applyLatestTorqueTo(vehicle, solverWheels.configs);
            }
            return;
        }
        try {
            MtsForceOutputReader.Snapshot output = MtsForceOutputReader.read(vehicle);
            publishOrClear(FORCE_OUTPUT, vehicle, output);
            // Engine telemetry is sampled after MTS has updated its engine/force
            // accumulators. Native force values remain diagnostics, never SI torque.
            MtsEngineTelemetryReader.Snapshot engineTelemetry =
                    MtsEngineTelemetryReader.read(vehicle);
            publishOrClear(ENGINE_TELEMETRY, vehicle, engineTelemetry);
            MtsDrivetrainLayoutReader.Snapshot drivetrainLayout =
                    MtsDrivetrainLayoutReader.read(vehicle);
            publishOrClear(DRIVETRAIN_LAYOUT, vehicle, drivetrainLayout);
            // Pull mass, drag coefficient and axle ratio from the live MTS pack-backed
            // vehicle fields. Values stay in MTS-native units until independently calibrated.
            publishOrClear(VEHICLE_PARAMETERS, vehicle,
                    MtsVehicleParameterReader.read(vehicle, drivetrainLayout));
            // Explicit pack profiles gate SI torque calculation; stock MTS remains untouched.
            MtsPowertrainRuntime.update(vehicle);
            // Build the per-tick solver sample directly from the calibrated MTS telemetry.
            // Missing profile/steering/sensor data leaves stock MTS untouched and the solver idle.
            submitAutomaticFourWheelSample(vehicle, vehicle.world.getTotalWorldTime());
            boolean solverStepCompleted = MtsFourWheelSolverRuntime.step(
                    vehicle, vehicle.world.getTotalWorldTime(),
                    MtsPowertrainRuntime.getLatest(vehicle));
            MtsFourWheelSolverRuntime.Result solverResult =
                    MtsFourWheelSolverRuntime.getLatest(vehicle);
            // The just-completed solver sample supplies traction capacities for
            // the next engine update; profiles are only refreshed for this exact tick.
            if (solverStepCompleted && solverResult != null) {
                MtsPowertrainRuntime.refreshDifferentialSetups(vehicle, solverResult,
                        drivetrainLayout, vehicle.world.getTotalWorldTime());
            }
            if (solverResult != null) {
                reportSolverReadiness(vehicle, solverResult.groundReplacementBlockReason);
                if (solverStepCompleted) {
                    // Carry physical solver spin into the next MTS telemetry adaptation.
                    // This updates only RealisticIV's per-vehicle wheel state, not MTS motion.
                    getOrCreateWheelRotationState(vehicle).captureFrom(
                            solverResult.wheelAngularVelocityRadps,
                            solverResult.wheelAngularPositionRad);
                }
            }
            MtsWheelSolverInputAdapter.AdaptedWheels solverWheels = SOLVER_WHEELS.get(vehicle);
            if (solverWheels != null) {
                MtsPowertrainRuntime.applyLatestTorqueTo(vehicle, solverWheels.configs);
            }
            MtsVehicleKinematicsReader.Snapshot kinematics =
                    MtsVehicleKinematicsReader.read(vehicle);
            publishOrClear(POST_FORCE_KINEMATICS, vehicle, kinematics);
        } catch (ReflectiveOperationException | RuntimeException error) {
            FORCE_OUTPUT.remove(vehicle);
            ENGINE_TELEMETRY.remove(vehicle);
            DRIVETRAIN_LAYOUT.remove(vehicle);
            VEHICLE_PARAMETERS.remove(vehicle);
            MtsFourWheelSolverRuntime.clear(vehicle);
            MtsPowertrainRuntime.clearSample(vehicle);
            MtsWheelSolverInputAdapter.AdaptedWheels solverWheels = SOLVER_WHEELS.get(vehicle);
            if (solverWheels != null) {
                MtsPowertrainRuntime.applyLatestTorqueTo(vehicle, solverWheels.configs);
            }
            POST_FORCE_KINEMATICS.remove(vehicle);
            LOGGER.warn("MTS post-force capture failed; stale post-force telemetry was cleared.", error);
        }
    }

    /** Opts into planar MTS replacement; yaw mapping must be calibrated for the target build. */
    public static void enableFourWheelGroundReplacement(double mtsYawUnitsPerRadian, double mtsYawOffset) {
        MtsGroundOperationDispatcher.register(new MtsFourWheelGroundOperationOverride(mtsYawUnitsPerRadian, mtsYawOffset));
    }

    /** Immediately restores stock MTS braking, skid and steering operations. */
    public static void disableFourWheelGroundReplacement() { MtsGroundOperationDispatcher.register(null); }

    /**
     * Called by the transformer before the stock ground-operation method.
     * Returns true to execute stock MTS behavior; false only when a registered
     * replacement successfully handled the complete ground-operation step.
     */
    public static boolean shouldRunStockGroundOperations(Object candidate) {
        return MtsGroundOperationDispatcher.shouldRunStock(candidate);
    }

    /**
     * Captures chassis state after MTS has applied brakes/skid/steering ground operations,
     * but before moveVehicle() performs the entity movement stage.
     */
    public static void afterMtsGroundOperations(Object candidate) {
        if (!(candidate instanceof Entity)) return;
        Entity vehicle = (Entity) candidate;
        if (vehicle.world == null || vehicle.world.isRemote) {
            POST_GROUND.remove(vehicle);
            return;
        }
        try {
            MtsVehicleKinematicsReader.Snapshot snapshot =
                    MtsVehicleKinematicsReader.read(vehicle);
            publishOrClear(POST_GROUND, vehicle, snapshot);
            // MTS 25.0.0 has already completed braking/skid/steering here. Apply
            // our planar solver output only after stock operations, immediately
            // before moveVehicle(); failed readiness/writeback leaves MTS intact.
            MtsGroundOperationDispatcher.applyAfterStock(vehicle);
        } catch (ReflectiveOperationException | RuntimeException error) {
            POST_GROUND.remove(vehicle);
            LOGGER.warn("MTS post-ground telemetry capture failed; stale post-ground telemetry was cleared.", error);
        }
    }

    /**
     * Latest MTS ground-box state. Probe coordinates are vehicle-local lower
     * box points; flags are stock collision state, not suspension compression.
     */
    public static MtsGroundContactReader.CornerContact[] getLatestGroundContacts(Entity vehicle) {
        MtsGroundContactReader.CornerContact[] contacts = GROUND_CONTACTS.get(vehicle);
        return contacts == null ? MtsGroundContactReader.emptyCorners() : contacts.clone();
    }

    /** Clears both the public measurement and solver provenance after any sensor gap. */
    private static void invalidateSuspensionTelemetry(Entity vehicle) {
        clearSuspensionTelemetry(SUSPENSION_TELEMETRY, SUSPENSION_KINEMATICS, vehicle);
        clearMeasuredSuspension(vehicle);
    }

    private static void updateSuspensionTravel(Entity vehicle,
            MtsVehicleKinematicsReader.Snapshot kinematics,
            MtsVehicleGeometryAdapter.Snapshot geometry,
            MtsGroundContactReader.CornerContact[] ground,
            MtsTerrainContactAdapter.Snapshot terrain, long tick) {
        MtsSuspensionTravelSensor.Calibration calibration = SUSPENSION_CALIBRATIONS.get(vehicle);
        if (calibration == null) {
            invalidateSuspensionTelemetry(vehicle);
            return;
        }
        FourWheelSuspensionKinematics tracker;
        synchronized (SUSPENSION_KINEMATICS) {
            tracker = SUSPENSION_KINEMATICS.get(vehicle);
            if (tracker == null) {
                tracker = new FourWheelSuspensionKinematics();
                SUSPENSION_KINEMATICS.put(vehicle, tracker);
            }
        }
        try {
            MtsSuspensionTravelSensor.Measurement[] measurements =
                    MtsSuspensionTravelSensor.measure(calibration, kinematics,
                            geometry.originX, geometry.originY, geometry.originZ, ground, terrain);
            FourWheelSuspensionKinematics.Result result =
                    MtsSuspensionTravelSensor.update(tracker, tick, calibration, measurements, 0.05);
            if (result == null) {
                SUSPENSION_TELEMETRY.remove(vehicle);
                clearMeasuredSuspension(vehicle);
            } else {
                SUSPENSION_TELEMETRY.put(vehicle, new MtsSuspensionTravelSnapshot(measurements, result));
                applyMeasuredSuspension(vehicle, result);
            }
        } catch (RuntimeException invalid) {
            invalidateSuspensionTelemetry(vehicle);
        }
    }

    private static void applyMeasuredSuspension(Entity vehicle, FourWheelSuspensionKinematics.Result result) {
        MtsWheelSolverInputAdapter.AdaptedWheels wheels = SOLVER_WHEELS.get(vehicle);
        if (wheels == null || wheels.inputs == null || wheels.inputs.length != 4) return;
        for (int i=0;i<4;i++) {
            FourWheelSolver.WheelInput input = wheels.inputs[i];
            input.compressionM = result.getCompressionM(i);
            input.compressionVelocityMps = result.getCompressionVelocityMps(i);
            input.hasMeasuredSuspensionState = true;
        }
    }

    private static void clearMeasuredSuspension(Entity vehicle) {
        MtsWheelSolverInputAdapter.AdaptedWheels wheels = SOLVER_WHEELS.get(vehicle);
        if (wheels == null || wheels.inputs == null || wheels.inputs.length != 4) return;
        for (FourWheelSolver.WheelInput input : wheels.inputs) {
            if (input != null) {
                input.compressionM = 0.0;
                input.compressionVelocityMps = 0.0;
                input.hasMeasuredSuspensionState = false;
            }
        }
    }

    /** Immutable diagnostic snapshot; valid only when all four calibrated corners measured this tick. */
    public static final class MtsSuspensionTravelSnapshot {
        public final FourWheelSuspensionKinematics.Result kinematics;
        private final MtsSuspensionTravelSensor.Measurement[] measurements;
        private MtsSuspensionTravelSnapshot(MtsSuspensionTravelSensor.Measurement[] m,
                FourWheelSuspensionKinematics.Result result) {
            measurements = m.clone(); kinematics = result;
        }
        public boolean isCornerValid(int corner) { return measurements[corner] != null && measurements[corner].valid; }
        public double getMeasuredLengthM(int corner) { return measurements[corner].measuredLengthM; }
        public double getLateralDeviationM(int corner) { return measurements[corner].lateralDeviationM; }
    }

    /** Registers explicit per-vehicle suspension geometry in heading/side/up coordinates, FL/FR/RL/RR. */
    public static void registerSuspensionCalibration(Entity vehicle,
            MtsSuspensionTravelSensor.Calibration calibration) {
        if (vehicle == null || calibration == null)
            throw new IllegalArgumentException("Vehicle and explicit suspension calibration are required");
        SUSPENSION_CALIBRATIONS.put(vehicle, calibration);
        invalidateSuspensionTelemetry(vehicle);
    }

    public static void unregisterSuspensionCalibration(Entity vehicle) {
        if (vehicle != null) {
            SUSPENSION_CALIBRATIONS.remove(vehicle);
            invalidateSuspensionTelemetry(vehicle);
        }
    }

    /** Latest calibrated four-corner suspension estimate; null means incomplete/unavailable. */
    public static MtsSuspensionTravelSnapshot getLatestSuspensionTravel(Entity vehicle) {
        return SUSPENSION_TELEMETRY.get(vehicle);
    }

    /** Latest world-space MTS lower-probe points; not terrain hit points or tire patches. */
    public static MtsGroundContactGeometryAdapter.Snapshot getLatestGroundContactGeometry(Entity vehicle) {
        return GROUND_CONTACT_GEOMETRY.get(vehicle);
    }

    /** Latest verified solid-block ray hits below eligible ground probes; not suspension travel. */
    public static MtsTerrainContactAdapter.Snapshot getLatestTerrainContacts(Entity vehicle) {
        return TERRAIN_CONTACTS.get(vehicle);
    }

    /** Per-corner change rate of probe-to-terrain clearance; diagnostic, not suspension velocity. */
    public static MtsTerrainClearanceTracker.Snapshot getLatestTerrainClearance(Entity vehicle) {
        return TERRAIN_CLEARANCE.get(vehicle);
    }

    /** Latest world-space wheel reference geometry; not tire contact-patch geometry. */
    public static MtsVehicleGeometryAdapter.Snapshot getLatestVehicleGeometry(Entity vehicle) {
        return VEHICLE_GEOMETRY.get(vehicle);
    }

    public static MtsForceOutputReader.Snapshot getLatestForceOutput(Entity vehicle) {
        return FORCE_OUTPUT.get(vehicle);
    }

    /** Registers or clears explicit per-vehicle SI mass/aero conversion. */
    public static void registerPackPhysicsCalibration(Entity vehicle,
            MtsPackVehiclePhysicsCalibration calibration) {
        if (vehicle == null) throw new IllegalArgumentException("Vehicle is required");
        if (calibration == null) PACK_PHYSICS_CALIBRATIONS.remove(vehicle);
        else PACK_PHYSICS_CALIBRATIONS.put(vehicle, calibration);
    }

    public static void unregisterPackPhysicsCalibration(Entity vehicle) {
        if (vehicle != null) PACK_PHYSICS_CALIBRATIONS.remove(vehicle);
    }

    /** Registers explicit pack-specific SI engine profiles for this live vehicle. */
    public static void registerPowertrainProfiles(Entity vehicle, MtsPowertrainAdapter.EngineProfile[] profiles) {
        MtsPowertrainRuntime.register(vehicle, profiles);
    }

    /** Registers an explicit per-vehicle mapping from MTS block slipperiness to tire-road friction coefficient. */
    public static void registerSurfaceGripCalibration(Entity vehicle, MtsSurfaceGripCalibration calibration) {
        if (vehicle == null || calibration == null) {
            throw new IllegalArgumentException("Vehicle and explicit surface-grip calibration are required");
        }
        SURFACE_GRIP_CALIBRATIONS.put(vehicle, calibration.copy());
    }

    /** Removes the per-vehicle surface-grip mapping; unknown surfaces remain uncalibrated. */
    public static void unregisterSurfaceGripCalibration(Entity vehicle) {
        if (vehicle != null) SURFACE_GRIP_CALIBRATIONS.remove(vehicle);
    }

    /** Removes this vehicle's pack profile and cached torque output. */
    public static void unregisterPowertrainProfiles(Entity vehicle) {
        MtsPowertrainRuntime.unregister(vehicle);
    }

    /** Latest SI wheel torque in FL, FR, RL, RR order; null means unavailable. */
    public static PowertrainTorqueDistributor.Result getLatestPowertrainResult(Entity vehicle) {
        return MtsPowertrainRuntime.getLatest(vehicle);
    }

    /**
     * Supplies a complete, calibrated SI sample for one exact server world tick.
     * This is opt-in; incomplete MTS telemetry is never promoted to solver input.
     */
    public static boolean submitFourWheelSolverSample(Entity vehicle, long tick,
            VehicleState state, FourWheelSolver.WheelConfig[] configs,
            FourWheelSolver.WheelInput[] inputs) {
        if (vehicle == null || vehicle.world == null || vehicle.world.isRemote) return false;
        try {
            MtsFourWheelSolverRuntime.submitSample(vehicle, tick, state, configs, inputs,
                    VEHICLE_PROFILES.get(vehicle));
            return true;
        } catch (RuntimeException invalidSample) {
            MtsFourWheelSolverRuntime.clear(vehicle);
            LOGGER.warn("Rejected incomplete four-wheel SI solver sample.", invalidSample);
            return false;
        }
    }

    /** Submits measured four-corner SI contact data after validating travel and tire inputs. */
    public static boolean submitFourWheelSolverSample(Entity vehicle, long tick,
            VehicleState state, FourWheelSolver.WheelConfig[] configs,
            dev.realisticiv.physics.FourWheelContactSample contactSample) {
        if (vehicle == null || vehicle.world == null || vehicle.world.isRemote) return false;
        try {
            MtsFourWheelSolverRuntime.submitSample(vehicle, tick, state, configs,
                    contactSample, VEHICLE_PROFILES.get(vehicle));
            return true;
        } catch (RuntimeException invalidSample) {
            MtsFourWheelSolverRuntime.clear(vehicle);
            LOGGER.warn("Rejected incomplete four-wheel SI contact sample.", invalidSample);
            return false;
        }
    }

    /** Latest shadow solver result; never written back to the live MTS entity. */
    public static MtsFourWheelSolverRuntime.Result getLatestFourWheelSolverResult(Entity vehicle) {
        return MtsFourWheelSolverRuntime.getLatest(vehicle);
    }

    /** Latest powered-vehicle engine/gearbox telemetry; all values remain MTS-native. */
    public static MtsEngineTelemetryReader.Snapshot getLatestEngineTelemetry(Entity vehicle) {
        return ENGINE_TELEMETRY.get(vehicle);
    }

    /** Latest per-engine driven-wheel topology mapped to FL, FR, RL, RR slots. */
    public static MtsDrivetrainLayoutReader.Snapshot getLatestDrivetrainLayout(Entity vehicle) {
        return DRIVETRAIN_LAYOUT.get(vehicle);
    }

    /** Latest automatically extracted MTS pack-backed vehicle parameters (native units). */
    public static MtsVehicleParameterReader.Snapshot getLatestVehicleParameters(Entity vehicle) {
        return VEHICLE_PARAMETERS.get(vehicle);
    }

    /**
     * Latest installed per-corner wheel dimensions and local reference points,
     * including airborne wheels. Values retain native MTS units; they are not
     * tire stiffness, inertia, suspension travel, or contact-patch measurements.
     */
    public static MtsWheelPackGeometryReader.Snapshot getLatestPackWheelGeometry(Entity vehicle) {
        return PACK_WHEEL_GEOMETRY.get(vehicle);
    }

    public static MtsVehicleKinematicsReader.Snapshot getLatestKinematics(Entity vehicle) {
        return KINEMATICS.get(vehicle);
    }

    /** Signed chassis-local velocity derived from MTS motion and its heading/side basis. */
    public static MtsChassisVelocityAdapter.Velocity getLatestChassisVelocity(Entity vehicle) {
        return CHASSIS_VELOCITY.get(vehicle);
    }

    /**
     * Returns a detached copy of the current SI chassis state assembled during
     * the latest valid server-side pre-force sample. This is input hydration
     * only; the hook does not advance the solver or write motion back to MTS.
     */
    public static VehicleState getLatestSolverChassisState(Entity vehicle) {
        VehicleState state = SOLVER_CHASSIS_STATE.get(vehicle);
        return state == null ? null : MtsChassisStateAdapter.copyOf(state);
    }

    /** World angular velocity estimated from consecutive MTS heading/side bases. */
    public static MtsBasisAngularVelocityEstimator.Result getLatestBasisAngularVelocity(Entity vehicle) {
        return BASIS_ANGULAR_VELOCITY.get(vehicle);
    }

    /** Magnitude-only wheel/chassis speed comparison; diagnostic, never a tire-force input. */
    public static MtsWheelSpeedMismatchTelemetry getLatestWheelSpeedMismatch(Entity vehicle) {
        return WHEEL_SPEED_MISMATCH.get(vehicle);
    }

    public static MtsVehicleKinematicsReader.Snapshot getLatestPostGroundKinematics(Entity vehicle) {
        return POST_GROUND.get(vehicle);
    }

    /** Delta caused between the post-force and post-ground-operation boundaries. */
    public static MtsVehicleKinematicsDelta getLatestGroundOperationDelta(Entity vehicle) {
        return MtsVehicleKinematicsDelta.between(
                POST_FORCE_KINEMATICS.get(vehicle), POST_GROUND.get(vehicle));
    }

    /**
     * Returns conservative SI wheel inputs. Grip remains zero until MTS slip,
     * suspension and tire-grip semantics are calibrated; callers must not
     * interpret this snapshot as a force-ready replacement configuration.
     */
    private static void applyLatestTireSlipTelemetry(Entity vehicle,
            MtsVehicleKinematicsReader.Snapshot kinematics,
            MtsChassisVelocityAdapter.Velocity velocity,
            MtsBasisAngularVelocityEstimator.Result angularVelocity) {
        MtsWheelSolverInputAdapter.AdaptedWheels wheels = SOLVER_WHEELS.get(vehicle);
        MtsTerrainContactAdapter.Snapshot terrain = TERRAIN_CONTACTS.get(vehicle);
        MtsWheelContactReader.CornerContact[] corners = LATEST.get(vehicle);
        double[] steering = STEERING_ANGLES.get(vehicle);
        WheelRotationState rotation = WHEEL_ROTATION.get(vehicle);
        MtsVehicleGeometryAdapter.Snapshot geometry = VEHICLE_GEOMETRY.get(vehicle);
        if (wheels == null || terrain == null || corners == null || steering == null
                || rotation == null || !rotation.isInitialized() || geometry == null
                || velocity == null || !velocity.valid || angularVelocity == null || !angularVelocity.valid) {
            TIRE_SLIP_TELEMETRY.remove(vehicle);
            return;
        }
        double[] speeds = new double[4];
        double[] radii = new double[4];
        for (int i = 0; i < 4; i++) {
            speeds[i] = rotation.getAngularVelocityRadps(i);
            radii[i] = corners[i] == null ? Double.NaN : corners[i].getWheelRadiusMeters();
        }
        try {
            MtsTireSlipTelemetry.Snapshot snapshot = MtsTireSlipTelemetry.calculate(
                    geometry.originX, geometry.originY, geometry.originZ,
                    kinematics.headingX, kinematics.headingY, kinematics.headingZ,
                    kinematics.sideX, kinematics.sideY, kinematics.sideZ,
                    velocity.worldXMetresPerSecond, velocity.worldYMetresPerSecond,
                    velocity.worldZMetresPerSecond,
                    angularVelocity.worldXRadPerSecond, angularVelocity.worldYRadPerSecond,
                    angularVelocity.worldZRadPerSecond,
                    terrain, steering, speeds, radii);
            snapshot.applyTo(wheels.inputs);
            TIRE_SLIP_TELEMETRY.put(vehicle, snapshot);
        } catch (IllegalArgumentException invalid) {
            TIRE_SLIP_TELEMETRY.remove(vehicle);
        }
    }

    private static WheelRotationState getOrCreateWheelRotationState(Entity vehicle) {
        synchronized (WHEEL_ROTATION) {
            WheelRotationState state = WHEEL_ROTATION.get(vehicle);
            if (state == null) {
                state = new WheelRotationState();
                WHEEL_ROTATION.put(vehicle, state);
            }
            return state;
        }
    }

    /** Registers calibrated front/rear wheel steering angles in radians (FL, FR, RL, RR). */
    public static void registerWheelSteeringAngles(Entity vehicle, double[] anglesRadians) {
        if (vehicle == null || anglesRadians == null || anglesRadians.length != 4) {
            throw new IllegalArgumentException("Vehicle and four steering angles are required");
        }
        double[] copy = anglesRadians.clone();
        for (double angle : copy) {
            if (!Double.isFinite(angle)) {
                throw new IllegalArgumentException("Steering angles must be finite radians");
            }
        }
        STEERING_ANGLES.put(vehicle, copy);
    }

    public static void unregisterWheelSteeringAngles(Entity vehicle) {
        if (vehicle != null) {
            STEERING_ANGLES.remove(vehicle);
            TIRE_SLIP_TELEMETRY.remove(vehicle);
        }
    }

    /**
     * Automatically assembles this tick's solver sample from the latest MTS
     * chassis/wheel telemetry. It requires an explicit SI vehicle profile and
     * calibrated steering geometry; incomplete tire/suspension provenance keeps
     * replacement disabled inside the runtime readiness gate.
     */
    private static boolean submitAutomaticFourWheelSample(Entity vehicle, long tick) {
        FourWheelVehicleProfile profile = VEHICLE_PROFILES.get(vehicle);
        VehicleState chassis = SOLVER_CHASSIS_STATE.get(vehicle);
        MtsWheelSolverInputAdapter.AdaptedWheels wheels = SOLVER_WHEELS.get(vehicle);
        double[] steering = STEERING_ANGLES.get(vehicle);
        if (profile == null) {
            reportSolverReadiness(vehicle, "no calibrated four-wheel vehicle profile registered");
            return false;
        }
        if (chassis == null) {
            reportSolverReadiness(vehicle, "MTS chassis kinematics are unavailable");
            return false;
        }
        if (wheels == null || wheels.inputs == null || wheels.inputs.length != 4) {
            reportSolverReadiness(vehicle, "MTS four-corner wheel telemetry is unavailable");
            return false;
        }
        if (steering == null) {
            reportSolverReadiness(vehicle, "four-wheel steering angles are not calibrated");
            return false;
        }
        try {
            VehicleState state = MtsChassisStateAdapter.copyOf(chassis);
            FourWheelSolver.WheelConfig[] configs = profile.copyWheelConfigs();
            double frontSteering = (steering[0] + steering[1]) * 0.5;
            state.steering = frontSteering;
            for (int i = 0; i < 4; i++) {
                if (wheels.inputs[i] == null || !Double.isFinite(steering[i])) return false;
                configs[i].steerAngleRad = steering[i];
            }
            MtsFourWheelSolverRuntime.submitSample(vehicle, tick, state, configs,
                    wheels.inputs, profile);
            return true;
        } catch (RuntimeException invalidSample) {
            MtsFourWheelSolverRuntime.clear(vehicle);
            return false;
        }
    }

    /**
     * Records a readiness transition once per distinct reason to avoid log spam.
     * A null reason means the four-wheel sample passed every live-writeback gate.
     */
    private static void reportSolverReadiness(Entity vehicle, String reason) {
        if (vehicle == null) return;
        String previous;
        synchronized (SOLVER_READINESS_REASONS) {
            previous = SOLVER_READINESS_REASONS.get(vehicle);
            if (reason == null) SOLVER_READINESS_REASONS.remove(vehicle);
            else SOLVER_READINESS_REASONS.put(vehicle, reason);
        }
        if (reason == null) {
            if (previous != null) {
                LOGGER.info("RealisticIV four-wheel solver inputs are now calibrated for vehicle {}.",
                        vehicle.getEntityId());
            }
        } else if (!reason.equals(previous)) {
            LOGGER.info("RealisticIV four-wheel solver for vehicle {} remains in safe shadow mode: {}. "
                    + "Stock MTS physics is retained.", vehicle.getEntityId(), reason);
        }
    }

    /** Latest reason this vehicle remains in shadow mode; null means the latest sample passed its gate. */
    public static String getFourWheelSolverReadinessBlockReason(Entity vehicle) {
        if (vehicle == null) return "vehicle is null";
        MtsFourWheelSolverRuntime.Result result = MtsFourWheelSolverRuntime.getLatest(vehicle);
        if (result != null) return result.groundReplacementBlockReason;
        String reason = SOLVER_READINESS_REASONS.get(vehicle);
        return reason == null ? "no current-tick solver sample" : reason;
    }

    /**
     * Registers an explicit per-vehicle SI calibration. Passing null removes it.
     * The profile is immutable and weak-keyed; stock MTS physics is unaffected.
     */
    public static void registerVehiclePhysicsProfile(Entity vehicle,
                                                       FourWheelVehicleProfile profile) {
        if (vehicle == null) throw new IllegalArgumentException("Vehicle is required");
        if (profile == null) VEHICLE_PROFILES.remove(vehicle);
        else VEHICLE_PROFILES.put(vehicle, profile);
    }

    /** Returns the immutable profile registered for this vehicle, or null. */
    public static FourWheelVehicleProfile getVehiclePhysicsProfile(Entity vehicle) {
        return vehicle == null ? null : VEHICLE_PROFILES.get(vehicle);
    }

    public static void clearVehiclePhysicsProfile(Entity vehicle) {
        if (vehicle != null) VEHICLE_PROFILES.remove(vehicle);
    }

    /**
     * Converts four measured suspension lengths into FL/FR/RL/RR compression and
     * damper velocity. Caller supplies geometry measured along each suspension axis.
     */
    public static FourWheelSuspensionKinematics.Result updateFourWheelSuspension(
            Entity vehicle, long tick, double[] restLengthsM, double[] measuredLengthsM,
            double[] maxCompressionM, double[] maxDroopM, double dtSeconds) {
        if (vehicle == null || vehicle.world == null || vehicle.world.isRemote) return null;
        synchronized (SUSPENSION_KINEMATICS) {
            FourWheelSuspensionKinematics tracker = SUSPENSION_KINEMATICS.get(vehicle);
            if (tracker == null) {
                tracker = new FourWheelSuspensionKinematics();
                SUSPENSION_KINEMATICS.put(vehicle, tracker);
            }
            return tracker.update(tick, restLengthsM, measuredLengthsM,
                    maxCompressionM, maxDroopM, dtSeconds);
        }
    }

    /** Breaks suspension velocity history after teleport, unload, or lost geometry. */
    public static void invalidateFourWheelSuspension(Entity vehicle) {
        if (vehicle == null) return;
        FourWheelSuspensionKinematics tracker = SUSPENSION_KINEMATICS.get(vehicle);
        if (tracker != null) tracker.invalidate();
    }

    /** Persistent physical wheel state for this vehicle, never sourced from MTS animation. */
    public static WheelRotationState getWheelRotationState(Entity vehicle) {
        return vehicle == null ? null : getOrCreateWheelRotationState(vehicle);
    }

    /**
     * Commits the latest adapted wheel DTOs after a successful external solver step.
     * The solver must have completed its chassis transaction before this is called.
     */
    public static void commitLatestSolvedWheelRotation(Entity vehicle) {
        if (vehicle == null) return;
        MtsWheelSolverInputAdapter.AdaptedWheels adapted = SOLVER_WHEELS.get(vehicle);
        if (adapted != null) adapted.commitRotationState();
    }

    public static MtsWheelSolverInputAdapter.AdaptedWheels getLatestSolverWheels(Entity vehicle) {
        return SOLVER_WHEELS.get(vehicle);
    }

    public static MtsWheelContactReader.CornerContact[] getLatestCorners(Entity vehicle) {
        MtsWheelContactReader.CornerContact[] corners = LATEST.get(vehicle);
        return corners == null ? MtsWheelContactReader.emptyCorners() : corners.clone();
    }
}
