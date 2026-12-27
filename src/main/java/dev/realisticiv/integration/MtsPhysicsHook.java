package dev.realisticiv.integration;

import java.util.Collections;
import java.util.Map;
import java.util.Set;
import java.util.WeakHashMap;

import net.minecraft.entity.Entity;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

/**
 * Callback invoked from the transformed MTS update() method, after MTS has
 * refreshed ground-device collisions and immediately before force calculation.
 * This stage only captures live input data; it does not change MTS motion.
 */
public final class MtsPhysicsHook {
    private static final Logger LOGGER = LogManager.getLogger("realisticiv/physics-hook");
    private static final Map<Entity, MtsWheelContactReader.CornerContact[]> LATEST =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsWheelContactReader.CornerContact[]>());
    private static final Map<Entity, MtsVehicleKinematicsReader.Snapshot> KINEMATICS =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsVehicleKinematicsReader.Snapshot>());
    private static final Map<Entity, MtsForceOutputReader.Snapshot> FORCE_OUTPUT =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, MtsForceOutputReader.Snapshot>());
    private static final Set<Entity> REPORTED =
            Collections.newSetFromMap(new WeakHashMap<Entity, Boolean>());

    private MtsPhysicsHook() { }

    public static void beforeMtsForces(Object candidate) {
        if (!(candidate instanceof Entity)) return;
        Entity vehicle = (Entity) candidate;
        if (vehicle.world == null || vehicle.world.isRemote) return;

        try {
            MtsWheelContactReader.CornerContact[] corners =
                    MtsWheelContactReader.readCorners(vehicle);
            LATEST.put(vehicle, corners);
            MtsVehicleKinematicsReader.Snapshot kinematics =
                    MtsVehicleKinematicsReader.read(vehicle);
            if (kinematics != null) KINEMATICS.put(vehicle, kinematics);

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
                                        + "localPos=[{}, {}, {}], angularVelocity={}, "
                                        + "friction=[{}, {}].",
                                vehicle.getEntityId(), contactCount, first.cornerIndex,
                                first.x, first.y, first.z, first.angularVelocity,
                                first.motiveFriction, first.lateralFriction);
                    }
                }
            }
        } catch (ReflectiveOperationException | RuntimeException error) {
            LOGGER.warn("MTS pre-force contact capture failed; original physics is unchanged.", error);
        }
    }

    /** Captures the engine/propeller accumulator after MTS has calculated it. */
    public static void afterMtsForces(Object candidate) {
        if (!(candidate instanceof Entity)) return;
        Entity vehicle = (Entity) candidate;
        if (vehicle.world == null || vehicle.world.isRemote) return;
        try {
            MtsForceOutputReader.Snapshot output = MtsForceOutputReader.read(vehicle);
            if (output != null) FORCE_OUTPUT.put(vehicle, output);
        } catch (ReflectiveOperationException | RuntimeException error) {
            LOGGER.warn("MTS post-force capture failed; original physics is unchanged.", error);
        }
    }

    public static MtsForceOutputReader.Snapshot getLatestForceOutput(Entity vehicle) {
        return FORCE_OUTPUT.get(vehicle);
    }

    public static MtsVehicleKinematicsReader.Snapshot getLatestKinematics(Entity vehicle) {
        return KINEMATICS.get(vehicle);
    }

    public static MtsWheelContactReader.CornerContact[] getLatestCorners(Entity vehicle) {
        MtsWheelContactReader.CornerContact[] corners = LATEST.get(vehicle);
        return corners == null ? MtsWheelContactReader.emptyCorners() : corners.clone();
    }
}
