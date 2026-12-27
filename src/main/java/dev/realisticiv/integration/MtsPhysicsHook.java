package dev.realisticiv.integration;

import java.util.Collections;
import java.util.List;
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
    private static final Map<Entity, List<MtsWheelContactReader.Contact>> LATEST =
            Collections.synchronizedMap(
                    new WeakHashMap<Entity, List<MtsWheelContactReader.Contact>>());
    private static final Set<Entity> REPORTED =
            Collections.newSetFromMap(new WeakHashMap<Entity, Boolean>());

    private MtsPhysicsHook() { }

    public static void beforeMtsForces(Object candidate) {
        if (!(candidate instanceof Entity)) return;
        Entity vehicle = (Entity) candidate;
        if (vehicle.world == null || vehicle.world.isRemote) return;

        try {
            List<MtsWheelContactReader.Contact> contacts =
                    MtsWheelContactReader.read(vehicle);
            LATEST.put(vehicle, contacts);
            if (!contacts.isEmpty()) {
                synchronized (REPORTED) {
                    if (REPORTED.add(vehicle)) {
                        MtsWheelContactReader.Contact first = contacts.get(0);
                        LOGGER.info("MTS pre-force hook active for vehicle {}: {} grounded "
                                        + "devices; first localPos=[{}, {}, {}], omega={} rad/s, "
                                        + "friction=[{}, {}].",
                                vehicle.getEntityId(), contacts.size(), first.x, first.y, first.z,
                                first.angularVelocity, first.motiveFriction, first.lateralFriction);
                    }
                }
            }
        } catch (ReflectiveOperationException | RuntimeException error) {
            LOGGER.warn("MTS pre-force contact capture failed; original physics is unchanged.", error);
        }
    }

    public static List<MtsWheelContactReader.Contact> getLatestContacts(Entity vehicle) {
        List<MtsWheelContactReader.Contact> contacts = LATEST.get(vehicle);
        return contacts == null ? Collections.<MtsWheelContactReader.Contact>emptyList() : contacts;
    }
}
