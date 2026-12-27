package dev.realisticiv.integration;

import java.lang.reflect.Method;
import java.util.Collections;
import java.util.Map;
import java.util.WeakHashMap;

import net.minecraft.entity.Entity;
import net.minecraft.world.World;
import net.minecraftforge.event.world.WorldEvent;
import net.minecraftforge.fml.common.eventhandler.SubscribeEvent;
import net.minecraftforge.fml.common.gameevent.TickEvent;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

/**
 * Runtime-only compatibility bridge for MTS 24.0.0.
 *
 * It deliberately uses reflection so RealisticIV does not bundle or compile
 * against MTS classes. This first integration stage observes authoritative
 * server-side vehicle state only; it does not overwrite MTS movement.
 */
public final class MtsRuntimeBridge {
    private static final Logger LOGGER = LogManager.getLogger("realisticiv/integration");
    private static final String VEHICLE_CLASS =
            "minecrafttransportsimulator.entities.instances.EntityVehicleF_Physics";

    private final Map<Entity, Boolean> reportedVehicles =
            Collections.synchronizedMap(new WeakHashMap<Entity, Boolean>());
    private final Map<Entity, Boolean> reportedGroundContacts =
            Collections.synchronizedMap(new WeakHashMap<Entity, Boolean>());
    private Method massGetter;
    private boolean massLookupAttempted;

    @SubscribeEvent
    public void onWorldTick(TickEvent.WorldTickEvent event) {
        if (event.phase != TickEvent.Phase.END || event.world.isRemote) {
            return;
        }

        World world = event.world;
        for (Entity entity : world.loadedEntityList) {
            if (!isMtsVehicle(entity)) {
                continue;
            }
            if (entity.ticksExisted % 5 == 0) {
                reportGroundContactsOnce(entity);
            }
            reportOnce(entity);
        }
    }

    @SubscribeEvent
    public void onWorldUnload(WorldEvent.Unload event) {
        if (event.getWorld().isRemote) {
            return;
        }
        // Weak keys also ensure unloaded entities cannot be retained by this bridge.
        synchronized (reportedVehicles) {
            reportedVehicles.size();
        }
    }

    private void reportGroundContactsOnce(Entity entity) {
        synchronized (reportedGroundContacts) {
            if (reportedGroundContacts.containsKey(entity)) return;
        }
        try {
            java.util.List<MtsWheelContactReader.Contact> contacts =
                    MtsWheelContactReader.read(entity);
            if (contacts.isEmpty()) return;
            synchronized (reportedGroundContacts) {
                if (reportedGroundContacts.containsKey(entity)) return;
                reportedGroundContacts.put(entity, Boolean.TRUE);
            }
            LOGGER.info("MTS wheel contact snapshot for vehicle {}: {} grounded devices; "
                            + "first contact localPos=[{}, {}, {}], omega={} rad/s, "
                            + "size=[{}, {}], friction=[{}, {}].",
                    entity.getEntityId(), contacts.size(),
                    contacts.get(0).x, contacts.get(0).y, contacts.get(0).z,
                    contacts.get(0).angularVelocity, contacts.get(0).width,
                    contacts.get(0).height, contacts.get(0).motiveFriction,
                    contacts.get(0).lateralFriction);
        } catch (ReflectiveOperationException | RuntimeException ex) {
            LOGGER.warn("Could not read MTS 24.0.0 ground-device contacts; physics remains untouched.", ex);
        }
    }

    private boolean isMtsVehicle(Entity entity) {
        Class<?> type = entity.getClass();
        while (type != null) {
            if (VEHICLE_CLASS.equals(type.getName())) {
                return true;
            }
            type = type.getSuperclass();
        }
        return false;
    }

    private void reportOnce(Entity entity) {
        synchronized (reportedVehicles) {
            if (reportedVehicles.containsKey(entity)) {
                return;
            }
            reportedVehicles.put(entity, Boolean.TRUE);
        }

        double massKg = readMass(entity);
        LOGGER.info("Attached MTS 24.0.0 runtime bridge to vehicle {} (mass={} kg, "
                        + "motion=[{}, {}, {}], yaw={} deg). Physics override remains disabled.",
                entity.getEntityId(), massKg, entity.motionX, entity.motionY,
                entity.motionZ, entity.rotationYaw);
    }

    private double readMass(Entity entity) {
        if (!massLookupAttempted) {
            massLookupAttempted = true;
            try {
                massGetter = entity.getClass().getMethod("getMass");
            } catch (ReflectiveOperationException ex) {
                LOGGER.warn("MTS 24.0.0 getMass() was not accessible; using safe fallback.", ex);
            }
        }
        if (massGetter == null) {
            return Double.NaN;
        }
        try {
            Object value = massGetter.invoke(entity);
            return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
        } catch (ReflectiveOperationException ex) {
            LOGGER.warn("Could not read MTS vehicle mass; physics remains untouched.", ex);
            return Double.NaN;
        }
    }
}
