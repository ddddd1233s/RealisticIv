package dev.realisticiv.integration;

import net.minecraft.entity.Entity;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

/**
 * Fail-safe dispatcher for optional MTS ground-operation replacement.
 * No override is registered by default, so stock MTS behavior always runs.
 */
public final class MtsGroundOperationDispatcher {
    private static final Logger LOGGER = LogManager.getLogger("realisticiv/ground-override");
    private static volatile MtsGroundOperationOverride override;

    private MtsGroundOperationDispatcher() { }

    /**
     * Registers a complete replacement. Passing null restores stock MTS behavior.
     * Register during server initialization, not from a per-tick callback.
     */
    public static void register(MtsGroundOperationOverride replacement) {
        override = replacement;
        LOGGER.info("MTS ground-operation replacement {}.",
                replacement == null ? "disabled; stock physics retained" : "registered");
    }

    /**
     * Returns true when MTS should execute its original ground operations.
     * A replacement suppresses stock operations only after it reports full success.
     */
    public static boolean shouldRunStock(Object candidate) {
        if (!(candidate instanceof Entity)) return true;
        Entity vehicle = (Entity) candidate;
        if (vehicle.world == null || vehicle.world.isRemote) return true;

        MtsGroundOperationOverride current = override;
        if (current == null) return true;
        try {
            return !current.apply(vehicle);
        } catch (Throwable error) {
            LOGGER.error("Ground-operation replacement failed; falling back to stock MTS physics.",
                    error);
            return true;
        }
    }

    static boolean hasOverride() {
        return override != null;
    }
}
