package dev.realisticiv.integration;

import net.minecraft.entity.Entity;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

/**
 * Fail-safe dispatcher for the post-stock MTS ground-operation writeback.
 * Stock braking/skid/steering always runs first; writeback is attempted only when
 * the calibrated four-wheel solver reports a complete current-tick result.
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
        } catch (Exception error) {
            LOGGER.error("Ground-operation replacement failed; falling back to stock MTS physics.",
                    error);
            return true;
        }
    }

    /**
     * Applies the registered solver result after MTS has completed its own
     * ground operations. This is deliberately not a replacement of the MTS
     * call: braking, skid and steering remain available as a safe fallback.
     *
     * @return true only when the calibrated solver output was written
     */
    public static boolean applyAfterStock(Object candidate) {
        if (!(candidate instanceof Entity)) return false;
        Entity vehicle = (Entity) candidate;
        if (vehicle.world == null || vehicle.world.isRemote) return false;
        MtsGroundOperationOverride current = override;
        if (current == null) return false;
        try {
            return current.apply(vehicle);
        } catch (RuntimeException error) {
            LOGGER.error("Post-ground solver writeback failed; stock MTS movement is retained.", error);
            return false;
        }
    }

    static boolean hasOverride() {
        return override != null;
    }
}
