package dev.realisticiv.integration;

import net.minecraft.entity.Entity;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

/**
 * Fail-safe dispatcher for post-stock MTS ground-operation writeback.
 * Stock braking/skid/steering always runs first; writeback is attempted only when
 * the calibrated four-wheel solver reports a complete current-tick result.
 */
public final class MtsGroundOperationDispatcher {
    private static final Logger LOGGER = LogManager.getLogger("realisticiv/ground-override");
    private static volatile MtsGroundOperationOverride override;

    private MtsGroundOperationDispatcher() { }

    /** Registers a complete post-stock replacement. Passing null restores stock-only behavior. */
    public static void register(MtsGroundOperationOverride replacement) {
        override = replacement;
        LOGGER.info("MTS post-ground solver writeback {}.",
                replacement == null ? "disabled; stock physics retained" : "registered");
    }

    /**
     * The transformer deliberately observes MTS ground operations after the
     * original call. Never suppress the stock call here: doing so would bypass
     * MTS braking, skid, steering and version-specific safety behavior.
     */
    public static boolean shouldRunStock(Object candidate) {
        return true;
    }

    /**
     * Applies the registered solver result after MTS has completed its own
     * ground operations. A failed or unready solver leaves the stock result intact.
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
        } catch (Exception error) {
            LOGGER.error("Post-ground solver writeback failed; stock MTS movement is retained.", error);
            return false;
        }
    }

    static boolean hasOverride() {
        return override != null;
    }
}
