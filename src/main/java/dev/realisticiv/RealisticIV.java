package dev.realisticiv;

import dev.realisticiv.core.MtsTransformerStatus;
import net.minecraftforge.fml.common.Mod;
import net.minecraftforge.fml.common.event.FMLInitializationEvent;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

@Mod(modid = RealisticIV.MODID, name = RealisticIV.NAME, version = RealisticIV.VERSION,
     acceptedMinecraftVersions = "[1.12.2]")
public final class RealisticIV {
    public static final String MODID = "realisticiv";
    public static final String NAME = "RealisticIV";
    public static final String VERSION = "0.2.0";
    public static final Logger LOGGER = LogManager.getLogger(MODID);

    @Mod.EventHandler
    public void init(FMLInitializationEvent event) {
        if (MtsTransformerStatus.isInstalled()) {
            // MTS RotationMatrix stores yaw in degrees. The replacement is
            // fail-closed: it writes only when a fully calibrated current-tick
            // four-wheel result exists; otherwise stock MTS motion is retained.
            dev.realisticiv.integration.MtsPhysicsHook.enableFourWheelGroundReplacement(
                    180.0 / Math.PI, 0.0);
            LOGGER.info("RealisticIV 0.2.0 initialized; MTS telemetry and guarded post-ground solver writeback are active.");
        } else {
            LOGGER.warn("RealisticIV initialized without the MTS coremod hook. "
                    + "Original MTS physics remains active.");
        }
    }
}
