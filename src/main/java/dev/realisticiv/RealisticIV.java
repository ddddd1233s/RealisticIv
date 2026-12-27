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
            LOGGER.info("RealisticIV 0.2.0 initialized; MTS pre-force contact hook is active.");
        } else {
            LOGGER.warn("RealisticIV initialized without the MTS coremod hook. "
                    + "Original MTS physics remains active.");
        }
    }
}
