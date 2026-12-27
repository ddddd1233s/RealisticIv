package dev.realisticiv;

import dev.realisticiv.integration.MtsRuntimeBridge;
import net.minecraftforge.common.MinecraftForge;
import net.minecraftforge.fml.common.Mod;
import net.minecraftforge.fml.common.event.FMLInitializationEvent;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

@Mod(modid = RealisticIV.MODID, name = RealisticIV.NAME, version = RealisticIV.VERSION,
     acceptedMinecraftVersions = "[1.12.2]")
public final class RealisticIV {
    public static final String MODID = "realisticiv";
    public static final String NAME = "RealisticIV";
    public static final String VERSION = "0.1.1";
    public static final Logger LOGGER = LogManager.getLogger(MODID);

    @Mod.EventHandler
    public void init(FMLInitializationEvent event) {
        MinecraftForge.EVENT_BUS.register(new MtsRuntimeBridge());
        LOGGER.info("RealisticIV initialized; MTS 24.0.0 server-side runtime bridge registered.");
    }
}
