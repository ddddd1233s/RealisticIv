package dev.realisticiv;
import net.minecraftforge.fml.common.Mod;
import net.minecraftforge.fml.common.event.FMLInitializationEvent;
import org.apache.logging.log4j.LogManager;
import org.apache.logging.log4j.Logger;

@Mod(modid = RealisticIV.MODID, name = RealisticIV.NAME, version = RealisticIV.VERSION,
     acceptedMinecraftVersions = "[1.12.2]")
public final class RealisticIV {
    public static final String MODID = "realisticiv";
    public static final String NAME = "RealisticIV";
    public static final String VERSION = "0.1.0";
    public static final Logger LOGGER = LogManager.getLogger(MODID);

    @Mod.EventHandler
    public void init(FMLInitializationEvent event) {
        LOGGER.info("RealisticIV initialized; MTS runtime adapter is not yet enabled.");
    }
}
