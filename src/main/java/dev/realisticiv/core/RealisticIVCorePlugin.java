package dev.realisticiv.core;

import java.util.Map;

import net.minecraftforge.fml.relauncher.IFMLLoadingPlugin;

/** Forge 1.12.2 coremod entry point for the MTS vehicle update hook. */
@IFMLLoadingPlugin.Name("RealisticIVCore")
@IFMLLoadingPlugin.MCVersion("1.12.2")
@IFMLLoadingPlugin.TransformerExclusions({"dev.realisticiv.core"})
public final class RealisticIVCorePlugin implements IFMLLoadingPlugin {
    @Override
    public String[] getASMTransformerClass() {
        return new String[] { RealisticIVTransformer.class.getName() };
    }

    @Override
    public String getModContainerClass() {
        return null;
    }

    @Override
    public String getSetupClass() {
        return null;
    }

    @Override
    public void injectData(Map<String, Object> data) {
        // No launch-time configuration is required.
    }

    @Override
    public String getAccessTransformerClass() {
        return null;
    }
}
