package dev.realisticiv.core;

/** Shared status flag between the launch-time transformer and the Forge mod. */
public final class MtsTransformerStatus {
    private static volatile boolean installed;

    private MtsTransformerStatus() { }

    public static void markInstalled() {
        installed = true;
    }

    public static boolean isInstalled() {
        return installed;
    }
}
