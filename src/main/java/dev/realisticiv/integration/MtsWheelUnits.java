package dev.realisticiv.integration;

/**
 * Converts MTS 24.0.0 ground-device wheel values into SI kinematics.
 *
 * MTS PartGroundDevice.getHeight() returns the configured wheel height scaled
 * by the part's Y scale. In the wheel update path this value is used as the
 * diameter (circumference = PI * height), not as a radius.
 *
 * MTS angularVelocity is accumulated directly into angularPosition once per
 * vehicle update tick. For the standard Forge 1.12.2 20 TPS simulation this
 * is radians per tick; multiply by 20 to obtain radians per second.
 */
public final class MtsWheelUnits {
    public static final double MTS_TICKS_PER_SECOND = 20.0;

    private MtsWheelUnits() { }

    /** Converts MTS wheel diameter to SI radius, or NaN for invalid input. */
    public static double radiusMetersFromHeight(double mtsHeight) {
        if (!isFinite(mtsHeight) || mtsHeight <= 0.0) return Double.NaN;
        return mtsHeight * 0.5;
    }

    /** Converts MTS angular-position increment per tick to radians per second. */
    public static double radiansPerSecondFromAngularVelocity(double mtsAngularVelocity) {
        if (!isFinite(mtsAngularVelocity)) return Double.NaN;
        return mtsAngularVelocity * MTS_TICKS_PER_SECOND;
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
