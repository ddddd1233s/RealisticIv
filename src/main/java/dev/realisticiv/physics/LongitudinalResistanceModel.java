package dev.realisticiv.physics;

/** Longitudinal aerodynamic drag and rolling resistance in SI units. */
public final class LongitudinalResistanceModel {
    private static final double AIR_DENSITY_KG_PER_M3 = 1.225;
    private static final double GRAVITY_M_PER_S2 = 9.80665;

    private LongitudinalResistanceModel() { }

    /**
     * Returns the signed force opposing chassis forward velocity.
     * Drag is quadratic; rolling resistance is Coulomb-like while moving.
     * At rest the model returns zero rather than inventing static resistance.
     */
    public static double opposingForceNewtons(double forwardSpeedMps,
            double massKg, double dragCoefficient, double frontalAreaM2,
            double rollingResistanceCoefficient) {
        if (!finite(forwardSpeedMps) || !positive(massKg)
                || !nonNegative(dragCoefficient) || !nonNegative(frontalAreaM2)
                || !nonNegative(rollingResistanceCoefficient)) {
            throw new IllegalArgumentException("Invalid longitudinal resistance input");
        }
        if (forwardSpeedMps == 0.0) return 0.0;
        double drag = 0.5 * AIR_DENSITY_KG_PER_M3 * dragCoefficient
                * frontalAreaM2 * forwardSpeedMps * Math.abs(forwardSpeedMps);
        double rolling = rollingResistanceCoefficient * massKg
                * GRAVITY_M_PER_S2 * Math.signum(forwardSpeedMps);
        double force = drag + rolling;
        if (!finite(force)) throw new IllegalArgumentException("Non-finite longitudinal resistance");
        return force;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
    private static boolean positive(double value) { return finite(value) && value > 0.0; }
    private static boolean nonNegative(double value) { return finite(value) && value >= 0.0; }
}
