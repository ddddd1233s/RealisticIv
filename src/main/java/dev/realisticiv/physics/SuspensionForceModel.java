package dev.realisticiv.physics;

/**
 * Stateless nonlinear coil-spring, asymmetric damper and bump-stop model.
 * Positive compression velocity means the suspension is being compressed.
 * Returned force is the upward road-support contribution in newtons.
 */
public final class SuspensionForceModel {
    public static final class Result {
        public final double springForceN;
        public final double dampingForceN;
        public final double bumpStopForceN;
        public final double totalForceN;

        private Result(double spring, double damping, double bump, double total) {
            springForceN = spring;
            dampingForceN = damping;
            bumpStopForceN = bump;
            totalForceN = total;
        }
    }

    private SuspensionForceModel() { }

    public static Result calculate(double compressionM, double compressionVelocityMps,
                                   double springRateNpm, double springProgressionNpm2,
                                   double compressionDamperNspm, double reboundDamperNspm,
                                   double bumpStopStartM, double bumpStopRateNpm,
                                   double bumpStopProgressionNpm2) {
        double[] values = { compressionM, compressionVelocityMps, springRateNpm,
                springProgressionNpm2, compressionDamperNspm, reboundDamperNspm,
                bumpStopStartM, bumpStopRateNpm, bumpStopProgressionNpm2 };
        for (double value : values) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("Suspension parameters must be finite");
            }
        }
        if (springRateNpm < 0 || springProgressionNpm2 < 0
                || compressionDamperNspm < 0 || reboundDamperNspm < 0
                || bumpStopRateNpm < 0 || bumpStopProgressionNpm2 < 0) {
            throw new IllegalArgumentException("Suspension rates cannot be negative");
        }

        double jounce = Math.max(0.0, compressionM);
        double spring = springRateNpm * jounce
                + springProgressionNpm2 * jounce * jounce;
        double velocity = compressionVelocityMps;
        double dampingRate = velocity >= 0.0 ? compressionDamperNspm : reboundDamperNspm;
        double damping = dampingRate * velocity;

        double bumpTravel = Math.max(0.0, jounce - Math.max(0.0, bumpStopStartM));
        double bump = bumpStopRateNpm * bumpTravel
                + bumpStopProgressionNpm2 * bumpTravel * bumpTravel;
        spring = checked(spring, "spring force");
        damping = checked(damping, "damper force");
        bump = checked(bump, "bump-stop force");
        double total = checked(Math.max(0.0, spring + damping + bump), "suspension force");
        return new Result(spring, damping, bump, total);
    }

    private static double checked(double value, String quantity) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException("Unrepresentable " + quantity);
        }
        return value;
    }
}
