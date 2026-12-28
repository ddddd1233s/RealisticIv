package dev.realisticiv.physics;

/**
 * Converts measured suspension geometry into SI compression and damper velocity.
 *
 * The caller must provide the measured distance along the suspension travel axis
 * between fixed body-side and moving wheel-side reference points. It must not pass
 * MTS collisionDepth or a ground-box probe coordinate as this distance.
 *
 * Positive compression means the wheel has moved toward the body from its
 * configured rest length. The first valid sample seeds history and reports zero
 * compression velocity; subsequent samples use the measured timestep.
 */
public final class SuspensionKinematics {
    private double previousCompressionM = Double.NaN;

    public Result update(double restLengthM, double measuredLengthM,
                         double maxCompressionM, double maxDroopM,
                         double dtSeconds) {
        requirePositiveFinite(restLengthM, "restLengthM");
        requirePositiveFinite(measuredLengthM, "measuredLengthM");
        requireNonNegativeFinite(maxCompressionM, "maxCompressionM");
        requireNonNegativeFinite(maxDroopM, "maxDroopM");
        requirePositiveFinite(dtSeconds, "dtSeconds");

        double rawCompression = restLengthM - measuredLengthM;
        requireFinite(rawCompression, "rawCompressionM");
        double compression = clamp(rawCompression, -maxDroopM, maxCompressionM);
        double velocity = Double.isNaN(previousCompressionM)
                ? 0.0 : (compression - previousCompressionM) / dtSeconds;
        requireFinite(velocity, "compressionVelocityMps");

        // Commit history only after the complete candidate sample is valid.
        previousCompressionM = compression;
        return new Result(rawCompression, compression, velocity, true);
    }

    /**
     * Breaks the velocity history when the measurement is unavailable. The next
     * valid sample seeds history instead of producing a false velocity spike.
     */
    public void invalidate() {
        previousCompressionM = Double.NaN;
    }

    public static final class Result {
        public final double rawCompressionM;
        public final double compressionM;
        public final double compressionVelocityMps;
        public final boolean valid;

        private Result(double rawCompressionM, double compressionM,
                       double compressionVelocityMps, boolean valid) {
            this.rawCompressionM = rawCompressionM;
            this.compressionM = compressionM;
            this.compressionVelocityMps = compressionVelocityMps;
            this.valid = valid;
        }
    }

    private static void requirePositiveFinite(double value, String name) {
        if (!(value > 0.0) || Double.isNaN(value) || Double.isInfinite(value)) {
            throw new IllegalArgumentException(name + " must be finite and positive");
        }
    }

    private static void requireNonNegativeFinite(double value, String name) {
        if (value < 0.0 || Double.isNaN(value) || Double.isInfinite(value)) {
            throw new IllegalArgumentException(name + " must be finite and non-negative");
        }
    }

    private static void requireFinite(double value, String name) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            throw new IllegalArgumentException(name + " must be finite");
        }
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
