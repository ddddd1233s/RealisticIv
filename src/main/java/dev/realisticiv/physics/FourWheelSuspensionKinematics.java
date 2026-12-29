package dev.realisticiv.physics;

/**
 * Stateful four-corner suspension geometry differentiator. Inputs are measured
 * lengths along each suspension travel axis, in FL/FR/RL/RR order; collision
 * probe depth and wheel animation coordinates are not valid substitutes.
 */
public final class FourWheelSuspensionKinematics {
    private static final int COUNT = 4;
    private final double[] previousCompressionM = new double[COUNT];
    private boolean hasHistory;
    private long previousTick = Long.MIN_VALUE;

    public static final class Result {
        private final long tick;
        private final double[] rawCompressionM;
        private final double[] compressionM;
        private final double[] compressionVelocityMps;

        private Result(long tick, double[] raw, double[] compression, double[] velocity) {
            this.tick = tick;
            this.rawCompressionM = raw.clone();
            this.compressionM = compression.clone();
            this.compressionVelocityMps = velocity.clone();
        }
        public long getTick() { return tick; }
        public double getRawCompressionM(int corner) { return rawCompressionM[index(corner)]; }
        public double getCompressionM(int corner) { return compressionM[index(corner)]; }
        public double getCompressionVelocityMps(int corner) { return compressionVelocityMps[index(corner)]; }
        public double[] getCompressionM() { return compressionM.clone(); }
        public double[] getCompressionVelocityMps() { return compressionVelocityMps.clone(); }
        private static int index(int corner) {
            if (corner < 0 || corner >= COUNT) throw new IndexOutOfBoundsException("Corner must be FL/FR/RL/RR");
            return corner;
        }
    }

    /**
     * Computes all four corners atomically. First sample seeds history with zero
     * damper velocity; later samples use measured dt and are tick-monotonic.
     */
    public synchronized Result update(long tick, double[] restLengthsM,
            double[] measuredLengthsM, double[] maxCompressionM,
            double[] maxDroopM, double dtSeconds) {
        validateArray(restLengthsM, "restLengthsM", true);
        validateArray(measuredLengthsM, "measuredLengthsM", true);
        validateArray(maxCompressionM, "maxCompressionM", false);
        validateArray(maxDroopM, "maxDroopM", false);
        if (!finite(dtSeconds) || dtSeconds <= 0.0 || dtSeconds > 1.0)
            throw new IllegalArgumentException("dtSeconds must be finite and in (0, 1]");
        if (previousTick != Long.MIN_VALUE && tick <= previousTick)
            throw new IllegalArgumentException("Suspension samples must advance to a newer world tick");

        double[] raw = new double[COUNT];
        double[] compression = new double[COUNT];
        double[] velocity = new double[COUNT];
        for (int i = 0; i < COUNT; i++) {
            if (restLengthsM[i] <= 0.0 || measuredLengthsM[i] <= 0.0
                    || maxCompressionM[i] < 0.0 || maxDroopM[i] < 0.0)
                throw new IllegalArgumentException("Suspension lengths/travel have invalid signs at corner " + i);
            raw[i] = restLengthsM[i] - measuredLengthsM[i];
            compression[i] = clamp(raw[i], -maxDroopM[i], maxCompressionM[i]);
            velocity[i] = hasHistory ? (compression[i] - previousCompressionM[i]) / dtSeconds : 0.0;
            if (!finite(raw[i]) || !finite(compression[i]) || !finite(velocity[i])
                    || Math.abs(velocity[i]) > 100.0)
                throw new IllegalArgumentException("Invalid suspension kinematics at corner " + i);
        }
        System.arraycopy(compression, 0, previousCompressionM, 0, COUNT);
        hasHistory = true;
        previousTick = tick;
        return new Result(tick, raw, compression, velocity);
    }

    /** Invalidates history so the next valid measurement cannot create a spike. */
    public synchronized void invalidate() {
        hasHistory = false;
        previousTick = Long.MIN_VALUE;
    }

    private static void validateArray(double[] values, String name, boolean positive) {
        if (values == null || values.length != COUNT)
            throw new IllegalArgumentException(name + " must contain exactly four FL/FR/RL/RR values");
        for (int i = 0; i < COUNT; i++) {
            if (!finite(values[i]) || (positive && values[i] <= 0.0))
                throw new IllegalArgumentException(name + " contains an invalid value at corner " + i);
        }
    }
    private static boolean finite(double value) { return !Double.isNaN(value) && !Double.isInfinite(value); }
    private static double clamp(double value, double min, double max) { return Math.max(min, Math.min(max, value)); }
}
