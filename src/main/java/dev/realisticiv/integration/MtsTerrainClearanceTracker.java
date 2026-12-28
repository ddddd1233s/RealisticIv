package dev.realisticiv.integration;

/**
 * Tracks the time derivative of the geometric probe-to-terrain clearance.
 *
 * This is diagnostic telemetry only. A lower ground-box probe is not a moving
 * wheel-side suspension endpoint, so this rate must never be treated as damper
 * velocity or fed into the suspension force solver.
 */
public final class MtsTerrainClearanceTracker {
    private static final double MAX_SAMPLE_GAP_SECONDS = 0.5;
    private static final double MIN_SAMPLE_GAP_SECONDS = 1.0e-6;

    private final double[] previousDistance = {
            Double.NaN, Double.NaN, Double.NaN, Double.NaN
    };
    private final double[] previousTime = {
            Double.NaN, Double.NaN, Double.NaN, Double.NaN
    };
    private final double[] previousNormalDistance = {
            Double.NaN, Double.NaN, Double.NaN, Double.NaN
    };
    private final double[] previousNormalTime = {
            Double.NaN, Double.NaN, Double.NaN, Double.NaN
    };

    public static final class Corner {
        public final int cornerIndex;
        public final boolean valid;
        public final boolean rateValid;
        public final double distanceM;
        public final double rateMps;
        public final double sampleDtSeconds;
        /** Signed distance projected onto the block-face normal; independent of vertical clearance. */
        public final boolean normalDistanceValid;
        public final double normalDistanceM;
        public final boolean normalRateValid;
        public final double normalRateMps;
        public final double normalSampleDtSeconds;

        private Corner(int index, boolean valid, boolean rateValid,
                double distanceM, double rateMps, double sampleDtSeconds,
                boolean normalDistanceValid, double normalDistanceM,
                boolean normalRateValid, double normalRateMps, double normalSampleDtSeconds) {
            this.cornerIndex = index;
            this.valid = valid;
            this.rateValid = rateValid;
            this.distanceM = distanceM;
            this.rateMps = rateMps;
            this.sampleDtSeconds = sampleDtSeconds;
            this.normalDistanceValid = normalDistanceValid;
            this.normalDistanceM = normalDistanceM;
            this.normalRateValid = normalRateValid;
            this.normalRateMps = normalRateMps;
            this.normalSampleDtSeconds = normalSampleDtSeconds;
        }
    }

    public static final class Snapshot {
        public final double timestampSeconds;
        public final Corner[] corners;

        private Snapshot(double timestampSeconds, Corner[] corners) {
            this.timestampSeconds = timestampSeconds;
            this.corners = corners.clone();
        }

        public Corner getCorner(int index) {
            return corners[index];
        }
    }

    /**
     * Updates all four corner histories. Invalid contacts break their history.
     * Non-monotonic or long time gaps seed a new sample without a rate.
     */
    public Snapshot update(MtsTerrainContactAdapter.Snapshot terrain,
            double timestampSeconds) {
        if (!finite(timestampSeconds)) {
            throw new IllegalArgumentException("Timestamp must be finite");
        }
        Corner[] result = new Corner[4];
        for (int i = 0; i < result.length; i++) {
            MtsTerrainContactAdapter.Contact contact =
                    terrain == null ? null : terrain.getContact(i);
            double distance = contact == null || !contact.valid
                    ? Double.NaN : contact.probeToTerrainVerticalDistanceM;
            if (!finite(distance)) {
                previousDistance[i] = Double.NaN;
                previousTime[i] = Double.NaN;
                previousNormalDistance[i] = Double.NaN;
                previousNormalTime[i] = Double.NaN;
                result[i] = invalid(i);
                continue;
            }

            double dt = timestampSeconds - previousTime[i];
            boolean rateValid = finite(previousDistance[i])
                    && finite(previousTime[i])
                    && dt >= MIN_SAMPLE_GAP_SECONDS
                    && dt <= MAX_SAMPLE_GAP_SECONDS;
            double rate = rateValid
                    ? (distance - previousDistance[i]) / dt : Double.NaN;
            previousDistance[i] = distance;
            previousTime[i] = timestampSeconds;

            double normalDistance = contact.normalDistanceValid
                    ? contact.probeToTerrainNormalDistanceM : Double.NaN;
            boolean normalValid = finite(normalDistance);
            double normalDt = timestampSeconds - previousNormalTime[i];
            boolean normalRateValid = normalValid
                    && finite(previousNormalDistance[i])
                    && finite(previousNormalTime[i])
                    && normalDt >= MIN_SAMPLE_GAP_SECONDS
                    && normalDt <= MAX_SAMPLE_GAP_SECONDS;
            double normalRate = normalRateValid
                    ? (normalDistance - previousNormalDistance[i]) / normalDt : Double.NaN;
            result[i] = new Corner(i, true, rateValid, distance, rate,
                    rateValid ? dt : Double.NaN, normalValid, normalDistance,
                    normalRateValid, normalRate, normalRateValid ? normalDt : Double.NaN);
            if (normalValid) {
                previousNormalDistance[i] = normalDistance;
                previousNormalTime[i] = timestampSeconds;
            } else {
                previousNormalDistance[i] = Double.NaN;
                previousNormalTime[i] = Double.NaN;
            }
        }
        return new Snapshot(timestampSeconds, result);
    }

    public void reset() {
        for (int i = 0; i < 4; i++) {
            previousDistance[i] = Double.NaN;
            previousTime[i] = Double.NaN;
            previousNormalDistance[i] = Double.NaN;
            previousNormalTime[i] = Double.NaN;
        }
    }

    private static Corner invalid(int index) {
        return new Corner(index, false, false,
                Double.NaN, Double.NaN, Double.NaN,
                false, Double.NaN, false, Double.NaN, Double.NaN);
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
