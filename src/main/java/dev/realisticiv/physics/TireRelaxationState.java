package dev.realisticiv.physics;

/**
 * Stateful first-order tire relaxation model. Real tire forces do not respond
 * instantly to a newly measured slip ratio/angle: the carcass and tread need
 * finite rolling distance to build lateral and longitudinal force.
 *
 * One instance must be retained per wheel. Inputs use SI units.
 */
public final class TireRelaxationState {
    public static final class Result {
        public final double slipRatio;
        public final double slipAngleRad;
        public final double longitudinalBlend;
        public final double lateralBlend;

        private Result(double slipRatio, double slipAngleRad,
                       double longitudinalBlend, double lateralBlend) {
            this.slipRatio = slipRatio;
            this.slipAngleRad = slipAngleRad;
            this.longitudinalBlend = longitudinalBlend;
            this.lateralBlend = lateralBlend;
        }
    }

    private boolean initialized;
    private double slipRatio;
    private double slipAngleRad;

    /**
     * Advances relaxed slip state. At standstill the target is applied directly,
     * preventing stale tire force after a vehicle stops or changes direction.
     */
    public Result update(double targetSlipRatio, double targetSlipAngleRad,
                         double speedMps, double dtSeconds,
                         double longitudinalRelaxationLengthM,
                         double lateralRelaxationLengthM) {
        requireFinite(targetSlipRatio, "targetSlipRatio");
        requireFinite(targetSlipAngleRad, "targetSlipAngleRad");
        requireFinite(speedMps, "speedMps");
        requireFinite(dtSeconds, "dtSeconds");
        requireFinite(longitudinalRelaxationLengthM, "longitudinalRelaxationLengthM");
        requireFinite(lateralRelaxationLengthM, "lateralRelaxationLengthM");
        if (dtSeconds <= 0.0 || longitudinalRelaxationLengthM <= 0.0
                || lateralRelaxationLengthM <= 0.0) {
            throw new IllegalArgumentException("Timestep and relaxation lengths must be positive");
        }

        if (!initialized || Math.abs(speedMps) < 0.5) {
            slipRatio = targetSlipRatio;
            slipAngleRad = targetSlipAngleRad;
            initialized = true;
            return result(1.0, 1.0);
        }

        double travel = Math.abs(speedMps) * dtSeconds;
        double longitudinalBlend = blend(travel, longitudinalRelaxationLengthM);
        double lateralBlend = blend(travel, lateralRelaxationLengthM);
        slipRatio += (targetSlipRatio - slipRatio) * longitudinalBlend;
        slipAngleRad += (targetSlipAngleRad - slipAngleRad) * lateralBlend;
        requireFinite(slipRatio, "relaxed slip ratio");
        requireFinite(slipAngleRad, "relaxed slip angle");
        return result(longitudinalBlend, lateralBlend);
    }

    public void reset() {
        initialized = false;
        slipRatio = 0.0;
        slipAngleRad = 0.0;
    }

    public boolean isInitialized() { return initialized; }
    public double getSlipRatio() { return slipRatio; }
    public double getSlipAngleRad() { return slipAngleRad; }

    private Result result(double longitudinalBlend, double lateralBlend) {
        return new Result(slipRatio, slipAngleRad, longitudinalBlend, lateralBlend);
    }

    private static double blend(double travelM, double relaxationLengthM) {
        return 1.0 - Math.exp(-travelM / relaxationLengthM);
    }

    private static void requireFinite(double value, String name) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException(name + " must be finite");
        }
    }
}
