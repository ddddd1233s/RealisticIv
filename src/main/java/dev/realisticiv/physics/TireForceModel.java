package dev.realisticiv.physics;

/**
 * Progressive combined-slip tire model. The low-slip response is stiffness-led;
 * force approaches the calibrated friction limit smoothly instead of hitting a
 * hard linear-force cliff. All forces and stiffnesses are SI units.
 */
public final class TireForceModel {
    private static final double EPSILON = 1.0e-9;
    private TireForceModel() { }

    public static final class Result {
        public final double longitudinalForceN;
        public final double lateralForceN;
        public final double frictionLimitN;
        public final double combinedForceN;
        private Result(double longitudinal, double lateral, double limit) {
            longitudinalForceN = longitudinal;
            lateralForceN = lateral;
            frictionLimitN = limit;
            combinedForceN = Math.hypot(longitudinal, lateral);
        }
    }

    /**
     * Uses a smooth tanh brush approximation per axis, then projects the combined
     * force onto the friction circle. Positive slip ratio drives forward force;
     * positive slip angle produces restoring lateral force.
     */
    public static Result calculate(double longitudinalStiffnessN, double slipRatio,
            double corneringStiffnessN, double slipAngleRad,
            double surfaceGrip, double normalLoadN) {
        return calculate(longitudinalStiffnessN, slipRatio, corneringStiffnessN,
                slipAngleRad, surfaceGrip, normalLoadN, 1.0, 0.0);
    }

    /**
     * Load-sensitive tire variant. The effective friction coefficient falls as
     * vertical load rises above the calibrated reference load. Exponent zero
     * preserves the classic constant-mu model.
     */
    public static Result calculate(double longitudinalStiffnessN, double slipRatio,
            double corneringStiffnessN, double slipAngleRad,
            double surfaceGrip, double normalLoadN,
            double referenceLoadN, double loadSensitivityExponent) {
        requireFinite(longitudinalStiffnessN, "longitudinalStiffnessN");
        requireFinite(slipRatio, "slipRatio");
        requireFinite(corneringStiffnessN, "corneringStiffnessN");
        requireFinite(slipAngleRad, "slipAngleRad");
        requireFinite(surfaceGrip, "surfaceGrip");
        requireFinite(normalLoadN, "normalLoadN");
        requireFinite(referenceLoadN, "referenceLoadN");
        requireFinite(loadSensitivityExponent, "loadSensitivityExponent");
        if (longitudinalStiffnessN < 0.0 || corneringStiffnessN < 0.0
                || surfaceGrip < 0.0 || normalLoadN < 0.0
                || referenceLoadN <= 0.0 || loadSensitivityExponent < 0.0
                || loadSensitivityExponent > 0.5)
            throw new IllegalArgumentException("Invalid tire stiffness, grip or load-sensitivity calibration");

        double loadFactor = loadSensitivityExponent == 0.0 || normalLoadN <= EPSILON
                ? 1.0 : clamp(Math.pow(referenceLoadN / normalLoadN,
                        loadSensitivityExponent), 0.65, 1.15);
        double limit = checked(surfaceGrip * normalLoadN * loadFactor, "friction limit");
        if (limit <= EPSILON || (!Double.isFinite(slipRatio) || !Double.isFinite(slipAngleRad)))
            return new Result(0.0, 0.0, limit);

        double rawLateralSlip = Math.tan(clamp(slipAngleRad, -1.35, 1.35));
        double fx = smoothSaturate(longitudinalStiffnessN * slipRatio, limit);
        double fy = -smoothSaturate(corneringStiffnessN * rawLateralSlip, limit);
        double magnitude = checked(Math.hypot(fx, fy), "combined tire-force magnitude");
        if (magnitude > limit && magnitude > EPSILON) {
            double scale = limit / magnitude;
            fx = checked(fx * scale, "combined-slip longitudinal force");
            fy = checked(fy * scale, "combined-slip lateral force");
        }
        return new Result(fx, fy, limit);
    }

    private static double smoothSaturate(double linearForce, double limit) {
        double normalized = linearForce / limit;
        if (!Double.isFinite(normalized)) {
            return Math.copySign(limit, linearForce);
        }
        // tanh is linear around zero and asymptotically approaches +/-1.
        return checked(limit * Math.tanh(normalized), "progressive tire force");
    }

    private static void requireFinite(double value, String name) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(name + " must be finite");
    }
    private static double checked(double value, String name) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException("Unrepresentable " + name);
        return value;
    }
    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
