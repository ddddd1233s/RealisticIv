package dev.realisticiv.physics;

/**
 * Computes tire slip from independent wheel spin and contact-patch velocity
 * expressed in the steered wheel's local frame. Inputs use SI units.
 * Contact velocity must already include chassis yaw-rate contribution.
 */
public final class TireSlipKinematics {
    public static final double LOW_SPEED_REFERENCE_MPS = 1.0;

    public static final class Result {
        public final double longitudinalSlipRatio;
        public final double slipAngleRad;
        public final double wheelCircumferentialSpeedMps;
        public final double longitudinalContactSpeedMps;
        public final double lateralContactSpeedMps;

        private Result(double slipRatio, double slipAngle, double treadSpeed,
                       double longitudinalSpeed, double lateralSpeed) {
            longitudinalSlipRatio = slipRatio;
            slipAngleRad = slipAngle;
            wheelCircumferentialSpeedMps = treadSpeed;
            longitudinalContactSpeedMps = longitudinalSpeed;
            lateralContactSpeedMps = lateralSpeed;
        }
    }

    private TireSlipKinematics() { }

    public static Result calculate(double wheelAngularVelocityRadps,
                                   double wheelRadiusM,
                                   double longitudinalContactSpeedMps,
                                   double lateralContactSpeedMps) {
        requireFinite(wheelAngularVelocityRadps, "Wheel angular velocity");
        requirePositiveFinite(wheelRadiusM, "Wheel radius");
        requireFinite(longitudinalContactSpeedMps, "Longitudinal contact speed");
        requireFinite(lateralContactSpeedMps, "Lateral contact speed");

        double treadSpeed = wheelAngularVelocityRadps * wheelRadiusM;
        requireFinite(treadSpeed, "Wheel circumferential speed");
        double denominator = Math.max(LOW_SPEED_REFERENCE_MPS,
                Math.max(Math.abs(treadSpeed), Math.abs(longitudinalContactSpeedMps)));
        // Divide before subtracting: two finite, opposite-sign extreme speeds
        // can overflow in (treadSpeed - contactSpeed), although the ratio is <= 2.
        double slipRatio = treadSpeed / denominator
                - longitudinalContactSpeedMps / denominator;
        double slipAngle = Math.atan2(lateralContactSpeedMps,
                Math.max(LOW_SPEED_REFERENCE_MPS, Math.abs(longitudinalContactSpeedMps)));
        requireFinite(slipRatio, "Longitudinal slip ratio");
        requireFinite(slipAngle, "Slip angle");
        return new Result(slipRatio, slipAngle, treadSpeed,
                longitudinalContactSpeedMps, lateralContactSpeedMps);
    }

    private static void requireFinite(double value, String name) {
        if (Double.isNaN(value) || Double.isInfinite(value))
            throw new IllegalArgumentException(name + " must be finite");
    }

    private static void requirePositiveFinite(double value, String name) {
        requireFinite(value, name);
        if (value <= 0.0) throw new IllegalArgumentException(name + " must be positive");
    }
}
