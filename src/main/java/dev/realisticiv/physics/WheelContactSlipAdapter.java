package dev.realisticiv.physics;

/**
 * Composes rigid-body contact kinematics with independent wheel spin to
 * produce tire slip. All inputs are world-space SI values except wheel spin
 * (rad/s) and radius (m). The caller must provide validated world axes.
 */
public final class WheelContactSlipAdapter {
    public static final class Result {
        public final ContactPointVelocity.Result contactVelocity;
        public final TireSlipKinematics.Result tireSlip;
        private Result(ContactPointVelocity.Result velocity, TireSlipKinematics.Result slip) {
            contactVelocity = velocity;
            tireSlip = slip;
        }
    }

    private WheelContactSlipAdapter() { }

    public static Result calculate(
            double chassisVx, double chassisVy, double chassisVz,
            double angularVx, double angularVy, double angularVz,
            double offsetX, double offsetY, double offsetZ,
            double wheelForwardX, double wheelForwardY, double wheelForwardZ,
            double wheelLateralX, double wheelLateralY, double wheelLateralZ,
            double wheelAngularVelocityRadps, double wheelRadiusM) {
        ContactPointVelocity.Result contact = ContactPointVelocity.calculate(
                chassisVx, chassisVy, chassisVz,
                angularVx, angularVy, angularVz,
                offsetX, offsetY, offsetZ,
                wheelForwardX, wheelForwardY, wheelForwardZ,
                wheelLateralX, wheelLateralY, wheelLateralZ);
        TireSlipKinematics.Result slip = TireSlipKinematics.calculate(
                wheelAngularVelocityRadps, wheelRadiusM,
                contact.longitudinalMetresPerSecond,
                contact.lateralMetresPerSecond);
        return new Result(contact, slip);
    }
}
