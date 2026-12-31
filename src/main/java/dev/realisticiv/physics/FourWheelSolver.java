package dev.realisticiv.physics;

/**
 * Four-corner suspension and tire-force solver.
 *
 * Inputs are supplied by the game adapter (wheel raycasts/contact patch data).
 * Coordinates: x forward, y left, z up; all values use SI units.
 * This class deliberately has no dependency on MTS internals.
 */
public final class FourWheelSolver {
    private static final double G = 9.80665;
    private static final double EPSILON = 1.0e-6;

    private FourWheelSolver() { }

    public static final class WheelConfig {
        public double springRateNpm = 35000.0;
        public double damperRateNspm = 4200.0;
        /** Rebound damping is independently tunable; defaults below compression damping. */
        public double reboundDamperRateNspm = 3000.0;
        /** Optional progressive spring term, N/m^2. */
        public double springProgressionNpm2 = 0.0;
        /** Measured/calibrated static ride compression used to remove spring preload from base wheel load. */
        public double staticRideCompressionM = 0.0;
        /** Anti-roll bar wheel-rate contribution for this axle, N/m. */
        public double antiRollBarRateNpm = 0.0;
        /** Bump stop begins before the hard compression limit. */
        public double bumpStopStartM = 0.24;
        public double bumpStopRateNpm = 120000.0;
        public double bumpStopProgressionNpm2 = 0.0;
        public double maxCompressionM = 0.30;
        public double maxDroopM = 0.12;
        public double longitudinalStiffnessN = 90000.0;
        public double corneringStiffnessN = 65000.0;
        /** Reference normal load for calibrated tire load sensitivity, N. */
        public double tireReferenceLoadN = 2500.0;
        /** Zero disables load sensitivity; calibrated range is 0..0.5. */
        public double tireLoadSensitivityExponent = 0.0;
        public double wheelRadiusM = 0.34;
        public double wheelInertiaKgM2 = 1.2;
        public double xM;
        public double yM;
        public double steerAngleRad;
        public double driveTorqueNm;
        public double brakeTorqueNm;
    }

    public static final class WheelInput {
        /** Suspension compression: positive when the wheel moves upward into the body. */
        public double compressionM;
        /** Positive compression velocity increases spring/damper load. */
        public double compressionVelocityMps;
        /** Dimensionless longitudinal slip ratio. */
        public double slipRatio;
        public double wheelAngularVelocityRadps;
        /** Accumulated physical wheel rotation, radians. */
        public double wheelAngularPositionRad;
        /** Tire slip angle in radians. */
        public double slipAngleRad;
        public double surfaceGrip = 1.0;
        public boolean inContact = true;
        /** Provenance flags; defaults are false so neutral adapter placeholders cannot authorize live writeback. */
        public boolean hasMeasuredSuspensionState;
        public boolean hasMeasuredSlipState;
        public boolean hasCalibratedSurfaceGrip;
        public boolean hasIndependentWheelSpinState;

        /**
         * Applies per-wheel transient tire relaxation before the force solver.
         * Keep one TireRelaxationState per wheel and call once per physics tick.
         */
        public void applyRelaxedTireSlip(TireRelaxationState state,
                double targetSlipRatio, double targetSlipAngleRad,
                double speedMps, double dtSeconds,
                double longitudinalRelaxationLengthM,
                double lateralRelaxationLengthM) {
            if (state == null) {
                throw new IllegalArgumentException("A persistent per-wheel tire state is required");
            }
            TireRelaxationState.Result relaxed = state.update(targetSlipRatio,
                    targetSlipAngleRad, speedMps, dtSeconds,
                    longitudinalRelaxationLengthM, lateralRelaxationLengthM);
            slipRatio = relaxed.slipRatio;
            slipAngleRad = relaxed.slipAngleRad;
        }

        /** Copies measured SI suspension travel into the solver input. */
        public void applySuspensionKinematics(SuspensionKinematics.Result suspension) {
            if (suspension == null || !suspension.valid
                    || !Double.isFinite(suspension.compressionM)
                    || !Double.isFinite(suspension.compressionVelocityMps)) {
                throw new IllegalArgumentException("A valid measured suspension result is required");
            }
            compressionM = suspension.compressionM;
            compressionVelocityMps = suspension.compressionVelocityMps;
        }
    }

    public static final class WheelResult {
        public double normalLoadN;
        public double longitudinalForceN;
        public double lateralForceN;
        public double suspensionForceN;
        public double springForceN;
        public double dampingForceN;
        public double bumpStopForceN;
        /** Signed anti-roll-bar contribution to this wheel's vertical support. */
        public double antiRollForceN;
        public double wheelAngularAccelerationRadps2;
        /** Wheel angular speed after this solver timestep. */
        public double wheelAngularVelocityRadps;
        /** Signed wheel rotation accumulated during this timestep. */
        public double wheelAngularDisplacementRad;
    }

    public static final class AxleResult {
        public final WheelResult[] wheels = new WheelResult[4];
        public double forceXNewtons;
        public double forceYNewtons;
        public double yawMomentNm;
        /** Body-axis moments from vertical suspension reactions; x=roll, y=pitch. */
        public double rollMomentNm;
        public double pitchMomentNm;
        public double totalNormalLoadN;
        public AxleResult() {
            for (int i = 0; i < wheels.length; i++) wheels[i] = new WheelResult();
        }
    }

    /**
     * Solves four independent contact patches and combines their forces/moments.
     * Non-finite telemetry/configuration is neutralized as before. Finite inputs
     * whose derived physical values overflow double precision are rejected,
     * rather than returning a partially valid or non-finite result.
     */
    public static AxleResult solve(WheelConfig[] configs, WheelInput[] inputs,
                                   double sprungMassKg, double dtSeconds) {
        return solveInternal(configs, inputs, sprungMassKg, dtSeconds, null);
    }

    /** Explicit SI chassis acceleration and calibrated CG load-transfer path. */
    public static AxleResult solve(WheelConfig[] configs, WheelInput[] inputs,
                                   double sprungMassKg, double dtSeconds,
                                   WheelLoadTransfer.Input loadTransfer) {
        return solveInternal(configs, inputs, sprungMassKg, dtSeconds, loadTransfer);
    }

    private static AxleResult solveInternal(WheelConfig[] configs, WheelInput[] inputs,
                                   double sprungMassKg, double dtSeconds,
                                   WheelLoadTransfer.Input loadTransfer) {
        if (configs == null || inputs == null || configs.length != 4 || inputs.length != 4)
            throw new IllegalArgumentException("Exactly four wheel configs and inputs are required");
        if (!(dtSeconds > 0.0) || !finite(dtSeconds)
                || !(sprungMassKg > 0.0) || !finite(sprungMassKg))
            throw new IllegalArgumentException("Mass and timestep must be finite and positive");

        double[] baseLoads = loadTransfer == null
                ? new double[] { sprungMassKg * G / 4.0, sprungMassKg * G / 4.0,
                                 sprungMassKg * G / 4.0, sprungMassKg * G / 4.0 }
                : WheelLoadTransfer.calculate(configs, sprungMassKg, loadTransfer);
        boolean[] contactMask = new boolean[4];
        for (int i = 0; i < 4; i++) {
            if (inputs[i] == null) {
                throw new IllegalArgumentException("Wheel configs and inputs cannot contain null entries");
            }
            contactMask[i] = inputs[i].inContact;
        }
        // Airborne corners cannot carry road reaction. Redistribute their support
        // over the remaining contact patches; with zero contacts the result is zero.
        baseLoads = WheelLoadTransfer.redistributeToContacts(baseLoads, contactMask);
        AxleResult total = new AxleResult();
        double[] antiRollForces = calculateAntiRollForces(configs, inputs);
        for (int i = 0; i < 4; i++) {
            WheelConfig c = configs[i];
            WheelInput in = inputs[i];
            WheelResult out = total.wheels[i];
            if (c == null || in == null) {
                throw new IllegalArgumentException("Wheel configs and inputs cannot contain null entries");
            }

            double fx = 0.0;
            double fy = 0.0;
            if (in.inContact) {
                double compression = clamp(finiteOrZero(in.compressionM),
                        -Math.max(0.0, finiteOrZero(c.maxDroopM)),
                         Math.max(0.0, finiteOrZero(c.maxCompressionM)));
                SuspensionForceModel.Result suspension = SuspensionForceModel.calculate(
                        compression, finiteOrZero(in.compressionVelocityMps),
                        Math.max(0.0, finiteOrZero(c.springRateNpm)),
                        Math.max(0.0, finiteOrZero(c.springProgressionNpm2)),
                        Math.max(0.0, finiteOrZero(c.damperRateNspm)),
                        Math.max(0.0, finiteOrZero(c.reboundDamperRateNspm)),
                        finiteOrZero(c.bumpStopStartM),
                        Math.max(0.0, finiteOrZero(c.bumpStopRateNpm)),
                        Math.max(0.0, finiteOrZero(c.bumpStopProgressionNpm2)));
                out.springForceN = suspension.springForceN;
                out.dampingForceN = suspension.dampingForceN;
                out.bumpStopForceN = suspension.bumpStopForceN;
                out.suspensionForceN = suspension.totalForceN;
                out.antiRollForceN = antiRollForces[i];

                // Base wheel load already contains the static m*g support.
                // Subtract the calibrated spring force at static ride height so
                // measured sag does not count the same vehicle weight twice.
                double rideCompression = clamp(finiteOrZero(c.staticRideCompressionM),
                        0.0, Math.max(0.0, finiteOrZero(c.maxCompressionM)));
                SuspensionForceModel.Result ride = SuspensionForceModel.calculate(
                        rideCompression, 0.0,
                        Math.max(0.0, finiteOrZero(c.springRateNpm)),
                        Math.max(0.0, finiteOrZero(c.springProgressionNpm2)),
                        0.0, 0.0, finiteOrZero(c.bumpStopStartM),
                        Math.max(0.0, finiteOrZero(c.bumpStopRateNpm)),
                        Math.max(0.0, finiteOrZero(c.bumpStopProgressionNpm2)));
                double dynamicVerticalForce = checked(out.suspensionForceN - ride.totalForceN
                        + out.antiRollForceN,
                        "dynamic suspension force");
                double staticLoad = checked(baseLoads[i], "static wheel load");
                out.normalLoadN = Math.max(0.0, checked(staticLoad + dynamicVerticalForce,
                        "wheel normal load"));
                total.totalNormalLoadN = checked(total.totalNormalLoadN + out.normalLoadN,
                        "total normal load");
                total.rollMomentNm = checked(total.rollMomentNm
                        + finiteOrZero(c.yM) * dynamicVerticalForce, "suspension roll moment");
                total.pitchMomentNm = checked(total.pitchMomentNm
                        - finiteOrZero(c.xM) * dynamicVerticalForce, "suspension pitch moment");

                TireForceModel.Result tire = TireForceModel.calculate(
                        Math.max(0.0, finiteOrZero(c.longitudinalStiffnessN)),
                        finiteOrZero(in.slipRatio),
                        Math.max(0.0, finiteOrZero(c.corneringStiffnessN)),
                        finiteOrZero(in.slipAngleRad),
                        Math.max(0.0, finiteOrZero(in.surfaceGrip)), out.normalLoadN,
                        Math.max(1.0, finiteOrZero(c.tireReferenceLoadN)),
                        clamp(finiteOrZero(c.tireLoadSensitivityExponent), 0.0, 0.5));
                fx = tire.longitudinalForceN;
                fy = tire.lateralForceN;

                double steerAngle = finiteOrZero(c.steerAngleRad);
                double cs = Math.cos(steerAngle);
                double sn = Math.sin(steerAngle);
                double bodyFx = checked(fx * cs - fy * sn, "chassis longitudinal force");
                double bodyFy = checked(fx * sn + fy * cs, "chassis lateral force");
                out.longitudinalForceN = bodyFx;
                out.lateralForceN = bodyFy;

                total.forceXNewtons = checked(total.forceXNewtons + bodyFx, "total longitudinal force");
                total.forceYNewtons = checked(total.forceYNewtons + bodyFy, "total lateral force");
                double yawContribution = checked(finiteOrZero(c.xM) * bodyFy
                        - finiteOrZero(c.yM) * bodyFx, "wheel yaw moment");
                total.yawMomentNm = checked(total.yawMomentNm + yawContribution, "total yaw moment");
            }

            // Wheel spin is integrated for every corner, including airborne wheels.
            // Only a contacting tire contributes road-reaction torque.
            double wheelRadius = Math.max(0.05, finiteOrZero(c.wheelRadiusM));
            double tireTorque = checked(in.inContact ? -fx * wheelRadius : 0.0,
                    "tire reaction torque");
            double wheelSpeed = finiteOrZero(in.wheelAngularVelocityRadps);
            double driveTorque = finiteOrZero(c.driveTorqueNm);
            double rotationSign = Math.abs(wheelSpeed) > 0.05
                    ? Math.signum(wheelSpeed) : Math.signum(checked(driveTorque + tireTorque,
                    "rotation direction torque"));
            double brakeTorque = checked(-rotationSign
                    * Math.max(0.0, finiteOrZero(c.brakeTorqueNm)), "brake torque");
            double wheelInertia = Math.max(0.05, finiteOrZero(c.wheelInertiaKgM2));
            out.wheelAngularAccelerationRadps2 = checked(
                    checked(driveTorque + tireTorque + brakeTorque, "net wheel torque")
                            / wheelInertia, "wheel angular acceleration");
            double nextWheelSpeed = checked(wheelSpeed
                    + checked(out.wheelAngularAccelerationRadps2 * dtSeconds,
                    "wheel angular-velocity delta"), "wheel angular velocity");
            out.wheelAngularVelocityRadps = nextWheelSpeed;
            out.wheelAngularDisplacementRad = checked(
                    checked(wheelSpeed * 0.5 + nextWheelSpeed * 0.5,
                    "mean wheel angular velocity") * dtSeconds,
                    "wheel angular displacement");
        }
        return total;
    }

    /**
     * Couples left/right suspension travel through front and rear anti-roll bars.
     * Each axle's forces are equal and opposite, so the bar redistributes wheel
     * support without creating artificial net vertical force.
     */
    private static double[] calculateAntiRollForces(WheelConfig[] configs, WheelInput[] inputs) {
        double[] force = new double[4];
        for (int left = 0; left <= 2; left += 2) {
            int right = left + 1;
            if (configs[left] == null || configs[right] == null
                    || inputs[left] == null || inputs[right] == null
                    || !inputs[left].inContact || !inputs[right].inContact) continue;
            double rateLeft = Math.max(0.0, finiteOrZero(configs[left].antiRollBarRateNpm));
            double rateRight = Math.max(0.0, finiteOrZero(configs[right].antiRollBarRateNpm));
            double rate = 0.5 * rateLeft + 0.5 * rateRight;
            double leftTravel = finiteOrZero(inputs[left].compressionM);
            double rightTravel = finiteOrZero(inputs[right].compressionM);
            double transfer = checked(rate * (leftTravel - rightTravel), "anti-roll force");
            force[left] = transfer;
            force[right] = -transfer;
        }
        return force;
    }

    private static double checked(double value, String quantity) {
        if (!finite(value)) {
            throw new IllegalArgumentException("Unrepresentable " + quantity);
        }
        return value;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    private static double finiteOrZero(double value) {
        return finite(value) ? value : 0.0;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
