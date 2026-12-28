package dev.realisticiv.integration;

/**
 * Diagnostic-only comparison of MTS's kinematically animated wheel speed and
 * chassis-center speed. This is NOT a tire-slip measurement.
 *
 * Exact MTS 24.0.0 bytecode shows PartGroundDevice.update() assigns
 * angularVelocity from getDesiredAngularVelocity() for grounded wheels. For
 * ordinary wheels that method derives angularVelocity from vehicle groundVelocity
 * and goingInReverse (groundVelocity / (PI * wheel diameter)); it is therefore
 * downstream of chassis motion, not an independent wheel-rotation sensor.
 *
 * The result only checks consistency of MTS's wheel animation speed against
 * chassis speed. It compares magnitudes, has no per-wheel yaw-rate correction,
 * and must never be used as longitudinal tire slip or as tire-force input.
 */
public final class MtsWheelSpeedMismatchTelemetry {
    public static final double MIN_REFERENCE_SPEED_MPS = 0.5;

    public final boolean chassisVelocityValid;
    public final double chassisLongitudinalSpeedMps;
    public final double[] wheelTreadSpeedMps;
    public final double[] absoluteSpeedMismatchMps;
    public final double[] absoluteLongitudinalSpeedMismatchRatio;
    public final boolean[] valid;

    private MtsWheelSpeedMismatchTelemetry(boolean chassisValid, double chassisSpeed,
            double[] tread, double[] mismatch, double[] ratio, boolean[] valid) {
        this.chassisVelocityValid = chassisValid;
        this.chassisLongitudinalSpeedMps = chassisSpeed;
        this.wheelTreadSpeedMps = tread.clone();
        this.absoluteSpeedMismatchMps = mismatch.clone();
        this.absoluteLongitudinalSpeedMismatchRatio = ratio.clone();
        this.valid = valid.clone();
    }

    public static MtsWheelSpeedMismatchTelemetry calculate(
            MtsWheelSolverInputAdapter.AdaptedWheels wheels,
            MtsChassisVelocityAdapter.Velocity chassis) {
        if (wheels == null || wheels.wheelCircumferentialSpeedMps == null
                || wheels.wheelCircumferentialSpeedMps.length != 4) {
            throw new IllegalArgumentException("Four wheel speed slots are required");
        }
        double chassisSpeed = chassis == null ? Double.NaN
                : chassis.longitudinalMetresPerSecond;
        boolean chassisValid = chassis != null && chassis.valid && finite(chassisSpeed);
        double[] tread = wheels.wheelCircumferentialSpeedMps.clone();
        double[] mismatch = new double[4];
        double[] ratio = new double[4];
        boolean[] valid = new boolean[4];
        for (int i = 0; i < 4; i++) {
            double wheelSpeed = tread[i];
            valid[i] = chassisValid && wheels.inputs != null && wheels.inputs.length == 4
                    && wheels.inputs[i] != null && wheels.inputs[i].inContact
                    && finite(wheelSpeed);
            if (valid[i]) {
                mismatch[i] = Math.abs(Math.abs(wheelSpeed) - Math.abs(chassisSpeed));
                double reference = Math.max(MIN_REFERENCE_SPEED_MPS,
                        Math.max(Math.abs(wheelSpeed), Math.abs(chassisSpeed)));
                ratio[i] = mismatch[i] / reference;
            } else {
                mismatch[i] = Double.NaN;
                ratio[i] = Double.NaN;
            }
        }
        return new MtsWheelSpeedMismatchTelemetry(chassisValid, chassisSpeed,
                tread, mismatch, ratio, valid);
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
