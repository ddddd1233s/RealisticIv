package dev.realisticiv.physics;
/** SI units: kg, metres, seconds, radians. */
public final class VehicleState {
    public double massKg = 1200.0, yawInertia = 1800.0;
    public double x, z, vx, vz, yaw, yawRate;
    public double throttle, brake, steering;
    public double engineTorqueNm = 280.0, gearRatio = 3.2, finalDrive = 3.7;
    public double wheelRadius = 0.34, dragCoefficient = 0.32, frontalArea = 2.2;
    public double rollingResistance = 0.015, maxSteerRadians = 0.55, wheelBase = 2.65;
    public double maxBrakeForceN = 11000.0;
    public Surface surface = Surface.ASPHALT;

    /**
     * Sanitizes externally supplied state before a physics step. Non-finite
     * dynamic values are reset to rest; invalid physical parameters fall back
     * to conservative defaults instead of allowing NaN to poison integration.
     */
    public void clampInputs() {
        x = finiteOrDefault(x, 0.0);
        z = finiteOrDefault(z, 0.0);
        vx = finiteOrDefault(vx, 0.0);
        vz = finiteOrDefault(vz, 0.0);
        yaw = finiteOrDefault(yaw, 0.0);
        yawRate = finiteOrDefault(yawRate, 0.0);

        throttle = clamp(finiteOrDefault(throttle, 0.0), 0.0, 1.0);
        brake = clamp(finiteOrDefault(brake, 0.0), 0.0, 1.0);
        steering = clamp(finiteOrDefault(steering, 0.0), -1.0, 1.0);

        massKg = Math.max(1.0, finiteOrDefault(massKg, 1200.0));
        yawInertia = Math.max(1.0, finiteOrDefault(yawInertia, 1800.0));
        engineTorqueNm = Math.max(0.0, finiteOrDefault(engineTorqueNm, 280.0));
        gearRatio = finiteOrDefault(gearRatio, 3.2);
        finalDrive = Math.max(0.0, finiteOrDefault(finalDrive, 3.7));
        wheelRadius = Math.max(0.05, finiteOrDefault(wheelRadius, 0.34));
        dragCoefficient = Math.max(0.0, finiteOrDefault(dragCoefficient, 0.32));
        frontalArea = Math.max(0.0, finiteOrDefault(frontalArea, 2.2));
        rollingResistance = Math.max(0.0, finiteOrDefault(rollingResistance, 0.015));
        maxSteerRadians = Math.max(0.0, finiteOrDefault(maxSteerRadians, 0.55));
        wheelBase = Math.max(0.1, finiteOrDefault(wheelBase, 2.65));
        maxBrakeForceN = Math.max(0.0, finiteOrDefault(maxBrakeForceN, 11000.0));
        if (surface == null) surface = Surface.ASPHALT;
    }

    private static double finiteOrDefault(double value, double fallback) {
        return Double.isNaN(value) || Double.isInfinite(value) ? fallback : value;
    }

    static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
