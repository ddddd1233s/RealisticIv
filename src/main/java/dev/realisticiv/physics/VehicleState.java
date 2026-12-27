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

    public void clampInputs() {
        throttle = clamp(throttle, 0, 1);
        brake = clamp(brake, 0, 1);
        steering = clamp(steering, -1, 1);
        massKg = Math.max(1, massKg);
        yawInertia = Math.max(1, yawInertia);
        wheelRadius = Math.max(0.05, wheelRadius);
        if (surface == null) surface = Surface.ASPHALT;
    }
    static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
