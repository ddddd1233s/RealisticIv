package dev.realisticiv.physics;

/**
 * Independent physical wheel-rotation state in SI units.
 *
 * <p>Do not initialize this from MTS PartGroundDevice.angularVelocity:
 * MTS 24.0.0 derives that field from chassis ground speed for animation.
 * Seed once from a validated no-slip contact condition, then integrate torque.</p>
 */
public final class WheelSpinState {
    private double angularVelocityRadps;

    public WheelSpinState() {
        this(0.0);
    }

    public WheelSpinState(double initialAngularVelocityRadps) {
        setAngularVelocityRadps(initialAngularVelocityRadps);
    }

    public double getAngularVelocityRadps() {
        return angularVelocityRadps;
    }

    public void setAngularVelocityRadps(double value) {
        requireFinite(value, "Wheel angular velocity");
        angularVelocityRadps = value;
    }

    /** One-time no-slip seed. Reapplying every tick would erase wheelspin/lockup. */
    public void seedRolling(double longitudinalSpeedMps, double wheelRadiusM) {
        requireFinite(longitudinalSpeedMps, "Longitudinal speed");
        requirePositiveFinite(wheelRadiusM, "Wheel radius");
        double candidate = longitudinalSpeedMps / wheelRadiusM;
        requireFinite(candidate, "Seeded wheel angular velocity");
        angularVelocityRadps = candidate;
    }

    /**
     * Integrates drive, road-reaction and brake torques for one fixed step.
     * Brake torque is a non-negative magnitude and cannot reverse a wheel by itself.
     *
     * @return angular acceleration in rad/s^2
     */
    public double step(double driveTorqueNm, double brakeTorqueNm,
                       double roadReactionTorqueNm, double inertiaKgM2,
                       double dtSeconds) {
        requireFinite(driveTorqueNm, "Drive torque");
        requireFinite(brakeTorqueNm, "Brake torque");
        requireFinite(roadReactionTorqueNm, "Road reaction torque");
        requirePositiveFinite(inertiaKgM2, "Wheel inertia");
        requirePositiveFinite(dtSeconds, "Timestep");
        if (brakeTorqueNm < 0.0) {
            throw new IllegalArgumentException("Brake torque magnitude cannot be negative");
        }

        double nonBrakeTorque = driveTorqueNm + roadReactionTorqueNm;
        requireFinite(nonBrakeTorque, "Combined non-brake torque");
        double direction = Math.abs(angularVelocityRadps) > 1.0e-8
                ? Math.signum(angularVelocityRadps) : Math.signum(nonBrakeTorque);
        double appliedBrake = -direction * brakeTorqueNm;
        double netTorque = nonBrakeTorque + appliedBrake;
        requireFinite(netTorque, "Net wheel torque");
        double acceleration = netTorque / inertiaKgM2;
        requireFinite(acceleration, "Wheel angular acceleration");
        double angularVelocityDelta = acceleration * dtSeconds;
        requireFinite(angularVelocityDelta, "Wheel angular velocity change");
        double next = angularVelocityRadps + angularVelocityDelta;
        requireFinite(next, "Next wheel angular velocity");

        // Prevent numerical/physical sign reversal when braking capacity is
        // sufficient to cancel all non-brake torque during this step.
        if (brakeTorqueNm > 0.0 && Math.abs(nonBrakeTorque) <= brakeTorqueNm) {
            if (Math.abs(angularVelocityRadps) <= 1.0e-8
                    || Math.signum(next) != Math.signum(angularVelocityRadps)) {
                next = 0.0;
            }
        }

        // Commit only after every intermediate and final value is validated.
        angularVelocityRadps = next;
        return acceleration;
    }

    private static void requireFinite(double value, String name) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            throw new IllegalArgumentException(name + " must be finite");
        }
    }

    private static void requirePositiveFinite(double value, String name) {
        requireFinite(value, name);
        if (value <= 0.0) throw new IllegalArgumentException(name + " must be positive");
    }
}
