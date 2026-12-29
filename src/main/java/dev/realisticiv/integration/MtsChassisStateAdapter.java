package dev.realisticiv.integration;

import dev.realisticiv.physics.VehicleState;

/**
 * Converts only verified MTS chassis kinematics into the SI solver state.
 *
 * MTS local +Z is the forward axis and +X is the side axis. The adapter does
 * not infer engine torque, brake force, tire grip, suspension travel, vehicle
 * position, or mass units. Those remain the responsibility of separately
 * calibrated inputs. All values are validated before the target is mutated.
 */
public final class MtsChassisStateAdapter {
    private MtsChassisStateAdapter() { }

    /**
     * Applies world position, world velocity and horizontal heading to an
     * existing solver state. The caller supplies yaw rate from a separately
     * validated angular-velocity source. Physical parameters and control inputs
     * already configured on {@code target} are deliberately preserved.
     *
     * @return true only when the complete kinematic sample was accepted
     */
    public static boolean apply(MtsVehicleKinematicsReader.Snapshot snapshot,
                                MtsChassisVelocityAdapter.Velocity velocity,
                                double worldX, double worldZ,
                                double yawRateRadiansPerSecond,
                                VehicleState target) {
        if (snapshot == null || velocity == null || !velocity.valid || target == null
                || !finite(worldX) || !finite(worldZ)
                || !finite(yawRateRadiansPerSecond)
                || !finite(snapshot.headingX) || !finite(snapshot.headingZ)) {
            return false;
        }

        // A near-vertical forward vector has no stable horizontal yaw.
        double headingScale = Math.max(Math.abs(snapshot.headingX),
                Math.abs(snapshot.headingZ));
        if (!finite(headingScale) || headingScale <= 1.0E-12) return false;
        double horizontalX = snapshot.headingX / headingScale;
        double horizontalZ = snapshot.headingZ / headingScale;
        double yaw = Math.atan2(horizontalX, horizontalZ);
        double vx = velocity.worldXMetresPerSecond;
        double vz = velocity.worldZMetresPerSecond;
        if (!finite(yaw) || !finite(vx) || !finite(vz)) return false;

        // Commit only after every input and derived value has passed validation.
        target.x = worldX;
        target.z = worldZ;
        target.vx = vx;
        target.vz = vz;
        target.yaw = yaw;
        target.yawRate = yawRateRadiansPerSecond;
        return true;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
