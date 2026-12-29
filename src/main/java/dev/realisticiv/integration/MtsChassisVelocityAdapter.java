package dev.realisticiv.integration;

/**
 * Converts MTS 24.0.0 entity motion to chassis-local linear velocity.
 *
 * The MTS bytecode confirms that axialVelocity is abs(motion dot headingVector),
 * while indicatedSpeed multiplies axialVelocity by 20 and speedFactor.
 * MTS movement state is therefore expressed per vehicle tick; with the
 * Minecraft 20 TPS update this adapter reports blocks/meters per second
 * (one Minecraft block is one meter). Unlike axialVelocity, the signed
 * projection below preserves reverse motion.
 */
public final class MtsChassisVelocityAdapter {
    public static final double MTS_TICKS_PER_SECOND = 20.0;

    public static final class Velocity {
        public final boolean valid;
        public final double worldXMetresPerSecond;
        public final double worldYMetresPerSecond;
        public final double worldZMetresPerSecond;
        public final double longitudinalMetresPerSecond;
        public final double lateralMetresPerSecond;

        private Velocity(boolean valid, double worldX, double worldY, double worldZ,
                         double longitudinal, double lateral) {
            this.valid = valid;
            this.worldXMetresPerSecond = worldX;
            this.worldYMetresPerSecond = worldY;
            this.worldZMetresPerSecond = worldZ;
            this.longitudinalMetresPerSecond = longitudinal;
            this.lateralMetresPerSecond = lateral;
        }

        private static Velocity invalid() {
            return new Velocity(false, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN);
        }
    }

    private MtsChassisVelocityAdapter() { }

    public static Velocity adapt(MtsVehicleKinematicsReader.Snapshot state) {
        if (state == null || !finite(state.motionX) || !finite(state.motionY)
                || !finite(state.motionZ) || !finite(state.headingX)
                || !finite(state.headingY) || !finite(state.headingZ)
                || !finite(state.sideX) || !finite(state.sideY) || !finite(state.sideZ)) {
            return Velocity.invalid();
        }

        double headingLength = length(state.headingX, state.headingY, state.headingZ);
        double sideLength = length(state.sideX, state.sideY, state.sideZ);
        if (!finitePositive(headingLength) || !finitePositive(sideLength)) {
            return Velocity.invalid();
        }

        double headingX = state.headingX / headingLength;
        double headingY = state.headingY / headingLength;
        double headingZ = state.headingZ / headingLength;
        double sideX = state.sideX / sideLength;
        double sideY = state.sideY / sideLength;
        double sideZ = state.sideZ / sideLength;

        double scale = MTS_TICKS_PER_SECOND;
        double worldX = state.motionX * scale;
        double worldY = state.motionY * scale;
        double worldZ = state.motionZ * scale;
        double longitudinal = scaledProjection(state.motionX, state.motionY,
                state.motionZ, headingX, headingY, headingZ, scale);
        double lateral = scaledProjection(state.motionX, state.motionY,
                state.motionZ, sideX, sideY, sideZ, scale);

        if (!finite(worldX) || !finite(worldY) || !finite(worldZ)
                || !finite(longitudinal) || !finite(lateral)) {
            return Velocity.invalid();
        }
        return new Velocity(true, worldX, worldY, worldZ, longitudinal, lateral);
    }

    /**
     * Computes dot(motion, axis) * scale without overflowing intermediate
     * products when large motion components partially cancel.
     */
    private static double scaledProjection(double x, double y, double z,
                                           double axisX, double axisY, double axisZ,
                                           double scale) {
        double magnitude = Math.max(Math.abs(x), Math.max(Math.abs(y), Math.abs(z)));
        if (magnitude == 0.0) return 0.0;
        double normalizedDot = (x / magnitude) * axisX
                + (y / magnitude) * axisY + (z / magnitude) * axisZ;
        return (normalizedDot * magnitude) * scale;
    }

    private static double length(double x, double y, double z) {
        return Math.hypot(Math.hypot(x, y), z);
    }

    private static boolean finitePositive(double value) {
        return finite(value) && value > 1.0E-9;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
