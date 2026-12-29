package dev.realisticiv.integration;

import java.lang.reflect.Field;

/**
 * Reads MTS force accumulators after getForcesAndMotions() has returned.
 * All values are raw MTS-native quantities, not asserted SI units.
 */
public final class MtsForceOutputReader {
    public static final class Snapshot {
        public final double thrustX, thrustY, thrustZ;
        public final double torqueX, torqueY, torqueZ;
        public final double thrustForceValue;
        public final double totalForceX, totalForceY, totalForceZ;
        public final double totalTorqueX, totalTorqueY, totalTorqueZ;
        public final double motionX, motionY, motionZ;

        private Snapshot(double thrustX, double thrustY, double thrustZ,
                         double torqueX, double torqueY, double torqueZ,
                         double thrustForceValue,
                         double totalForceX, double totalForceY, double totalForceZ,
                         double totalTorqueX, double totalTorqueY, double totalTorqueZ,
                         double motionX, double motionY, double motionZ) {
            this.thrustX = thrustX; this.thrustY = thrustY; this.thrustZ = thrustZ;
            this.torqueX = torqueX; this.torqueY = torqueY; this.torqueZ = torqueZ;
            this.thrustForceValue = thrustForceValue;
            this.totalForceX = totalForceX; this.totalForceY = totalForceY;
            this.totalForceZ = totalForceZ;
            this.totalTorqueX = totalTorqueX; this.totalTorqueY = totalTorqueY;
            this.totalTorqueZ = totalTorqueZ;
            this.motionX = motionX; this.motionY = motionY; this.motionZ = motionZ;
        }

        public double getThrustMagnitude() {
            return vectorMagnitude(thrustX, thrustY, thrustZ);
        }

        public double getTorqueMagnitude() {
            return vectorMagnitude(torqueX, torqueY, torqueZ);
        }
    }

    private MtsForceOutputReader() { }

    /** Scaled Euclidean norm; avoids intermediate square overflow/underflow. */
    static double vectorMagnitude(double x, double y, double z) {
        return Math.hypot(Math.hypot(x, y), z);
    }

    public static Snapshot read(Object vehicle) throws ReflectiveOperationException {
        if (vehicle == null) return null;
        Object thrust = field(vehicle.getClass(), "thrustForce").get(vehicle);
        Object torque = field(vehicle.getClass(), "thrustTorque").get(vehicle);
        Object totalForce = field(vehicle.getClass(), "totalForce").get(vehicle);
        Object totalTorque = field(vehicle.getClass(), "totalTorque").get(vehicle);
        Object motion = field(vehicle.getClass(), "motion").get(vehicle);
        double scalar = number(field(vehicle.getClass(), "thrustForceValue").get(vehicle));
        return new Snapshot(
                axis(thrust, "x"), axis(thrust, "y"), axis(thrust, "z"),
                axis(torque, "x"), axis(torque, "y"), axis(torque, "z"), scalar,
                axis(totalForce, "x"), axis(totalForce, "y"), axis(totalForce, "z"),
                axis(totalTorque, "x"), axis(totalTorque, "y"), axis(totalTorque, "z"),
                axis(motion, "x"), axis(motion, "y"), axis(motion, "z"));
    }

    private static double axis(Object vector, String axis) throws ReflectiveOperationException {
        if (vector == null) return Double.NaN;
        return number(field(vector.getClass(), axis).get(vector));
    }

    private static double number(Object value) {
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private static Field field(Class<?> type, String name) throws NoSuchFieldException {
        Class<?> current = type;
        while (current != null) {
            try {
                Field result = current.getDeclaredField(name);
                result.setAccessible(true);
                return result;
            } catch (NoSuchFieldException ignored) {
                current = current.getSuperclass();
            }
        }
        throw new NoSuchFieldException(name);
    }
}
