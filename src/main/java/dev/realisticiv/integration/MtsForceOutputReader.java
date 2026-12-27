package dev.realisticiv.integration;

import java.lang.reflect.Field;

/**
 * Reads the engine/propeller force accumulator after MTS has completed
 * getForcesAndMotions(). Values remain raw MTS-native quantities.
 */
public final class MtsForceOutputReader {
    public static final class Snapshot {
        public final double thrustX;
        public final double thrustY;
        public final double thrustZ;
        public final double torqueX;
        public final double torqueY;
        public final double torqueZ;
        public final double thrustForceValue;

        private Snapshot(double thrustX, double thrustY, double thrustZ,
                         double torqueX, double torqueY, double torqueZ,
                         double thrustForceValue) {
            this.thrustX = thrustX;
            this.thrustY = thrustY;
            this.thrustZ = thrustZ;
            this.torqueX = torqueX;
            this.torqueY = torqueY;
            this.torqueZ = torqueZ;
            this.thrustForceValue = thrustForceValue;
        }

        public double getThrustMagnitude() {
            return Math.sqrt(thrustX * thrustX + thrustY * thrustY + thrustZ * thrustZ);
        }

        public double getTorqueMagnitude() {
            return Math.sqrt(torqueX * torqueX + torqueY * torqueY + torqueZ * torqueZ);
        }
    }

    private MtsForceOutputReader() { }

    public static Snapshot read(Object vehicle) throws ReflectiveOperationException {
        if (vehicle == null) return null;
        Object thrust = field(vehicle.getClass(), "thrustForce").get(vehicle);
        Object torque = field(vehicle.getClass(), "thrustTorque").get(vehicle);
        double scalar = number(field(vehicle.getClass(), "thrustForceValue").get(vehicle));
        return new Snapshot(axis(thrust, "x"), axis(thrust, "y"), axis(thrust, "z"),
                axis(torque, "x"), axis(torque, "y"), axis(torque, "z"), scalar);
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
