package dev.realisticiv.integration;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

/**
 * Read-only snapshot of MTS vehicle chassis state at the pre-force boundary.
 * Values intentionally retain MTS-native units until each field's scale and
 * update cadence are proven from the target 24.0.0 bytecode.
 */
public final class MtsVehicleKinematicsReader {
    public static final class Snapshot {
        public final double reportedMass;
        public final double currentMass;
        public final double axialVelocity;
        public final double groundVelocity;
        public final double headingX;
        public final double headingY;
        public final double headingZ;
        public final double angleX;
        public final double angleY;
        public final double angleZ;

        private Snapshot(double reportedMass, double currentMass,
                         double axialVelocity, double groundVelocity,
                         double headingX, double headingY, double headingZ,
                         double angleX, double angleY, double angleZ) {
            this.reportedMass = reportedMass;
            this.currentMass = currentMass;
            this.axialVelocity = axialVelocity;
            this.groundVelocity = groundVelocity;
            this.headingX = headingX;
            this.headingY = headingY;
            this.headingZ = headingZ;
            this.angleX = angleX;
            this.angleY = angleY;
            this.angleZ = angleZ;
        }
    }

    private MtsVehicleKinematicsReader() { }

    public static Snapshot read(Object vehicle) throws ReflectiveOperationException {
        if (vehicle == null) return null;
        Method getMass = vehicle.getClass().getMethod("getMass");
        double mass = number(getMass.invoke(vehicle));

        Object heading = field(vehicle.getClass(), "headingVector").get(vehicle);
        Object rotation = field(vehicle.getClass(), "rotation").get(vehicle);
        Object angles = field(rotation.getClass(), "angles").get(rotation);

        return new Snapshot(mass,
                number(field(vehicle.getClass(), "currentMass").get(vehicle)),
                number(field(vehicle.getClass(), "axialVelocity").get(vehicle)),
                number(field(vehicle.getClass(), "groundVelocity").get(vehicle)),
                coordinate(heading, "x"), coordinate(heading, "y"),
                coordinate(heading, "z"), coordinate(angles, "x"),
                coordinate(angles, "y"), coordinate(angles, "z"));
    }

    private static double coordinate(Object point, String axis)
            throws ReflectiveOperationException {
        return number(field(point.getClass(), axis).get(point));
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
