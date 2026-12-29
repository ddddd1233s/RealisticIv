package dev.realisticiv.integration;

import java.lang.reflect.Field;

/**
 * Read-only snapshot of MTS chassis state at a vehicle-update boundary.
 * Values retain MTS-native units and axis labels; no SI or yaw/pitch/roll
 * interpretation is imposed without runtime/bytecode verification.
 */
public final class MtsVehicleKinematicsReader {
    public static final class Snapshot {
        public final double reportedMass;
        public final double currentMass;
        public final double axialVelocity;
        public final double groundVelocity;
        public final double headingX, headingY, headingZ;
        public final double sideX, sideY, sideZ;
        public final double rotationAngleX, rotationAngleY, rotationAngleZ;
        public final double orientationAngleX, orientationAngleY, orientationAngleZ;
        public final double motionX, motionY, motionZ;

        Snapshot(double reportedMass, double currentMass,
                         double axialVelocity, double groundVelocity,
                         double headingX, double headingY, double headingZ,
                         double sideX, double sideY, double sideZ,
                         double rotationAngleX, double rotationAngleY, double rotationAngleZ,
                         double orientationAngleX, double orientationAngleY,
                         double orientationAngleZ,
                         double motionX, double motionY, double motionZ) {
            this.reportedMass = reportedMass;
            this.currentMass = currentMass;
            this.axialVelocity = axialVelocity;
            this.groundVelocity = groundVelocity;
            this.headingX = headingX; this.headingY = headingY; this.headingZ = headingZ;
            this.sideX = sideX; this.sideY = sideY; this.sideZ = sideZ;
            this.rotationAngleX = rotationAngleX;
            this.rotationAngleY = rotationAngleY;
            this.rotationAngleZ = rotationAngleZ;
            this.orientationAngleX = orientationAngleX;
            this.orientationAngleY = orientationAngleY;
            this.orientationAngleZ = orientationAngleZ;
            this.motionX = motionX; this.motionY = motionY; this.motionZ = motionZ;
        }
    }

    private MtsVehicleKinematicsReader() { }

    public static Snapshot read(Object vehicle) throws ReflectiveOperationException {
        if (vehicle == null) return null;
        double mass = number(vehicle.getClass().getMethod("getMass").invoke(vehicle));
        Object heading = field(vehicle.getClass(), "headingVector").get(vehicle);
        Object side = field(vehicle.getClass(), "sideVector").get(vehicle);
        Object rotation = field(vehicle.getClass(), "rotation").get(vehicle);
        Object orientation = field(vehicle.getClass(), "orientation").get(vehicle);
        Object motion = field(vehicle.getClass(), "motion").get(vehicle);
        Object rotationAngles = nestedField(rotation, "angles");
        Object orientationAngles = nestedField(orientation, "angles");

        return new Snapshot(mass,
                number(field(vehicle.getClass(), "currentMass").get(vehicle)),
                number(field(vehicle.getClass(), "axialVelocity").get(vehicle)),
                number(field(vehicle.getClass(), "groundVelocity").get(vehicle)),
                coordinate(heading, "x"), coordinate(heading, "y"), coordinate(heading, "z"),
                coordinate(side, "x"), coordinate(side, "y"), coordinate(side, "z"),
                coordinate(rotationAngles, "x"), coordinate(rotationAngles, "y"),
                coordinate(rotationAngles, "z"), coordinate(orientationAngles, "x"),
                coordinate(orientationAngles, "y"), coordinate(orientationAngles, "z"),
                coordinate(motion, "x"), coordinate(motion, "y"), coordinate(motion, "z"));
    }

    private static Object nestedField(Object owner, String name)
            throws ReflectiveOperationException {
        return owner == null ? null : field(owner.getClass(), name).get(owner);
    }

    private static double coordinate(Object point, String axis)
            throws ReflectiveOperationException {
        return point == null ? Double.NaN : number(field(point.getClass(), axis).get(point));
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
