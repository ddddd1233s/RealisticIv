package dev.realisticiv.integration;

import java.lang.reflect.Field;

import dev.realisticiv.physics.VehicleWorldFrame;

/**
 * Converts MTS 24.0.0 vehicle-local wheel reference points into world space.
 *
 * Verified against the 24.0.0 bytecode:
 * - VehicleGroundDeviceBox classifies positive wheelbasePoint.z as front.
 * - It classifies positive wheelbasePoint.x as left.
 * - EntityVehicleF_Physics builds verticalVector from local (0,1,0), rotates it
 *   by orientation, and computes sideVector = verticalVector x headingVector.
 * Thus local MTS coordinates map as heading=z, side=x, up=y.
 *
 * Points are wheel reference/attachment positions, not tire-road contact patches.
 */
public final class MtsVehicleGeometryAdapter {
    public static final int FRONT_LEFT = 0;
    public static final int FRONT_RIGHT = 1;
    public static final int REAR_LEFT = 2;
    public static final int REAR_RIGHT = 3;

    public static final class WheelGeometry {
        public final int cornerIndex;
        public final boolean valid;
        public final double localX, localY, localZ;
        public final double worldX, worldY, worldZ;
        public final double forwardX, forwardY, forwardZ;
        public final double lateralX, lateralY, lateralZ;

        private WheelGeometry(int cornerIndex, boolean valid,
                double localX, double localY, double localZ,
                double worldX, double worldY, double worldZ,
                double forwardX, double forwardY, double forwardZ,
                double lateralX, double lateralY, double lateralZ) {
            this.cornerIndex = cornerIndex;
            this.valid = valid;
            this.localX = localX; this.localY = localY; this.localZ = localZ;
            this.worldX = worldX; this.worldY = worldY; this.worldZ = worldZ;
            this.forwardX = forwardX; this.forwardY = forwardY; this.forwardZ = forwardZ;
            this.lateralX = lateralX; this.lateralY = lateralY; this.lateralZ = lateralZ;
        }
    }

    public static final class Snapshot {
        public final double originX, originY, originZ;
        public final WheelGeometry[] wheels;

        private Snapshot(double originX, double originY, double originZ,
                WheelGeometry[] wheels) {
            this.originX = originX; this.originY = originY; this.originZ = originZ;
            this.wheels = wheels.clone();
        }

        public WheelGeometry getWheel(int cornerIndex) {
            return wheels[cornerIndex];
        }
    }

    private MtsVehicleGeometryAdapter() { }

    /** Reads MTS world origin and installed wheel reference points. */
    public static Snapshot read(Object vehicle, MtsVehicleKinematicsReader.Snapshot kinematics,
            double[][] localWheelbasePoints) throws ReflectiveOperationException {
        if (vehicle == null) return null;
        Object position = findField(vehicle.getClass(), "position").get(vehicle);
        if (position == null) return null;
        Class<?> type = position.getClass();
        return adapt(number(type.getField("x").get(position)),
                number(type.getField("y").get(position)),
                number(type.getField("z").get(position)),
                kinematics, localWheelbasePoints, new double[] {0, 0, 0, 0});
    }

    /**
     * Pure conversion for tests and non-reflective callers.
     * localWheelbasePoints slots are MTS [x,y,z]; steering angles are explicit
     * because the wheel-specific MTS steering sign/magnitude mapping is not
     * yet wired into this geometry-only stage.
     */
    public static Snapshot adapt(double originX, double originY, double originZ,
            MtsVehicleKinematicsReader.Snapshot kinematics,
            double[][] localWheelbasePoints, double[] steeringAnglesRadians) {
        if (!finite(originX) || !finite(originY) || !finite(originZ))
            throw new IllegalArgumentException("MTS vehicle origin must be finite");
        if (kinematics == null) throw new IllegalArgumentException("MTS kinematics are required");
        if (localWheelbasePoints == null || localWheelbasePoints.length != 4)
            throw new IllegalArgumentException("Exactly four wheel reference slots are required");
        if (steeringAnglesRadians == null || steeringAnglesRadians.length != 4)
            throw new IllegalArgumentException("Exactly four steering angles are required");

        VehicleWorldFrame frame = VehicleWorldFrame.fromHeadingAndSide(
                kinematics.headingX, kinematics.headingY, kinematics.headingZ,
                kinematics.sideX, kinematics.sideY, kinematics.sideZ);
        WheelGeometry[] wheels = new WheelGeometry[4];
        for (int i = 0; i < 4; i++) {
            double[] point = localWheelbasePoints[i];
            if (point == null || point.length != 3
                    || !finite(point[0]) || !finite(point[1]) || !finite(point[2])) {
                wheels[i] = invalid(i);
                continue;
            }
            if (!finite(steeringAnglesRadians[i]))
                throw new IllegalArgumentException("Steering angle must be finite");
            // MTS local axes: x=side, y=up, z=heading.
            VehicleWorldFrame.Vector world = frame.toWorldPoint(originX, originY, originZ,
                    point[2], point[0], point[1]);
            VehicleWorldFrame.WheelAxes axes = frame.wheelAxes(steeringAnglesRadians[i]);
            wheels[i] = new WheelGeometry(i, true,
                    point[0], point[1], point[2], world.x, world.y, world.z,
                    axes.forward.x, axes.forward.y, axes.forward.z,
                    axes.lateral.x, axes.lateral.y, axes.lateral.z);
        }
        return new Snapshot(originX, originY, originZ, wheels);
    }

    private static WheelGeometry invalid(int index) {
        return new WheelGeometry(index, false,
                Double.NaN, Double.NaN, Double.NaN,
                Double.NaN, Double.NaN, Double.NaN,
                Double.NaN, Double.NaN, Double.NaN,
                Double.NaN, Double.NaN, Double.NaN);
    }

    private static Field findField(Class<?> type, String name) throws NoSuchFieldException {
        Class<?> current = type;
        while (current != null) {
            try {
                Field field = current.getDeclaredField(name);
                field.setAccessible(true);
                return field;
            } catch (NoSuchFieldException ignored) {
                current = current.getSuperclass();
            }
        }
        throw new NoSuchFieldException(name);
    }

    private static double number(Object value) {
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
