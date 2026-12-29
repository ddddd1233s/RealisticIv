package dev.realisticiv.integration;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Set;

/**
 * Read-only adapter for the public wheel/contact state exposed by MTS 24.0.0.
 * No MTS classes are linked at compile time, keeping this mod optional at load.
 */
public final class MtsWheelContactReader {
    private static final String COLLECTION_CLASS =
            "minecrafttransportsimulator.baseclasses.VehicleGroundDeviceCollection";

    public static final class Contact {
        public final double x;
        public final double y;
        public final double z;
        public final double angularVelocity;
        public final double width;
        public final double height;
        public final double motiveFriction;
        public final double lateralFriction;

        private Contact(double x, double y, double z, double angularVelocity,
                        double width, double height, double motiveFriction,
                        double lateralFriction) {
            this.x = x;
            this.y = y;
            this.z = z;
            this.angularVelocity = angularVelocity;
            this.width = width;
            this.height = height;
            this.motiveFriction = motiveFriction;
            this.lateralFriction = lateralFriction;
        }
    }

    public static final class CornerContact {
        public final int cornerIndex;
        public final int contactCount;
        public final double x;
        public final double y;
        public final double z;
        public final double angularVelocity;
        public final double width;
        public final double height;
        public final double motiveFriction;
        public final double lateralFriction;

        CornerContact(int cornerIndex, int contactCount, double x, double y, double z,
                              double angularVelocity, double width, double height,
                              double motiveFriction, double lateralFriction) {
            this.cornerIndex = cornerIndex;
            this.contactCount = contactCount;
            this.x = x;
            this.y = y;
            this.z = z;
            this.angularVelocity = angularVelocity;
            this.width = width;
            this.height = height;
            this.motiveFriction = motiveFriction;
            this.lateralFriction = lateralFriction;
        }

        /** MTS height is wheel diameter; Minecraft world units map to meters here. */
        public double getWheelRadiusMeters() {
            return MtsWheelUnits.radiusMetersFromHeight(height);
        }

        /** MTS angularVelocity is accumulated once per 20 TPS vehicle update. */
        public double getAngularVelocityRadPerSecond() {
            return MtsWheelUnits.radiansPerSecondFromAngularVelocity(angularVelocity);
        }
    }

    private static final String[] CORNER_BOX_FIELDS = {
            "frontLeftGDB", "frontRightGDB", "rearLeftGDB", "rearRightGDB"
    };

    private MtsWheelContactReader() { }

    public static CornerContact[] emptyCorners() {
        CornerContact[] result = new CornerContact[4];
        for (int i = 0; i < result.length; i++) {
            result[i] = new CornerContact(i, 0, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        }
        return result;
    }

    /**
     * Returns four stable corner slots in FL, FR, RL, RR order. Each slot
     * averages all currently grounded devices assigned by MTS to that box.
     */
    public static CornerContact[] readCorners(Object vehicle)
            throws ReflectiveOperationException {
        CornerContact[] result = emptyCorners();
        if (vehicle == null) return result;

        Object collective = findField(vehicle.getClass(), "groundDeviceCollective").get(vehicle);
        if (collective == null || !COLLECTION_CLASS.equals(collective.getClass().getName())) {
            return result;
        }

        Object groundedObject = collective.getClass().getField("groundedGroundDevices")
                .get(collective);
        if (!(groundedObject instanceof Set<?>)) return result;
        Set<?> grounded = (Set<?>) groundedObject;

        for (int corner = 0; corner < CORNER_BOX_FIELDS.length; corner++) {
            Field boxField = findField(collective.getClass(), CORNER_BOX_FIELDS[corner]);
            Object box = boxField.get(collective);
            if (box == null) continue;
            Method getDevices = box.getClass().getMethod("getGroundDevices");
            Object devicesObject = getDevices.invoke(box);
            if (!(devicesObject instanceof Iterable<?>)) continue;

            MeanAccumulator x = new MeanAccumulator();
            MeanAccumulator y = new MeanAccumulator();
            MeanAccumulator z = new MeanAccumulator();
            MeanAccumulator omega = new MeanAccumulator();
            MeanAccumulator width = new MeanAccumulator();
            MeanAccumulator height = new MeanAccumulator();
            MeanAccumulator motive = new MeanAccumulator();
            MeanAccumulator lateral = new MeanAccumulator();
            int count = 0;
            for (Object part : (Iterable<?>) devicesObject) {
                if (part == null || !grounded.contains(part)) continue;
                Contact contact = readContact(part);
                if (contact == null) continue;
                x.add(contact.x);
                y.add(contact.y);
                z.add(contact.z);
                omega.add(contact.angularVelocity);
                width.add(contact.width);
                height.add(contact.height);
                motive.add(contact.motiveFriction);
                lateral.add(contact.lateralFriction);
                count++;
            }
            result[corner] = new CornerContact(corner, count,
                    x.value(), y.value(), z.value(), omega.value(),
                    width.value(), height.value(), motive.value(), lateral.value());
        }
        return result;
    }

    /**
     * Reads the installed wheel reference positions for each MTS corner box.
     * Unlike readCorners(), this includes devices that are not grounded this tick,
     * so geometry remains available while a wheel is airborne.
     *
     * MTS 24.0.0 VehicleGroundDeviceBox fields define the stable FL, FR, RL, RR slots.
     */
    public static double[][] readCornerWheelbasePoints(Object vehicle)
            throws ReflectiveOperationException {
        double[][] result = new double[4][3];
        for (int i = 0; i < result.length; i++) {
            result[i][0] = Double.NaN;
            result[i][1] = Double.NaN;
            result[i][2] = Double.NaN;
        }
        if (vehicle == null) return result;
        Object collective = findField(vehicle.getClass(), "groundDeviceCollective").get(vehicle);
        if (collective == null || !COLLECTION_CLASS.equals(collective.getClass().getName())) {
            return result;
        }
        for (int corner = 0; corner < CORNER_BOX_FIELDS.length; corner++) {
            Object box = findField(collective.getClass(), CORNER_BOX_FIELDS[corner]).get(collective);
            if (box == null) continue;
            Object devices = box.getClass().getMethod("getGroundDevices").invoke(box);
            if (!(devices instanceof Iterable<?>)) continue;
            double x = 0, y = 0, z = 0;
            int count = 0;
            for (Object part : (Iterable<?>) devices) {
                if (part == null) continue;
                Object point = part.getClass().getField("wheelbasePoint").get(part);
                if (point == null) continue;
                Class<?> pointType = point.getClass();
                double px = readNumber(pointType.getField("x"), point);
                double py = readNumber(pointType.getField("y"), point);
                double pz = readNumber(pointType.getField("z"), point);
                if (!finite(px) || !finite(py) || !finite(pz)) continue;
                int nextCount = count + 1;
                x = updateMean(x, px, nextCount);
                y = updateMean(y, py, nextCount);
                z = updateMean(z, pz, nextCount);
                count = nextCount;
            }
            if (count > 0) {
                result[corner][0] = x / count;
                result[corner][1] = y / count;
                result[corner][2] = z / count;
            }
        }
        return result;
    }

    /** Running mean that independently ignores unavailable/non-finite fields. */
    static final class MeanAccumulator {
        private double mean;
        private int count;

        void add(double sample) {
            if (!finite(sample)) return;
            count++;
            mean = updateMean(mean, sample, count);
        }

        double value() {
            return count == 0 ? Double.NaN : mean;
        }
    }

    /**
     * Adds one finite sample to a running mean without forming an overflowing sum
     * or subtracting opposite-sign extreme values.
     */
    static double updateMean(double mean, double sample, int sampleCount) {
        if (sampleCount <= 0 || !finite(sample) || (sampleCount > 1 && !finite(mean))) {
            throw new IllegalArgumentException("Finite samples and a positive count are required");
        }
        if (sampleCount == 1) return sample;
        double previousWeight = (sampleCount - 1.0) / sampleCount;
        double nextMean = mean * previousWeight + sample / sampleCount;
        if (!finite(nextMean)) {
            throw new IllegalArgumentException("Running mean is not representable");
        }
        return nextMean;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    public static List<Contact> read(Object vehicle) throws ReflectiveOperationException {
        if (vehicle == null) return Collections.emptyList();

        Field collectiveField = findField(vehicle.getClass(), "groundDeviceCollective");
        Object collective = collectiveField.get(vehicle);
        if (collective == null || !COLLECTION_CLASS.equals(collective.getClass().getName())) {
            return Collections.emptyList();
        }

        Field groundedField = collective.getClass().getField("groundedGroundDevices");
        Object grounded = groundedField.get(collective);
        if (!(grounded instanceof Set<?>)) return Collections.emptyList();

        List<Contact> contacts = new ArrayList<Contact>();
        for (Object part : (Set<?>) grounded) {
            Contact contact = readContact(part);
            if (contact != null) contacts.add(contact);
        }

        Collections.sort(contacts, new Comparator<Contact>() {
            @Override
            public int compare(Contact a, Contact b) {
                int xOrder = Double.compare(a.x, b.x);
                if (xOrder != 0) return xOrder;
                return Double.compare(a.z, b.z);
            }
        });
        return Collections.unmodifiableList(contacts);
    }

    private static Contact readContact(Object part) throws ReflectiveOperationException {
        if (part == null) return null;
        Class<?> type = part.getClass();
        if (!readBoolean(type.getField("contactThisTick"), part)) return null;

        Object point = type.getField("wheelbasePoint").get(part);
        if (point == null) return null;
        Class<?> pointType = point.getClass();
        double x = readNumber(pointType.getField("x"), point);
        double y = readNumber(pointType.getField("y"), point);
        double z = readNumber(pointType.getField("z"), point);

        double omega = readNumber(type.getField("angularVelocity"), part);
        double width = invokeNumber(type.getMethod("getWidth"), part);
        double height = invokeNumber(type.getMethod("getHeight"), part);
        double motive = readComputedVariable(type.getField("motiveFrictionVar"), part);
        double lateral = readComputedVariable(type.getField("lateralFrictionVar"), part);
        return new Contact(x, y, z, omega, width, height, motive, lateral);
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

    private static boolean readBoolean(Field field, Object target)
            throws IllegalAccessException {
        return field.getBoolean(target);
    }

    private static double readNumber(Field field, Object target)
            throws IllegalAccessException {
        Object value = field.get(target);
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private static double invokeNumber(Method method, Object target)
            throws ReflectiveOperationException {
        Object value = method.invoke(target);
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private static double readComputedVariable(Field field, Object target)
            throws ReflectiveOperationException {
        Object variable = field.get(target);
        if (variable == null) return Double.NaN;
        Method getValue = variable.getClass().getMethod("getValue");
        Object value = getValue.invoke(variable);
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }
}
