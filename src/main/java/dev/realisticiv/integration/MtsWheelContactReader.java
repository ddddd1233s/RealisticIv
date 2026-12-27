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

    private MtsWheelContactReader() { }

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
            if (part == null) continue;
            Class<?> type = part.getClass();
            boolean inContact = readBoolean(type.getField("contactThisTick"), part);
            if (!inContact) continue;

            Object point = type.getField("wheelbasePoint").get(part);
            if (point == null) continue;
            Class<?> pointType = point.getClass();
            double x = readNumber(pointType.getField("x"), point);
            double y = readNumber(pointType.getField("y"), point);
            double z = readNumber(pointType.getField("z"), point);

            double omega = readNumber(type.getField("angularVelocity"), part);
            double width = invokeNumber(type.getMethod("getWidth"), part);
            double height = invokeNumber(type.getMethod("getHeight"), part);
            double motive = readComputedVariable(type.getField("motiveFrictionVar"), part);
            double lateral = readComputedVariable(type.getField("lateralFrictionVar"), part);
            contacts.add(new Contact(x, y, z, omega, width, height, motive, lateral));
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
