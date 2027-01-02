package dev.realisticiv.integration;

import java.lang.reflect.Field;

/**
 * Reads the live MTS vehicle axleRatioVar in SI drivetrain calculations.
 * MTS 24/25 expose axleRatioVar as a ComputedVariable whose currentValue is
 * the evaluated pack value. Missing or invalid values are reported as NaN.
 */
public final class MtsFinalDriveRatioReader {
    private MtsFinalDriveRatioReader() { }

    public static double read(Object vehicle) {
        if (vehicle == null) return Double.NaN;
        try {
            Field variableField = findField(vehicle.getClass(), "axleRatioVar");
            variableField.setAccessible(true);
            Object variable = variableField.get(vehicle);
            if (variable == null) return Double.NaN;
            Field valueField = findField(variable.getClass(), "currentValue");
            valueField.setAccessible(true);
            Object value = valueField.get(variable);
            if (!(value instanceof Number)) return Double.NaN;
            double ratio = ((Number) value).doubleValue();
            return finite(ratio) && ratio > 0.0 ? ratio : Double.NaN;
        } catch (ReflectiveOperationException | RuntimeException unavailable) {
            return Double.NaN;
        }
    }

    private static Field findField(Class<?> type, String name) throws NoSuchFieldException {
        Class<?> current = type;
        while (current != null) {
            try {
                return current.getDeclaredField(name);
            } catch (NoSuchFieldException ignored) {
                current = current.getSuperclass();
            }
        }
        throw new NoSuchFieldException(name);
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
