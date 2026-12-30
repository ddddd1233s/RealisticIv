package dev.realisticiv.integration;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

/**
 * Extracts pack-backed vehicle parameters exposed by MTS 25.0.0 at runtime.
 * Values retain MTS-native units: this class never labels them as SI or
 * manufactures tire/suspension constants from unrelated pack fields.
 */
public final class MtsVehicleParameterReader {
    public static final class Snapshot {
        public final double massNative;
        public final double dragCoefficientNative;
        public final double axleRatioNative;
        public final boolean massValid;
        public final boolean dragCoefficientValid;
        public final boolean axleRatioValid;
        public final boolean drivetrainLayoutKnown;
        public final boolean frontWheelDrive;
        public final boolean rearWheelDrive;
        public final boolean allWheelDrive;

        private Snapshot(double mass, double drag, double axle,
                MtsDrivetrainLayoutReader.Snapshot drivetrain) {
            this.massNative = mass;
            this.dragCoefficientNative = drag;
            this.axleRatioNative = axle;
            this.massValid = finitePositive(mass);
            this.dragCoefficientValid = finiteNonNegative(drag);
            this.axleRatioValid = finitePositive(axle);
            this.drivetrainLayoutKnown = drivetrain != null && drivetrain.mappingComplete();
            this.frontWheelDrive = drivetrainLayoutKnown && drivetrain.isFrontWheelDrive();
            this.rearWheelDrive = drivetrainLayoutKnown && drivetrain.isRearWheelDrive();
            this.allWheelDrive = drivetrainLayoutKnown && drivetrain.isAllWheelDrive();
        }

        public boolean hasPackBackedVehicleParameters() {
            return massValid && dragCoefficientValid && axleRatioValid;
        }
    }

    private MtsVehicleParameterReader() { }

    /**
     * Reads getMass(), dragCoefficientVar.currentValue and
     * axleRatioVar.currentValue. Missing optional fields remain invalid rather
     * than being replaced with guessed defaults.
     */
    public static Snapshot read(Object vehicle,
            MtsDrivetrainLayoutReader.Snapshot drivetrain) {
        if (vehicle == null) return null;
        try {
            Method getMass = findMethod(vehicle.getClass(), "getMass");
            getMass.setAccessible(true);
            double mass = number(getMass.invoke(vehicle));
            double drag = computedValue(readOptionalField(vehicle, "dragCoefficientVar"));
            double axle = computedValue(readOptionalField(vehicle, "axleRatioVar"));
            return new Snapshot(mass, drag, axle, drivetrain);
        } catch (ReflectiveOperationException | RuntimeException unsupported) {
            return null;
        }
    }

    private static double computedValue(Object variable) {
        Object value = readOptionalField(variable, "currentValue");
        return number(value);
    }

    private static Object readOptionalField(Object target, String name) {
        if (target == null) return null;
        try {
            Field field = findField(target.getClass(), name);
            field.setAccessible(true);
            return field.get(target);
        } catch (ReflectiveOperationException | RuntimeException unavailable) {
            return null;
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

    private static Method findMethod(Class<?> type, String name) throws NoSuchMethodException {
        Class<?> current = type;
        while (current != null) {
            try {
                return current.getDeclaredMethod(name);
            } catch (NoSuchMethodException ignored) {
                current = current.getSuperclass();
            }
        }
        throw new NoSuchMethodException(name);
    }

    private static double number(Object value) {
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private static boolean finitePositive(double value) {
        return Double.isFinite(value) && value > 0.0;
    }

    private static boolean finiteNonNegative(double value) {
        return Double.isFinite(value) && value >= 0.0;
    }
}
