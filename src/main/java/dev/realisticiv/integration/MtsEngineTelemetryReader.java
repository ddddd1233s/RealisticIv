package dev.realisticiv.integration;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;

/**
 * Read-only reader for the MTS 24.0.0 powered-vehicle engine/drivetrain state.
 *
 * Values are deliberately kept in their MTS-native form. In particular,
 * engineForceValue is a diagnostic accumulator and is NOT asserted to be Nm
 * or newtons. No torque is synthesized from RPM or gear ratio.
 */
public final class MtsEngineTelemetryReader {
    public static final class EngineSnapshot {
        public final double rpm;
        public final double currentGear;
        public final double gearRatio;
        public final double propellerGearboxRatio;
        public final double engineForceValueNative;
        public final int forwardGears;
        public final int reverseGears;
        public final boolean running;
        public final boolean rpmValid;
        public final boolean gearValid;
        public final boolean gearRatioValid;
        public final boolean engineForceValid;

        private EngineSnapshot(double rpm, double currentGear, double gearRatio,
                               double propellerGearboxRatio, double engineForceValueNative,
                               int forwardGears, int reverseGears, boolean running,
                               boolean rpmValid, boolean gearValid, boolean gearRatioValid,
                               boolean engineForceValid) {
            this.rpm = rpm;
            this.currentGear = currentGear;
            this.gearRatio = gearRatio;
            this.propellerGearboxRatio = propellerGearboxRatio;
            this.engineForceValueNative = engineForceValueNative;
            this.forwardGears = forwardGears;
            this.reverseGears = reverseGears;
            this.running = running;
            this.rpmValid = rpmValid;
            this.gearValid = gearValid;
            this.gearRatioValid = gearRatioValid;
            this.engineForceValid = engineForceValid;
        }
    }

    public static final class Snapshot {
        public final double throttleNative;
        public final boolean throttleValid;
        public final boolean enginesOn;
        public final boolean enginesRunning;
        public final EngineSnapshot[] engines;

        private Snapshot(double throttleNative, boolean throttleValid,
                         boolean enginesOn, boolean enginesRunning,
                         EngineSnapshot[] engines) {
            this.throttleNative = throttleNative;
            this.throttleValid = throttleValid;
            this.enginesOn = enginesOn;
            this.enginesRunning = enginesRunning;
            this.engines = engines;
        }

        public boolean hasRunningEngine() {
            for (EngineSnapshot engine : engines) {
                if (engine != null && engine.running) return true;
            }
            return false;
        }
    }

    private MtsEngineTelemetryReader() { }

    /**
     * Reads public MTS vehicle/engine fields and the ComputedVariable current
     * values verified in the 24.0.0 API. Missing optional per-engine fields are
     * represented as NaN/false validity flags; missing engine-list structure
     * means this is not a supported powered-vehicle sample and returns null.
     */
    public static Snapshot read(Object vehicle) throws ReflectiveOperationException {
        try {
            return readInternal(vehicle);
        } catch (NoSuchFieldException | IllegalArgumentException unavailable) {
            // Non-powered entities and unsupported MTS variants have no engine telemetry.
            return null;
        }
    }

    private static Snapshot readInternal(Object vehicle) throws ReflectiveOperationException {
        if (vehicle == null) return null;
        Object engineList = readField(vehicle, "engines");
        if (!(engineList instanceof Iterable<?>)) return null;

        double throttle = computedValue(readOptionalField(vehicle, "throttleVar"));
        boolean throttleValid = finite(throttle);
        boolean enginesOn = booleanValue(readOptionalField(vehicle, "enginesOn"));
        boolean enginesRunning = booleanValue(readOptionalField(vehicle, "enginesRunning"));

        List<EngineSnapshot> engines = new ArrayList<EngineSnapshot>();
        for (Object engine : (Iterable<?>) engineList) {
            if (engine == null) continue;
            double rpm = numberValue(readOptionalField(engine, "rpm"));
            double gear = computedValue(readOptionalField(engine, "currentGearVar"));
            double gearRatio = computedValue(readOptionalField(engine, "gearRatioVar"));
            double propellerRatio = numberValue(readOptionalField(engine, "propellerGearboxRatio"));
            double engineForce = numberValue(readOptionalField(engine, "engineForceValue"));
            int forwards = intValue(readOptionalField(engine, "forwardsGears"));
            int reverse = intValue(readOptionalField(engine, "reverseGears"));
            boolean running = booleanValue(readOptionalField(engine, "running"));
            engines.add(new EngineSnapshot(
                    rpm, gear, gearRatio, propellerRatio, engineForce,
                    forwards, reverse, running,
                    finite(rpm), finite(gear), finite(gearRatio), finite(engineForce)));
        }
        return new Snapshot(throttle, throttleValid, enginesOn, enginesRunning,
                engines.toArray(new EngineSnapshot[engines.size()]));
    }

    private static Object readField(Object target, String name)
            throws ReflectiveOperationException {
        Field field = findField(target.getClass(), name);
        field.setAccessible(true);
        return field.get(target);
    }

    private static Object readOptionalField(Object target, String name) {
        if (target == null) return null;
        try {
            return readField(target, name);
        } catch (ReflectiveOperationException | RuntimeException ignored) {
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

    private static double computedValue(Object variable) {
        return numberValue(readOptionalField(variable, "currentValue"));
    }

    private static double numberValue(Object value) {
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private static int intValue(Object value) {
        return value instanceof Number ? ((Number) value).intValue() : -1;
    }

    private static boolean booleanValue(Object value) {
        return value instanceof Boolean && ((Boolean) value).booleanValue();
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
