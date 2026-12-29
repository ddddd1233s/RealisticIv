package dev.realisticiv.integration;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.IdentityHashMap;

/**
 * Maps MTS PartEngine.drivenWheels references onto the four stable ground-device
 * corner groups (FL, FR, RL, RR). It reports topology only; it does not infer
 * torque, axle ratio, or a force conversion.
 */
public final class MtsDrivetrainLayoutReader {
    private static final String[] CORNER_BOX_FIELDS = {
            "frontLeftGDB", "frontRightGDB", "rearLeftGDB", "rearRightGDB"
    };

    public static final class EngineLayout {
        public final boolean[] drivenCorners;
        public final int mappedDrivenWheelCount;
        public final int unmappedDrivenWheelCount;

        private EngineLayout(boolean[] drivenCorners, int mapped, int unmapped) {
            this.drivenCorners = drivenCorners.clone();
            this.mappedDrivenWheelCount = mapped;
            this.unmappedDrivenWheelCount = unmapped;
        }

        public boolean mappingComplete() {
            return unmappedDrivenWheelCount == 0;
        }
    }

    public static final class Snapshot {
        public final EngineLayout[] engines;
        public final boolean[] drivenCorners;
        public final int[] enginesPerCorner;
        public final int unmappedDrivenWheelCount;

        private Snapshot(EngineLayout[] engines) {
            this.engines = engines.clone();
            this.drivenCorners = new boolean[4];
            this.enginesPerCorner = new int[4];
            int unmapped = 0;
            for (EngineLayout engine : engines) {
                unmapped += engine.unmappedDrivenWheelCount;
                for (int corner = 0; corner < 4; corner++) {
                    if (engine.drivenCorners[corner]) {
                        drivenCorners[corner] = true;
                        enginesPerCorner[corner]++;
                    }
                }
            }
            this.unmappedDrivenWheelCount = unmapped;
        }

        public boolean mappingComplete() { return unmappedDrivenWheelCount == 0; }
        public boolean isFrontWheelDrive() { return drivenCorners[0] || drivenCorners[1]; }
        public boolean isRearWheelDrive() { return drivenCorners[2] || drivenCorners[3]; }
        public boolean isAllWheelDrive() { return isFrontWheelDrive() && isRearWheelDrive(); }
    }

    private MtsDrivetrainLayoutReader() { }

    /** Reads actual wheel references; unsupported or incomplete MTS structures return null. */
    public static Snapshot read(Object vehicle) {
        try {
            return readInternal(vehicle);
        } catch (ReflectiveOperationException | RuntimeException unavailable) {
            return null;
        }
    }

    private static Snapshot readInternal(Object vehicle) throws ReflectiveOperationException {
        if (vehicle == null) return null;
        Object enginesObject = readField(vehicle, "engines");
        if (!(enginesObject instanceof Iterable<?>)) return null;

        Object collective = readField(vehicle, "groundDeviceCollective");
        if (collective == null) return null;

        IdentityHashMap<Object, Integer> wheelToCorner =
                new IdentityHashMap<Object, Integer>();
        for (int corner = 0; corner < CORNER_BOX_FIELDS.length; corner++) {
            Object box = readField(collective, CORNER_BOX_FIELDS[corner]);
            if (box == null) return null;
            Object devices = invokeNoArgs(box, "getGroundDevices");
            if (!(devices instanceof Iterable<?>)) return null;
            for (Object wheel : (Iterable<?>) devices) {
                if (wheel == null) continue;
                Integer previous = wheelToCorner.put(wheel, Integer.valueOf(corner));
                if (previous != null && previous.intValue() != corner) return null;
            }
        }

        java.util.ArrayList<EngineLayout> layouts =
                new java.util.ArrayList<EngineLayout>();
        for (Object engine : (Iterable<?>) enginesObject) {
            if (engine == null) continue;
            Object drivenObject = readField(engine, "drivenWheels");
            if (!(drivenObject instanceof Iterable<?>)) return null;
            boolean[] drivenCorners = new boolean[4];
            int mapped = 0;
            int unmapped = 0;
            IdentityHashMap<Object, Boolean> seen = new IdentityHashMap<Object, Boolean>();
            for (Object wheel : (Iterable<?>) drivenObject) {
                if (wheel == null || seen.put(wheel, Boolean.TRUE) != null) continue;
                Integer corner = wheelToCorner.get(wheel);
                if (corner == null) {
                    unmapped++;
                } else {
                    drivenCorners[corner.intValue()] = true;
                    mapped++;
                }
            }
            layouts.add(new EngineLayout(drivenCorners, mapped, unmapped));
        }
        return new Snapshot(layouts.toArray(new EngineLayout[layouts.size()]));
    }

    private static Object invokeNoArgs(Object target, String methodName)
            throws ReflectiveOperationException {
        Method method = target.getClass().getMethod(methodName);
        method.setAccessible(true);
        return method.invoke(target);
    }

    private static Object readField(Object target, String name)
            throws ReflectiveOperationException {
        Field field = findField(target.getClass(), name);
        field.setAccessible(true);
        return field.get(target);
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
}
