package dev.realisticiv.integration;

import java.lang.reflect.Field;

/** Transactional planar writeback: SI m/s to MTS blocks per update; yaw units are calibrated explicitly. */
public final class MtsPlanarMotionWriter {
    private static final double TICKS_PER_SECOND = 20.0;
    private MtsPlanarMotionWriter() { }

    public static boolean apply(Object vehicle, double vxMps, double vzMps,
                                double yawRadians, double yawUnitsPerRadian, double yawOffset) {
        if (vehicle == null || !finite(vxMps) || !finite(vzMps) || !finite(yawRadians)
                || !finite(yawUnitsPerRadian) || yawUnitsPerRadian <= 0.0 || !finite(yawOffset)) return false;
        double mx = vxMps / TICKS_PER_SECOND, mz = vzMps / TICKS_PER_SECOND;
        double myaw = yawOffset + yawRadians * yawUnitsPerRadian;
        if (!finite(mx) || !finite(mz) || !finite(myaw)) return false;
        try {
            Object motion = findField(vehicle.getClass(), "motion").get(vehicle);
            Object rotation = findField(vehicle.getClass(), "rotation").get(vehicle);
            if (motion == null || rotation == null) return false;
            Object angles = findField(rotation.getClass(), "angles").get(rotation);
            if (angles == null) return false;
            Field fx = findField(motion.getClass(), "x"), fz = findField(motion.getClass(), "z");
            Field fyaw = findField(angles.getClass(), "y");
            double ox = read(fx, motion), oz = read(fz, motion), oyaw = read(fyaw, angles);
            if (!finite(ox) || !finite(oz) || !finite(oyaw)
                    || !supported(fx) || !supported(fz) || !supported(fyaw)) return false;
            try {
                write(fx, motion, mx); write(fz, motion, mz); write(fyaw, angles, myaw);
                return true;
            } catch (ReflectiveOperationException | RuntimeException failure) {
                try { write(fx, motion, ox); } catch (Exception ignored) { }
                try { write(fz, motion, oz); } catch (Exception ignored) { }
                try { write(fyaw, angles, oyaw); } catch (Exception ignored) { }
                return false;
            }
        } catch (ReflectiveOperationException | RuntimeException unavailable) {
            return false;
        }
    }

    private static Field findField(Class<?> type, String name) throws NoSuchFieldException {
        for (Class<?> c = type; c != null; c = c.getSuperclass()) {
            try { Field f = c.getDeclaredField(name); f.setAccessible(true); return f; }
            catch (NoSuchFieldException ignored) { }
        }
        throw new NoSuchFieldException(name);
    }
    private static double read(Field f, Object owner) throws IllegalAccessException {
        Object v = f.get(owner); return v instanceof Number ? ((Number) v).doubleValue() : Double.NaN;
    }
    private static boolean supported(Field f) {
        Class<?> t = f.getType();
        return t == double.class || t == Double.class || t == float.class || t == Float.class;
    }
    private static void write(Field f, Object owner, double value) throws IllegalAccessException {
        Class<?> t = f.getType();
        if (t == double.class || t == Double.class) f.set(owner, value);
        else if (t == float.class || t == Float.class) {
            if (Math.abs(value) > Float.MAX_VALUE) throw new IllegalArgumentException("Float overflow");
            f.set(owner, (float) value);
        } else throw new IllegalArgumentException("Unsupported numeric field");
    }
    private static boolean finite(double v) { return !Double.isNaN(v) && !Double.isInfinite(v); }
}
