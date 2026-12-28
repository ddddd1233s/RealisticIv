package dev.realisticiv.integration;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

/**
 * Queries the exact MTS 24.0.0 AWrapperWorld block-ray API below eligible
 * solid ground-box probes. A hit is terrain geometry only; it is not suspension
 * travel and does not by itself establish tire load.
 */
public final class MtsTerrainContactAdapter {
    private static final String WRAPPER_CLASS =
            "minecrafttransportsimulator.mcinterface.AWrapperWorld";
    private static final double DEFAULT_START_OFFSET_M = 0.15;
    private static final double DEFAULT_RAY_LENGTH_M = 0.65;

    public static final class Contact {
        public final int cornerIndex;
        public final boolean valid;
        public final double blockX, blockY, blockZ;
        public final double hitX, hitY, hitZ;
        /** Signed world-vertical clearance from the MTS lower probe to the ray hit; not suspension travel. */
        public final double probeToTerrainVerticalDistanceM;
        /** Signed distance along the resolved block-face normal; invalid when the face normal is ambiguous. */
        public final boolean normalDistanceValid;
        public final double probeToTerrainNormalDistanceM;
        public final String sideAxis;
        public final boolean normalValid;
        public final double normalX, normalY, normalZ;
        public final boolean solid, liquid;
        public final double slipperiness;

        private Contact(int cornerIndex, boolean valid,
                double blockX, double blockY, double blockZ,
                double hitX, double hitY, double hitZ,
                double probeToTerrainVerticalDistanceM,
                boolean normalDistanceValid, double probeToTerrainNormalDistanceM,
                String sideAxis, boolean normalValid, double normalX, double normalY, double normalZ,
                boolean solid, boolean liquid, double slipperiness) {
            this.cornerIndex = cornerIndex;
            this.valid = valid;
            this.blockX = blockX; this.blockY = blockY; this.blockZ = blockZ;
            this.hitX = hitX; this.hitY = hitY; this.hitZ = hitZ;
            this.probeToTerrainVerticalDistanceM = probeToTerrainVerticalDistanceM;
            this.normalDistanceValid = normalDistanceValid;
            this.probeToTerrainNormalDistanceM = probeToTerrainNormalDistanceM;
            this.sideAxis = sideAxis;
            this.normalValid = normalValid;
            this.normalX = normalX; this.normalY = normalY; this.normalZ = normalZ;
            this.solid = solid; this.liquid = liquid;
            this.slipperiness = slipperiness;
        }
    }

    public static final class Snapshot {
        public final Contact[] contacts;

        private Snapshot(Contact[] contacts) {
            this.contacts = contacts.clone();
        }

        public Contact getContact(int cornerIndex) {
            return contacts[cornerIndex];
        }
    }

    private MtsTerrainContactAdapter() { }

    /** Finds the MTS world wrapper in the vehicle's class hierarchy without linking MTS classes at compile time. */
    public static Object findWorldWrapper(Object vehicle) throws IllegalAccessException {
        if (vehicle == null) return null;
        Class<?> current = vehicle.getClass();
        while (current != null) {
            for (Field field : current.getDeclaredFields()) {
                if (WRAPPER_CLASS.equals(field.getType().getName())) {
                    field.setAccessible(true);
                    return field.get(vehicle);
                }
            }
            current = current.getSuperclass();
        }
        return null;
    }

    public static Snapshot query(Object worldWrapper,
            MtsGroundContactGeometryAdapter.Snapshot probes)
            throws ReflectiveOperationException {
        return query(worldWrapper, probes, DEFAULT_START_OFFSET_M, DEFAULT_RAY_LENGTH_M);
    }

    /**
     * Casts a short world-down ray from just above each eligible MTS lower probe.
     * Ray offsets are explicit for tests and vehicle-specific calibration.
     */
    public static Snapshot query(Object worldWrapper,
            MtsGroundContactGeometryAdapter.Snapshot probes,
            double startOffsetM, double rayLengthM) throws ReflectiveOperationException {
        if (probes == null) throw new IllegalArgumentException("Ground probes are required");
        if (!finite(startOffsetM) || startOffsetM < 0.0
                || !finite(rayLengthM) || rayLengthM <= 0.0) {
            throw new IllegalArgumentException("Ray offsets must be finite and non-negative/positive");
        }

        Contact[] contacts = new Contact[4];
        for (int i = 0; i < contacts.length; i++) contacts[i] = invalid(i);
        if (worldWrapper == null) return new Snapshot(contacts);

        Method getBlockHit = findMethod(worldWrapper.getClass(), "getBlockHit", 2);
        Class<?> pointType = getBlockHit.getParameterTypes()[0];
        Method isBlockLiquid = findMethod(worldWrapper.getClass(), "isBlockLiquid", 1);
        Method getSlipperiness = findMethod(worldWrapper.getClass(), "getBlockSlipperiness", 1);
        Method isBlockSolid = findMethod(worldWrapper.getClass(), "isBlockSolid", 2);

        for (int i = 0; i < contacts.length; i++) {
            MtsGroundContactGeometryAdapter.Probe probe = probes.getProbe(i);
            if (probe == null || !probe.tireRoadContactCandidate) continue;

            Object start = newPoint(pointType, probe.worldX,
                    probe.worldY + startOffsetM, probe.worldZ);
            Object end = newPoint(pointType, probe.worldX,
                    probe.worldY - rayLengthM, probe.worldZ);
            Object hit = getBlockHit.invoke(worldWrapper, start, end);
            if (hit == null) continue;

            Class<?> hitType = hit.getClass();
            Object blockPosition = hitType.getField("blockPosition").get(hit);
            Object hitPosition = hitType.getField("hitPosition").get(hit);
            Object side = hitType.getField("side").get(hit);
            if (blockPosition == null || hitPosition == null || side == null) continue;

            double bx = coordinate(blockPosition, "x");
            double by = coordinate(blockPosition, "y");
            double bz = coordinate(blockPosition, "z");
            double hx = coordinate(hitPosition, "x");
            double hy = coordinate(hitPosition, "y");
            double hz = coordinate(hitPosition, "z");
            if (!finite(bx) || !finite(by) || !finite(bz)
                    || !finite(hx) || !finite(hy) || !finite(hz)) continue;

            boolean liquid = (Boolean) isBlockLiquid.invoke(worldWrapper, blockPosition);
            boolean solid = (Boolean) isBlockSolid.invoke(worldWrapper,
                    blockPosition, side);
            double slipperiness = ((Number) getSlipperiness.invoke(
                    worldWrapper, blockPosition)).doubleValue();
            if (liquid || !solid || !finite(slipperiness)) continue;

            double[] normal = faceNormal(side.toString(), bx, by, bz, hx, hy, hz);
            boolean normalValid = normal != null;
            double normalDistance = normalValid
                    ? (probe.worldX - hx) * normal[0]
                            + (probe.worldY - hy) * normal[1]
                            + (probe.worldZ - hz) * normal[2]
                    : Double.NaN;
            contacts[i] = new Contact(i, true, bx, by, bz, hx, hy, hz,
                    probe.worldY - hy, normalValid, normalDistance,
                    side.toString(), normalValid,
                    normalValid ? normal[0] : Double.NaN,
                    normalValid ? normal[1] : Double.NaN,
                    normalValid ? normal[2] : Double.NaN,
                    true, false, slipperiness);
        }
        return new Snapshot(contacts);
    }

    /**
     * Resolves the signed unit normal from the exact hit coordinate and block
     * cell bounds. Axis alone is unsigned in MTS 24.0.0, so ambiguous faces
     * are explicitly left without a normal instead of guessing.
     */
    private static double[] faceNormal(String axis,
            double bx, double by, double bz, double hx, double hy, double hz) {
        final double epsilon = 1.0e-4;
        if ("X".equals(axis)) {
            if (Math.abs(hx - bx) <= epsilon) return new double[] {-1, 0, 0};
            if (Math.abs(hx - (bx + 1.0)) <= epsilon) return new double[] {1, 0, 0};
        } else if ("Y".equals(axis)) {
            if (Math.abs(hy - by) <= epsilon) return new double[] {0, -1, 0};
            if (Math.abs(hy - (by + 1.0)) <= epsilon) return new double[] {0, 1, 0};
        } else if ("Z".equals(axis)) {
            if (Math.abs(hz - bz) <= epsilon) return new double[] {0, 0, -1};
            if (Math.abs(hz - (bz + 1.0)) <= epsilon) return new double[] {0, 0, 1};
        }
        return null;
    }

    private static Contact invalid(int index) {
        return new Contact(index, false,
                Double.NaN, Double.NaN, Double.NaN,
                Double.NaN, Double.NaN, Double.NaN, Double.NaN, false, Double.NaN, null, false,
                Double.NaN, Double.NaN, Double.NaN,
                false, false, Double.NaN);
    }

    private static Method findMethod(Class<?> type, String name, int parameterCount)
            throws NoSuchMethodException {
        Class<?> current = type;
        while (current != null) {
            for (Method method : current.getDeclaredMethods()) {
                if (method.getName().equals(name)
                        && method.getParameterTypes().length == parameterCount) {
                    method.setAccessible(true);
                    return method;
                }
            }
            current = current.getSuperclass();
        }
        throw new NoSuchMethodException(name);
    }

    private static Object newPoint(Class<?> pointType, double x, double y, double z)
            throws ReflectiveOperationException {
        Object point = pointType.getDeclaredConstructor().newInstance();
        setCoordinate(point, "x", x);
        setCoordinate(point, "y", y);
        setCoordinate(point, "z", z);
        return point;
    }

    private static void setCoordinate(Object point, String name, double value)
            throws ReflectiveOperationException {
        Field field = point.getClass().getField(name);
        field.set(point, value);
    }

    private static double coordinate(Object point, String name)
            throws ReflectiveOperationException {
        Object value = point.getClass().getField(name).get(point);
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
