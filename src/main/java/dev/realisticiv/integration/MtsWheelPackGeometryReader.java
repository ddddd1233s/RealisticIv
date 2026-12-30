package dev.realisticiv.integration;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

/**
 * Read-only extraction of installed wheel dimensions and reference points from
 * each MTS corner group. Unlike grounded contact telemetry, this includes
 * wheels while airborne and does not infer suspension or tire coefficients.
 */
public final class MtsWheelPackGeometryReader {
    public static final class Corner {
        public final int index;
        public final int installedDeviceCount;
        public final boolean positionValid;
        public final double localX;
        public final double localY;
        public final double localZ;
        public final boolean dimensionsValid;
        public final double widthNative;
        public final double diameterNative;
        public final double radiusNative;

        private Corner(int index, int count, double x, double y, double z,
                       double width, double diameter) {
            this.index = index;
            this.installedDeviceCount = count;
            this.positionValid = finite(x) && finite(y) && finite(z);
            this.localX = positionValid ? x : Double.NaN;
            this.localY = positionValid ? y : Double.NaN;
            this.localZ = positionValid ? z : Double.NaN;
            this.dimensionsValid = count > 0 && finite(width) && width > 0
                    && finite(diameter) && diameter > 0;
            this.widthNative = dimensionsValid ? width : Double.NaN;
            this.diameterNative = dimensionsValid ? diameter : Double.NaN;
            this.radiusNative = dimensionsValid ? diameter / 2.0 : Double.NaN;
        }
    }

    public static final class Snapshot {
        public final Corner[] corners;

        private Snapshot(Corner[] corners) { this.corners = corners.clone(); }

        public Corner getCorner(int index) {
            if (index < 0 || index >= corners.length) throw new IndexOutOfBoundsException();
            return corners[index];
        }

        public int getValidDimensionCornerCount() {
            int count = 0;
            for (Corner corner : corners) if (corner.dimensionsValid) count++;
            return count;
        }
    }

    private static final String COLLECTION_CLASS =
            "minecrafttransportsimulator.baseclasses.VehicleGroundDeviceCollection";
    private static final String[] BOX_FIELDS = {
            "frontLeftGDB", "frontRightGDB", "rearLeftGDB", "rearRightGDB"
    };

    private MtsWheelPackGeometryReader() { }

    public static Snapshot read(Object vehicle, double[][] localPoints)
            throws ReflectiveOperationException {
        double[] widths = new double[4];
        double[] diameters = new double[4];
        int[] counts = new int[4];
        for (int i = 0; i < 4; i++) {
            widths[i] = Double.NaN;
            diameters[i] = Double.NaN;
        }
        if (vehicle != null) {
            Object collective = findField(vehicle.getClass(), "groundDeviceCollective").get(vehicle);
            if (collective != null && COLLECTION_CLASS.equals(collective.getClass().getName())) {
                for (int corner = 0; corner < 4; corner++) {
                    Object box = findField(collective.getClass(), BOX_FIELDS[corner]).get(collective);
                    if (box == null) continue;
                    Object devices = box.getClass().getMethod("getGroundDevices").invoke(box);
                    if (!(devices instanceof Iterable<?>)) continue;
                    Mean width = new Mean();
                    Mean diameter = new Mean();
                    for (Object device : (Iterable<?>) devices) {
                        if (device == null) continue;
                        Method getWidth = device.getClass().getMethod("getWidth");
                        Method getHeight = device.getClass().getMethod("getHeight");
                        width.add(number(getWidth.invoke(device)));
                        diameter.add(number(getHeight.invoke(device)));
                        counts[corner]++;
                    }
                    widths[corner] = width.value();
                    diameters[corner] = diameter.value();
                }
            }
        }
        return adapt(localPoints, widths, diameters, counts);
    }

    /** Pure constructor for tests and callers that already captured MTS fields. */
    public static Snapshot adapt(double[][] localPoints, double[] widths,
                                 double[] diameters, int[] counts) {
        if (localPoints == null || localPoints.length != 4
                || widths == null || widths.length != 4
                || diameters == null || diameters.length != 4
                || counts == null || counts.length != 4) {
            throw new IllegalArgumentException("Exactly four MTS corner slots are required");
        }
        Corner[] result = new Corner[4];
        for (int i = 0; i < 4; i++) {
            double x = Double.NaN, y = Double.NaN, z = Double.NaN;
            if (localPoints[i] != null && localPoints[i].length == 3) {
                x = localPoints[i][0]; y = localPoints[i][1]; z = localPoints[i][2];
            }
            int count = Math.max(0, counts[i]);
            result[i] = new Corner(i, count, x, y, z, widths[i], diameters[i]);
        }
        return new Snapshot(result);
    }

    /**
     * Hydrates only pack-backed wheel geometry into the SI solver DTOs.
     * MTS local axes are x=left, y=up, z=forward; the solver uses x=forward,
     * y=left. Explicit vehicle profiles are applied afterwards and may override
     * these geometric defaults. Unknown values never replace existing config.
     */
    public static void applyToSolverConfigs(Snapshot snapshot,
            dev.realisticiv.physics.FourWheelSolver.WheelConfig[] configs) {
        if (snapshot == null || configs == null || configs.length != 4) {
            throw new IllegalArgumentException("A wheel geometry snapshot and four solver configs are required");
        }
        for (int i = 0; i < 4; i++) {
            if (configs[i] == null) throw new IllegalArgumentException("Wheel configs cannot contain null");
            Corner corner = snapshot.getCorner(i);
            if (corner.positionValid) {
                configs[i].xM = corner.localZ;
                configs[i].yM = corner.localX;
            }
            if (corner.dimensionsValid) {
                double radiusM = MtsWheelUnits.radiusMetersFromHeight(corner.diameterNative);
                if (finite(radiusM) && radiusM > 0.0) configs[i].wheelRadiusM = radiusM;
            }
        }
    }

    private static Field findField(Class<?> type, String name) throws NoSuchFieldException {
        Class<?> current = type;
        while (current != null) {
            try {
                Field field = current.getDeclaredField(name);
                field.setAccessible(true);
                return field;
            } catch (NoSuchFieldException missing) {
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

    private static final class Mean {
        private double value;
        private int count;
        void add(double sample) {
            if (!finite(sample) || sample <= 0) return;
            count++;
            value = count == 1 ? sample : value * ((count - 1.0) / count) + sample / count;
        }
        double value() { return count == 0 ? Double.NaN : value; }
    }
}
