package dev.realisticiv.integration;

import java.lang.reflect.Field;

/**
 * Read-only snapshot of the four MTS ground-device-box contact probes.
 *
 * In MTS 24.0.0, VehicleGroundDeviceBox.updateCollisionStatuses() builds
 * contactPoint from solidBox.localCenter and subtracts the box height radius.
 * It then separately rotates/translates solidBox.globalCenter. Therefore
 * contactPoint is a vehicle-local lower probe point, not a world-space terrain
 * hit point or a measured tire-patch location.
 */
public final class MtsGroundContactReader {
    private static final String COLLECTION_CLASS =
            "minecrafttransportsimulator.baseclasses.VehicleGroundDeviceCollection";
    private static final String[] BOX_FIELDS = {
            "frontLeftGDB", "frontRightGDB", "rearLeftGDB", "rearRightGDB"
    };

    public static final class CornerContact {
        public final int cornerIndex;
        public final boolean pointValid;
        public final double localX, localY, localZ;
        public final boolean grounded;
        public final boolean airborne;
        public final boolean blockedVertically;
        public final boolean ableToDoGroundOperations;
        public final boolean collided;
        public final boolean contactedEntity;
        public final boolean usingLiquidBoxes;
        public final double collisionDepth;

        CornerContact(int cornerIndex, boolean pointValid,
                double localX, double localY, double localZ,
                boolean grounded, boolean airborne, boolean blockedVertically,
                boolean ableToDoGroundOperations, boolean collided,
                boolean contactedEntity, boolean usingLiquidBoxes, double collisionDepth) {
            this.cornerIndex = cornerIndex;
            this.pointValid = pointValid;
            this.localX = localX;
            this.localY = localY;
            this.localZ = localZ;
            this.grounded = grounded;
            this.airborne = airborne;
            this.blockedVertically = blockedVertically;
            this.ableToDoGroundOperations = ableToDoGroundOperations;
            this.collided = collided;
            this.contactedEntity = contactedEntity;
            this.usingLiquidBoxes = usingLiquidBoxes;
            this.collisionDepth = collisionDepth;
        }

        /** Ground-state flags are kept separate; this is only a conservative contact gate. */
        public boolean isUsableGroundContact() {
            return pointValid && grounded && !airborne && ableToDoGroundOperations
                    && !contactedEntity && !usingLiquidBoxes;
        }
    }

    private MtsGroundContactReader() { }

    public static CornerContact[] emptyCorners() {
        CornerContact[] result = new CornerContact[4];
        for (int i = 0; i < result.length; i++) {
            result[i] = fromValues(i, Double.NaN, Double.NaN, Double.NaN,
                    false, false, false, false, false, false, false, Double.NaN);
        }
        return result;
    }

    /**
     * Reads the current MTS box state in FL, FR, RL, RR order. Values are
     * sampled as-is; callers must not interpret collisionDepth as suspension
     * compression or local contactPoint as the terrain's world-space hit.
     */
    public static CornerContact[] read(Object vehicle) throws ReflectiveOperationException {
        CornerContact[] result = emptyCorners();
        if (vehicle == null) return result;
        Object collective = findField(vehicle.getClass(), "groundDeviceCollective").get(vehicle);
        if (collective == null || !COLLECTION_CLASS.equals(collective.getClass().getName())) {
            return result;
        }
        for (int i = 0; i < BOX_FIELDS.length; i++) {
            Object box = findField(collective.getClass(), BOX_FIELDS[i]).get(collective);
            if (box == null) continue;
            Class<?> boxType = box.getClass();
            Object point = boxType.getField("contactPoint").get(box);
            double x = Double.NaN, y = Double.NaN, z = Double.NaN;
            if (point != null) {
                Class<?> pointType = point.getClass();
                x = readNumber(pointType.getField("x"), point);
                y = readNumber(pointType.getField("y"), point);
                z = readNumber(pointType.getField("z"), point);
            }
            result[i] = fromValues(i, x, y, z,
                    boxType.getField("isGrounded").getBoolean(box),
                    boxType.getField("isAirborne").getBoolean(box),
                    boxType.getField("isBlockedVertically").getBoolean(box),
                    boxType.getField("isAbleToDoGroundOperations").getBoolean(box),
                    boxType.getField("isCollided").getBoolean(box),
                    boxType.getField("contactedEntity").getBoolean(box),
                    boxType.getField("isUsingLiquidBoxes").getBoolean(box),
                    readNumber(boxType.getField("collisionDepth"), box));
        }
        return result;
    }

    static CornerContact fromValues(int index, double x, double y, double z,
            boolean grounded, boolean airborne, boolean blockedVertically,
            boolean ableToDoGroundOperations, boolean collided,
            boolean contactedEntity, boolean usingLiquidBoxes, double collisionDepth) {
        boolean valid = finite(x) && finite(y) && finite(z)
                && !(x == 0.0 && y == 0.0 && z == 0.0);
        return new CornerContact(index, valid,
                valid ? x : Double.NaN, valid ? y : Double.NaN, valid ? z : Double.NaN,
                grounded, airborne, blockedVertically, ableToDoGroundOperations,
                collided, contactedEntity, usingLiquidBoxes, collisionDepth);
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

    private static double readNumber(Field field, Object target) throws IllegalAccessException {
        Object value = field.get(target);
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
