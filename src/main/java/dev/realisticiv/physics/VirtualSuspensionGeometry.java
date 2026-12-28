package dev.realisticiv.physics;

/**
 * Geometry for an explicitly simulated wheel hub moving relative to a fixed
 * chassis-side suspension mount. This is a virtual suspension sensor: callers
 * must supply the current hub position from their own wheel/suspension state.
 *
 * The rest axis is captured from mount -> rest hub. Travel is measured by
 * projecting the live hub displacement onto that axis. Large lateral deviation
 * invalidates the sample rather than disguising arbitrary motion as spring travel.
 *
 * This class does not infer hub motion from MTS wheelbasePoint, collisionDepth,
 * ground-box probes, terrain clearance, or wheel animation.
 */
public final class VirtualSuspensionGeometry {
    private final double mountX, mountY, mountZ;
    private final double restLengthM;
    private final double axisX, axisY, axisZ;
    private final double maxLateralDeviationM;
    private final SuspensionKinematics kinematics = new SuspensionKinematics();

    public VirtualSuspensionGeometry(double mountX, double mountY, double mountZ,
            double restHubX, double restHubY, double restHubZ,
            double maxLateralDeviationM) {
        requireFinite(mountX, "mountX");
        requireFinite(mountY, "mountY");
        requireFinite(mountZ, "mountZ");
        requireFinite(restHubX, "restHubX");
        requireFinite(restHubY, "restHubY");
        requireFinite(restHubZ, "restHubZ");
        if (!finite(maxLateralDeviationM) || maxLateralDeviationM < 0.0) {
            throw new IllegalArgumentException("maxLateralDeviationM must be finite and non-negative");
        }
        double dx = restHubX - mountX;
        double dy = restHubY - mountY;
        double dz = restHubZ - mountZ;
        if (!finite(dx) || !finite(dy) || !finite(dz)) {
            throw new IllegalArgumentException("Rest mount-to-hub displacement must be finite");
        }
        // Math.hypot scales its inputs and avoids the overflow/underflow of
        // sqrt(dx*dx + dy*dy + dz*dz) for representable vector lengths.
        this.restLengthM = Math.hypot(Math.hypot(dx, dy), dz);
        if (!(restLengthM > 1.0e-6) || !finite(restLengthM)) {
            throw new IllegalArgumentException("Rest mount-to-hub length must be positive");
        }
        this.mountX = mountX;
        this.mountY = mountY;
        this.mountZ = mountZ;
        this.axisX = dx / restLengthM;
        this.axisY = dy / restLengthM;
        this.axisZ = dz / restLengthM;
        this.maxLateralDeviationM = maxLateralDeviationM;
    }

    /**
     * Samples the independently simulated hub world position.
     * Positive compression means the hub moved toward the chassis mount.
     */
    public Result update(double hubX, double hubY, double hubZ,
            double maxCompressionM, double maxDroopM, double dtSeconds) {
        if (!finite(hubX) || !finite(hubY) || !finite(hubZ)) {
            invalidate();
            return Result.invalid();
        }
        double dx = hubX - mountX;
        double dy = hubY - mountY;
        double dz = hubZ - mountZ;
        if (!finite(dx) || !finite(dy) || !finite(dz)) {
            invalidate();
            return Result.invalid();
        }
        double axialLength = dx * axisX + dy * axisY + dz * axisZ;
        if (!(axialLength > 1.0e-6) || !finite(axialLength)) {
            invalidate();
            return Result.invalid(axialLength, Double.NaN);
        }
        // Measure the orthogonal residual directly instead of subtracting
        // nearly equal squared magnitudes (catastrophic cancellation).
        double lateralX = dx - axialLength * axisX;
        double lateralY = dy - axialLength * axisY;
        double lateralZ = dz - axialLength * axisZ;
        double lateralDeviation = Math.hypot(Math.hypot(lateralX, lateralY), lateralZ);
        if (!finite(lateralDeviation) || lateralDeviation > maxLateralDeviationM) {
            invalidate();
            return Result.invalid(axialLength, lateralDeviation);
        }

        SuspensionKinematics.Result travel = kinematics.update(
                restLengthM, axialLength, maxCompressionM, maxDroopM, dtSeconds);
        return new Result(true, axialLength, lateralDeviation,
                travel.rawCompressionM, travel.compressionM,
                travel.compressionVelocityMps);
    }

    /** Breaks damper history after a missing or geometrically invalid hub sample. */
    public void invalidate() {
        kinematics.invalidate();
    }

    public double getRestLengthM() {
        return restLengthM;
    }

    public double getAxisX() { return axisX; }
    public double getAxisY() { return axisY; }
    public double getAxisZ() { return axisZ; }

    public static final class Result {
        public final boolean valid;
        public final double measuredLengthM;
        public final double lateralDeviationM;
        public final double rawCompressionM;
        public final double compressionM;
        public final double compressionVelocityMps;

        private Result(boolean valid, double measuredLengthM, double lateralDeviationM,
                double rawCompressionM, double compressionM, double compressionVelocityMps) {
            this.valid = valid;
            this.measuredLengthM = measuredLengthM;
            this.lateralDeviationM = lateralDeviationM;
            this.rawCompressionM = rawCompressionM;
            this.compressionM = compressionM;
            this.compressionVelocityMps = compressionVelocityMps;
        }

        private static Result invalid() {
            return invalid(Double.NaN, Double.NaN);
        }

        private static Result invalid(double length, double lateral) {
            return new Result(false, length, lateral,
                    Double.NaN, Double.NaN, Double.NaN);
        }
    }

    private static void requireFinite(double value, String name) {
        if (!finite(value)) throw new IllegalArgumentException(name + " must be finite");
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
