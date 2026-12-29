package dev.realisticiv.integration;

/**
 * Difference between two MTS-native chassis snapshots. No unit conversion is
 * performed; callers must only compare snapshots from the same vehicle/update.
 */
public final class MtsVehicleKinematicsDelta {
    public final double motionX, motionY, motionZ;
    public final double axialVelocity;
    public final double groundVelocity;
    public final double rotationAngleX, rotationAngleY, rotationAngleZ;
    public final double orientationAngleX, orientationAngleY, orientationAngleZ;

    private MtsVehicleKinematicsDelta(MtsVehicleKinematicsReader.Snapshot before,
                                      MtsVehicleKinematicsReader.Snapshot after) {
        motionX = difference(before.motionX, after.motionX);
        motionY = difference(before.motionY, after.motionY);
        motionZ = difference(before.motionZ, after.motionZ);
        axialVelocity = difference(before.axialVelocity, after.axialVelocity);
        groundVelocity = difference(before.groundVelocity, after.groundVelocity);
        rotationAngleX = difference(before.rotationAngleX, after.rotationAngleX);
        rotationAngleY = difference(before.rotationAngleY, after.rotationAngleY);
        rotationAngleZ = difference(before.rotationAngleZ, after.rotationAngleZ);
        orientationAngleX = difference(before.orientationAngleX, after.orientationAngleX);
        orientationAngleY = difference(before.orientationAngleY, after.orientationAngleY);
        orientationAngleZ = difference(before.orientationAngleZ, after.orientationAngleZ);
    }

    /**
     * Returns an unavailable delta (NaN) when either sample is unavailable or
     * subtraction is not representable as a finite double.
     */
    private static double difference(double before, double after) {
        if (!finite(before) || !finite(after)) return Double.NaN;
        double result = after - before;
        return finite(result) ? result : Double.NaN;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    public static MtsVehicleKinematicsDelta between(
            MtsVehicleKinematicsReader.Snapshot before,
            MtsVehicleKinematicsReader.Snapshot after) {
        if (before == null || after == null) return null;
        return new MtsVehicleKinematicsDelta(before, after);
    }
}
