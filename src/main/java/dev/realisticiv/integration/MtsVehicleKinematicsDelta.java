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
        motionX = after.motionX - before.motionX;
        motionY = after.motionY - before.motionY;
        motionZ = after.motionZ - before.motionZ;
        axialVelocity = after.axialVelocity - before.axialVelocity;
        groundVelocity = after.groundVelocity - before.groundVelocity;
        rotationAngleX = after.rotationAngleX - before.rotationAngleX;
        rotationAngleY = after.rotationAngleY - before.rotationAngleY;
        rotationAngleZ = after.rotationAngleZ - before.rotationAngleZ;
        orientationAngleX = after.orientationAngleX - before.orientationAngleX;
        orientationAngleY = after.orientationAngleY - before.orientationAngleY;
        orientationAngleZ = after.orientationAngleZ - before.orientationAngleZ;
    }

    public static MtsVehicleKinematicsDelta between(
            MtsVehicleKinematicsReader.Snapshot before,
            MtsVehicleKinematicsReader.Snapshot after) {
        if (before == null || after == null) return null;
        return new MtsVehicleKinematicsDelta(before, after);
    }
}
