package dev.realisticiv.integration;

import net.minecraft.entity.Entity;

/** Opt-in planar replacement; the MTS movement/collision phase remains active. */
public final class MtsFourWheelGroundOperationOverride implements MtsGroundOperationOverride {
    private final double yawUnitsPerRadian, yawOffset;
    public MtsFourWheelGroundOperationOverride(double yawUnitsPerRadian, double yawOffset) {
        if (!Double.isFinite(yawUnitsPerRadian) || yawUnitsPerRadian <= 0.0 || !Double.isFinite(yawOffset))
            throw new IllegalArgumentException("Finite positive yaw scale and finite offset required");
        this.yawUnitsPerRadian = yawUnitsPerRadian;
        this.yawOffset = yawOffset;
    }
    @Override public boolean apply(Entity vehicle) {
        if (vehicle == null || vehicle.world == null || vehicle.world.isRemote) return false;
        if (MtsPhysicsHook.getVehiclePhysicsProfile(vehicle) == null) return false;
        long tick = vehicle.world.getTotalWorldTime();
        MtsFourWheelSolverRuntime.Result result = MtsFourWheelSolverRuntime.getLatest(vehicle);
        if (result == null || result.tick != tick || !result.groundReplacementReady) return false;
        return MtsPlanarMotionWriter.apply(vehicle, result.predictedState.vx, result.predictedState.vz,
                result.predictedState.yaw, yawUnitsPerRadian, yawOffset);
    }
}
