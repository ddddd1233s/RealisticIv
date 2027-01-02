package dev.realisticiv.integration;

/**
 * Coherent read-only snapshot of values exposed by a live MTS pack vehicle:
 * pack mass/drag/final-drive parameters, engine telemetry and driven-wheel
 * topology. Values remain in MTS-native units; SI conversion and torque-curve
 * calibration must be supplied by an explicit vehicle profile.
 */
public final class MtsPackVehicleSnapshot {
    public final MtsVehicleParameterReader.Snapshot vehicleParameters;
    public final MtsEngineTelemetryReader.Snapshot engineTelemetry;
    public final MtsDrivetrainLayoutReader.Snapshot drivetrainLayout;

    private MtsPackVehicleSnapshot(MtsVehicleParameterReader.Snapshot parameters,
            MtsEngineTelemetryReader.Snapshot telemetry,
            MtsDrivetrainLayoutReader.Snapshot layout) {
        this.vehicleParameters = parameters;
        this.engineTelemetry = telemetry;
        this.drivetrainLayout = layout;
    }

    /**
     * Returns null for a non-powered/unsupported MTS entity. Optional pack
     * parameters and incomplete wheel topology remain explicitly invalid.
     */
    public static MtsPackVehicleSnapshot read(Object vehicle) {
        if (vehicle == null) return null;
        try {
            MtsEngineTelemetryReader.Snapshot telemetry =
                    MtsEngineTelemetryReader.read(vehicle);
            if (telemetry == null || telemetry.engines.length == 0) return null;
            MtsDrivetrainLayoutReader.Snapshot layout =
                    MtsDrivetrainLayoutReader.read(vehicle);
            MtsVehicleParameterReader.Snapshot parameters =
                    MtsVehicleParameterReader.read(vehicle, layout);
            if (parameters == null) return null;
            return new MtsPackVehicleSnapshot(parameters, telemetry, layout);
        } catch (ReflectiveOperationException | RuntimeException unsupported) {
            return null;
        }
    }

    public boolean hasCompletePackParameters() {
        return vehicleParameters.hasPackBackedVehicleParameters();
    }

    public boolean hasCompleteDrivetrainTopology() {
        return drivetrainLayout != null && drivetrainLayout.mappingComplete();
    }

    public boolean isPowertrainTelemetryUsable() {
        if (!engineTelemetry.throttleValid || !engineTelemetry.enginesOn
                || !engineTelemetry.hasRunningEngine() || !hasCompleteDrivetrainTopology()
                || !vehicleParameters.axleRatioValid) return false;
        for (MtsEngineTelemetryReader.EngineSnapshot engine : engineTelemetry.engines) {
            if (engine == null || !engine.running || !engine.rpmValid
                    || !engine.gearValid || !engine.gearRatioValid) return false;
        }
        return true;
    }
}
