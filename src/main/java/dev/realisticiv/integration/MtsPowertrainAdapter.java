package dev.realisticiv.integration;

import dev.realisticiv.physics.PowertrainTorqueDistributor;

/**
 * Bridges verified MTS runtime telemetry/topology to the SI torque distributor.
 * Pack-specific torque curves, final-drive ratios, efficiencies and gear indices
 * are explicit profile inputs; no MTS-native force accumulator is treated as Nm.
 */
public final class MtsPowertrainAdapter {
    public static final class EngineProfile {
        public final PowertrainTorqueDistributor.TorqueCurve torqueCurve;
        public final double finalDriveRatio;
        public final double drivetrainEfficiency;
        public final double reverseGearValue;
        public final double neutralGearValue;
        public final PowertrainTorqueDistributor.DifferentialSetup differentialSetup;

        public EngineProfile(PowertrainTorqueDistributor.TorqueCurve torqueCurve,
                             double finalDriveRatio, double drivetrainEfficiency,
                             double reverseGearValue, double neutralGearValue) {
            this(torqueCurve, finalDriveRatio, drivetrainEfficiency, reverseGearValue,
                    neutralGearValue, null);
        }

        public EngineProfile(PowertrainTorqueDistributor.TorqueCurve torqueCurve,
                             double finalDriveRatio, double drivetrainEfficiency,
                             double reverseGearValue, double neutralGearValue,
                             PowertrainTorqueDistributor.DifferentialSetup differentialSetup) {
            if (torqueCurve == null) throw new IllegalArgumentException("Torque curve is required");
            if (!finite(finalDriveRatio) || finalDriveRatio < 0.0)
                throw new IllegalArgumentException("Final-drive ratio must be finite and non-negative");
            if (!finite(drivetrainEfficiency) || drivetrainEfficiency < 0.0
                    || drivetrainEfficiency > 1.0)
                throw new IllegalArgumentException("Drivetrain efficiency must be in [0, 1]");
            if (!finite(reverseGearValue) || !finite(neutralGearValue)
                    || reverseGearValue == neutralGearValue)
                throw new IllegalArgumentException("Reverse and neutral gear values must be finite and distinct");
            this.torqueCurve = torqueCurve;
            this.finalDriveRatio = finalDriveRatio;
            this.drivetrainEfficiency = drivetrainEfficiency;
            this.reverseGearValue = reverseGearValue;
            this.neutralGearValue = neutralGearValue;
            this.differentialSetup = differentialSetup;
        }

        /** Returns an otherwise identical profile with a validated live MTS axle ratio. */
        public EngineProfile withFinalDriveRatio(double ratio) {
            return new EngineProfile(torqueCurve, ratio, drivetrainEfficiency,
                    reverseGearValue, neutralGearValue, differentialSetup);
        }

        /** Returns an otherwise identical profile with the supplied per-tick traction limits. */
        public EngineProfile withDifferentialSetup(
                PowertrainTorqueDistributor.DifferentialSetup setup) {
            return new EngineProfile(torqueCurve, finalDriveRatio, drivetrainEfficiency,
                    reverseGearValue, neutralGearValue, setup);
        }

        private int directionFor(double currentGear) {
            if (currentGear == reverseGearValue) return -1;
            if (currentGear == neutralGearValue) return 0;
            return 1;
        }
    }

    private MtsPowertrainAdapter() { }

    /**
     * Reads both MTS snapshots and returns null unless every engine has valid
     * RPM/gear/throttle telemetry and a complete identity-based driven-wheel map.
     * Profiles must follow the exact MTS engine-list order.
     */
    public static PowertrainTorqueDistributor.Result adapt(Object mtsVehicle,
                                                            EngineProfile[] profiles) {
        MtsEngineTelemetryReader.Snapshot telemetry;
        MtsDrivetrainLayoutReader.Snapshot topology;
        try {
            telemetry = MtsEngineTelemetryReader.read(mtsVehicle);
            topology = MtsDrivetrainLayoutReader.read(mtsVehicle);
        } catch (ReflectiveOperationException unavailable) {
            return null;
        }
        double liveAxleRatio = MtsFinalDriveRatioReader.read(mtsVehicle);
        EngineProfile[] effectiveProfiles = profiles;
        if (profiles != null && finite(liveAxleRatio) && liveAxleRatio > 0.0) {
            effectiveProfiles = new EngineProfile[profiles.length];
            for (int i = 0; i < profiles.length; i++) {
                effectiveProfiles[i] = profiles[i] == null ? null
                        : profiles[i].withFinalDriveRatio(liveAxleRatio);
            }
        }
        return adapt(telemetry, topology, effectiveProfiles);
    }

    static PowertrainTorqueDistributor.Result adapt(
            MtsEngineTelemetryReader.Snapshot telemetry,
            MtsDrivetrainLayoutReader.Snapshot topology,
            EngineProfile[] profiles) {
        if (telemetry == null || topology == null || profiles == null
                || telemetry.engines.length == 0
                || telemetry.engines.length != topology.engines.length
                || telemetry.engines.length != profiles.length
                || !telemetry.throttleValid || !finite(telemetry.throttleNative)
                || telemetry.throttleNative < 0.0 || telemetry.throttleNative > 1.0
                || !topology.mappingComplete()) {
            return null;
        }

        PowertrainTorqueDistributor.EngineInput[] inputs =
                new PowertrainTorqueDistributor.EngineInput[profiles.length];
        try {
            for (int i = 0; i < profiles.length; i++) {
                MtsEngineTelemetryReader.EngineSnapshot engine = telemetry.engines[i];
                MtsDrivetrainLayoutReader.EngineLayout layout = topology.engines[i];
                EngineProfile profile = profiles[i];
                if (engine == null || layout == null || profile == null
                        || !engine.rpmValid || !engine.gearValid || !engine.gearRatioValid
                        || !finite(engine.rpm) || !finite(engine.currentGear)
                        || !finite(engine.gearRatio) || engine.rpm < 0.0) {
                    return null;
                }
                int direction = profile.directionFor(engine.currentGear);
                double ratio = Math.abs(engine.gearRatio);
                inputs[i] = new PowertrainTorqueDistributor.EngineInput(
                        profile.torqueCurve, engine.rpm, telemetry.throttleNative,
                        ratio, profile.finalDriveRatio, profile.drivetrainEfficiency,
                        direction, telemetry.enginesOn && engine.running,
                        layout.drivenCorners, profile.differentialSetup);
            }
            return PowertrainTorqueDistributor.calculate(inputs);
        } catch (IllegalArgumentException invalidProfileOrTelemetry) {
            return null;
        }
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
