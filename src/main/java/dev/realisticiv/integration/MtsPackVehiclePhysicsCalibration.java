package dev.realisticiv.integration;

import dev.realisticiv.physics.VehicleState;

/**
 * Explicit per-vehicle conversion from MTS-native pack values to SI chassis
 * parameters. No MTS-native unit is assumed by this class.
 */
public final class MtsPackVehiclePhysicsCalibration {
    private final double massNativeToKg;
    private final double dragNativeToCoefficient;
    private final double frontalAreaM2;
    private final double rollingResistance;

    public MtsPackVehiclePhysicsCalibration(double massNativeToKg,
            double dragNativeToCoefficient, double frontalAreaM2,
            double rollingResistance) {
        if (!finitePositive(massNativeToKg)
                || !finitePositive(dragNativeToCoefficient)
                || !finitePositive(frontalAreaM2)
                || !finiteNonNegative(rollingResistance)) {
            throw new IllegalArgumentException("Invalid explicit SI vehicle calibration");
        }
        this.massNativeToKg = massNativeToKg;
        this.dragNativeToCoefficient = dragNativeToCoefficient;
        this.frontalAreaM2 = frontalAreaM2;
        this.rollingResistance = rollingResistance;
    }

    /**
     * Atomically applies calibrated mass and aerodynamic data. Returns false
     * and leaves the target unchanged if pack values or conversions are invalid.
     */
    public boolean apply(MtsPackVehicleSnapshot snapshot, VehicleState target) {
        return snapshot != null && apply(snapshot.vehicleParameters, target);
    }

    /** Applies a previously captured native parameter snapshot without rereading MTS fields. */
    public boolean apply(MtsVehicleParameterReader.Snapshot parameters, VehicleState target) {
        if (parameters == null || target == null) return false;
        if (!parameters.massValid || !parameters.dragCoefficientValid) return false;

        double massKg = parameters.massNative * massNativeToKg;
        double dragCoefficient = parameters.dragCoefficientNative * dragNativeToCoefficient;
        if (!finitePositive(massKg) || !finiteNonNegative(dragCoefficient)
                || !finitePositive(frontalAreaM2) || !finiteNonNegative(rollingResistance)) {
            return false;
        }

        target.massKg = massKg;
        target.dragCoefficient = dragCoefficient;
        target.frontalArea = frontalAreaM2;
        target.rollingResistance = rollingResistance;
        return true;
    }

    private static boolean finitePositive(double value) {
        return Double.isFinite(value) && value > 0.0;
    }

    private static boolean finiteNonNegative(double value) {
        return Double.isFinite(value) && value >= 0.0;
    }
}
