package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.FourWheelVehicleProfile;
import dev.realisticiv.physics.VehicleState;

/**
 * Builds the solver's automatic per-tick input transaction from already
 * calibrated MTS telemetry. It never guesses steering or vehicle dimensions.
 */
public final class MtsAutomaticSolverSample {
    private MtsAutomaticSolverSample() { }

    /**
     * Publishes one sample when the vehicle profile and four measured steering
     * angles are available. Missing tire/suspension provenance is preserved in
     * the WheelInput flags and prevents live replacement in the runtime gate.
     */
    public static boolean submit(Object vehicle, long tick, VehicleState chassis,
            FourWheelSolver.WheelInput[] measuredWheels,
            FourWheelVehicleProfile profile, double[] steeringAnglesRadians) {
        if (vehicle == null || chassis == null || measuredWheels == null
                || measuredWheels.length != 4 || profile == null
                || steeringAnglesRadians == null || steeringAnglesRadians.length != 4) {
            return false;
        }
        for (int i = 0; i < 4; i++) {
            if (measuredWheels[i] == null || !Double.isFinite(steeringAnglesRadians[i])) {
                return false;
            }
        }
        FourWheelSolver.WheelConfig[] configs = profile.copyWheelConfigs();
        VehicleState state = MtsChassisStateAdapter.copyOf(chassis);
        state.steering = (steeringAnglesRadians[0] + steeringAnglesRadians[1]) * 0.5;
        for (int i = 0; i < 4; i++) configs[i].steerAngleRad = steeringAnglesRadians[i];
        try {
            MtsFourWheelSolverRuntime.submitSample(vehicle, tick, state, configs,
                    measuredWheels, profile);
            return true;
        } catch (RuntimeException invalid) {
            MtsFourWheelSolverRuntime.clear(vehicle);
            return false;
        }
    }
}
