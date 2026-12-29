package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.WheelRotationState;

/**
 * Conservative bridge from MTS 24.0.0 wheel telemetry to SI solver DTOs.
 *
 * MTS PartGroundDevice.angularVelocity is a kinematic animation value derived
 * from chassis ground speed. It is retained only as a diagnostic tread-speed
 * estimate and is NEVER copied into the independent solver wheel-spin state.
 * Physical wheel angular velocity must come from initialized WheelRotationState.
 *
 * MTS does not expose suspension compression, tire slip, or a dimensionless
 * tire friction coefficient through the values read here. Those inputs remain
 * neutral and tire grip is zero to prevent guessed forces.
 *
 * Corner order is FL, FR, RL, RR. Position axes are not mapped until the MTS
 * local coordinate convention has been validated in-game.
 */
public final class MtsWheelSolverInputAdapter {
    public static final class AdaptedWheels {
        public final FourWheelSolver.WheelConfig[] configs;
        public final FourWheelSolver.WheelInput[] inputs;
        /** Diagnostic MTS animation-derived tread speed, not physical wheel spin. */
        public final double[] wheelCircumferentialSpeedMps;
        private final WheelRotationState persistentRotation;

        /** Saves completed solver wheel state for the next MTS update sample. */
        public void commitRotationState() {
            if (persistentRotation != null) persistentRotation.captureFrom(inputs);
        }

        private AdaptedWheels(FourWheelSolver.WheelConfig[] configs,
                              FourWheelSolver.WheelInput[] inputs,
                              double[] wheelCircumferentialSpeedMps,
                              WheelRotationState persistentRotation) {
            this.configs = configs;
            this.inputs = inputs;
            this.wheelCircumferentialSpeedMps = wheelCircumferentialSpeedMps;
            this.persistentRotation = persistentRotation;
        }
    }

    private MtsWheelSolverInputAdapter() { }

    public static AdaptedWheels adapt(MtsWheelContactReader.CornerContact[] corners) {
        return adapt(corners, null);
    }

    /** Adapts a fresh MTS sample while restoring independent physical wheel rotation. */
    public static AdaptedWheels adapt(MtsWheelContactReader.CornerContact[] corners,
                                      WheelRotationState persistentRotation) {
        if (corners == null || corners.length != 4) {
            throw new IllegalArgumentException("Exactly four MTS corner slots are required");
        }
        FourWheelSolver.WheelConfig[] configs = new FourWheelSolver.WheelConfig[4];
        FourWheelSolver.WheelInput[] inputs = new FourWheelSolver.WheelInput[4];
        double[] circumferentialSpeeds = new double[4];
        for (int i = 0; i < 4; i++) {
            MtsWheelContactReader.CornerContact corner = corners[i];
            if (corner == null || corner.cornerIndex != i) {
                throw new IllegalArgumentException("MTS corners must be non-null FL, FR, RL, RR slots");
            }
            FourWheelSolver.WheelConfig config = new FourWheelSolver.WheelConfig();
            FourWheelSolver.WheelInput input = new FourWheelSolver.WheelInput();
            double radius = corner.getWheelRadiusMeters();
            double animationOmega = corner.getAngularVelocityRadPerSecond();
            boolean hasContact = corner.contactCount > 0 && finitePositive(radius);
            config.wheelRadiusM = finitePositive(radius) ? radius : config.wheelRadiusM;
            input.inContact = hasContact;

            // MTS animation remains diagnostic only; physical spin is restored below.
            input.wheelAngularVelocityRadps = 0.0;
            double treadSpeed = hasContact && finite(animationOmega)
                    ? radius * animationOmega : Double.NaN;
            // Keep an unrepresentable diagnostic speed invalid; never publish Infinity.
            circumferentialSpeeds[i] = finite(treadSpeed) ? treadSpeed : Double.NaN;

            // Do not infer mu from MTS motive/lateral friction accumulators.
            input.surfaceGrip = 0.0;
            // Slip and suspension state are unknown; zero is a neutral diagnostic value.
            input.slipRatio = 0.0;
            input.slipAngleRad = 0.0;
            input.compressionM = 0.0;
            input.compressionVelocityMps = 0.0;
            configs[i] = config;
            inputs[i] = input;
        }
        if (persistentRotation != null) persistentRotation.applyTo(inputs);
        return new AdaptedWheels(configs, inputs, circumferentialSpeeds, persistentRotation);
    }

    private static boolean finitePositive(double value) {
        return finite(value) && value > 0.0;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
