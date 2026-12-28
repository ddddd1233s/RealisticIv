package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;

/**
 * Conservative bridge from MTS 24.0.0 wheel telemetry to the SI solver DTOs.
 *
 * Only wheel radius and angular speed have verified conversions. MTS does not
 * expose suspension compression, slip ratio/angle, or a dimensionless tire
 * friction coefficient through the values read here. Those inputs therefore
 * remain neutral and tire grip is zero: this adapter cannot accidentally
 * inject guessed forces into the replacement solver.
 *
 * Corner order is FL, FR, RL, RR. Position axes are intentionally not mapped
 * until the MTS local coordinate convention has been validated in-game.
 */
public final class MtsWheelSolverInputAdapter {
    public static final class AdaptedWheels {
        public final FourWheelSolver.WheelConfig[] configs;
        public final FourWheelSolver.WheelInput[] inputs;
        /** Wheel-tread linear speed (m/s); NaN where contact kinematics are invalid. */
        public final double[] wheelCircumferentialSpeedMps;

        private AdaptedWheels(FourWheelSolver.WheelConfig[] configs,
                              FourWheelSolver.WheelInput[] inputs,
                              double[] wheelCircumferentialSpeedMps) {
            this.configs = configs;
            this.inputs = inputs;
            this.wheelCircumferentialSpeedMps = wheelCircumferentialSpeedMps;
        }
    }

    private MtsWheelSolverInputAdapter() { }

    public static AdaptedWheels adapt(MtsWheelContactReader.CornerContact[] corners) {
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
            double omega = corner.getAngularVelocityRadPerSecond();
            boolean valid = corner.contactCount > 0 && finitePositive(radius)
                    && finite(omega);
            config.wheelRadiusM = finitePositive(radius) ? radius : config.wheelRadiusM;
            input.inContact = valid;
            input.wheelAngularVelocityRadps = valid ? omega : 0.0;
            circumferentialSpeeds[i] = valid ? radius * omega : Double.NaN;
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
        return new AdaptedWheels(configs, inputs, circumferentialSpeeds);
    }

    private static boolean finitePositive(double value) {
        return finite(value) && value > 0.0;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
