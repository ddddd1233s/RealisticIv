package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.PowertrainTorqueDistributor;

/**
 * Converts measured solver normal loads and explicitly calibrated tire-road grip
 * into per-corner drive-torque capacities. Corner order is FL, FR, RL, RR.
 *
 * This deliberately refuses to infer friction from MTS-native accumulators or
 * from an uncalibrated WheelInput. A missing contact sample is not zero grip.
 */
public final class MtsDifferentialCapacityEstimator {
    public static final class Estimate {
        private final double[] capacityNm;
        private final boolean[] valid;

        private Estimate(double[] capacityNm, boolean[] valid) {
            this.capacityNm = capacityNm.clone();
            this.valid = valid.clone();
        }

        public boolean isValid(int corner) {
            checkCorner(corner);
            return valid[corner];
        }

        public double capacityNm(int corner) {
            checkCorner(corner);
            return valid[corner] ? capacityNm[corner] : Double.NaN;
        }

        public boolean isCompleteFor(boolean[] drivenCorners) {
            if (drivenCorners == null || drivenCorners.length != 4) return false;
            for (int i = 0; i < 4; i++) {
                if (drivenCorners[i] && !valid[i]) return false;
            }
            return true;
        }

        /**
         * Creates an engine-specific differential setup only when every driven
         * corner has a measured, calibrated capacity. Undriven corners get 0 Nm.
         */
        public PowertrainTorqueDistributor.DifferentialSetup toDifferentialSetup(
                MtsDrivetrainLayoutReader.EngineLayout layout,
                double frontBiasRatio, double frontPreloadNm,
                double rearBiasRatio, double rearPreloadNm,
                double nominalFrontFraction, double centerBiasRatio,
                double centerPreloadNm) {
            if (layout == null || layout.unmappedDrivenWheelCount != 0
                    || !isCompleteFor(layout.drivenCorners)) return null;
            double[] capacities = new double[4];
            for (int i = 0; i < 4; i++) {
                if (layout.drivenCorners[i]) capacities[i] = capacityNm[i];
            }
            return new PowertrainTorqueDistributor.DifferentialSetup(capacities,
                    frontBiasRatio, frontPreloadNm, rearBiasRatio, rearPreloadNm,
                    nominalFrontFraction, centerBiasRatio, centerPreloadNm);
        }
    }

    private MtsDifferentialCapacityEstimator() { }

    /**
     * Capacity = calibrated friction coefficient × measured normal load ×
     * calibrated rolling radius. All terms must be current, finite and physical.
     */
    public static Estimate estimate(FourWheelSolver.WheelResult[] wheelResults,
            FourWheelSolver.WheelConfig[] configs,
            FourWheelSolver.WheelInput[] inputs) {
        if (wheelResults == null || configs == null || inputs == null
                || wheelResults.length != 4 || configs.length != 4 || inputs.length != 4) {
            throw new IllegalArgumentException("Exactly four wheel results, configs and inputs are required");
        }
        double[] capacity = new double[4];
        boolean[] valid = new boolean[4];
        for (int i = 0; i < 4; i++) {
            FourWheelSolver.WheelResult result = wheelResults[i];
            FourWheelSolver.WheelConfig config = configs[i];
            FourWheelSolver.WheelInput input = inputs[i];
            if (result == null || config == null || input == null) {
                throw new IllegalArgumentException("Wheel slots cannot contain null");
            }
            double load = result.normalLoadN;
            double grip = input.surfaceGrip;
            double radius = config.wheelRadiusM;
            if (!input.inContact || !input.hasCalibratedSurfaceGrip
                    || !finite(load) || load < 0.0
                    || !finite(grip) || grip <= 0.0
                    || !finite(radius) || radius <= 0.0) {
                continue;
            }
            double value = load * grip * radius;
            if (!finite(value) || value < 0.0) continue;
            capacity[i] = value;
            valid[i] = true;
        }
        return new Estimate(capacity, valid);
    }

    private static void checkCorner(int corner) {
        if (corner < 0 || corner >= 4) throw new IndexOutOfBoundsException("Corner must be FL/FR/RL/RR");
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
