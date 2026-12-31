package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class FourWheelSolverTest {
    private FourWheelSolver.WheelConfig[] configs() {
        FourWheelSolver.WheelConfig[] result = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelConfig();
            result[i].xM = (i < 2) ? 1.2 : -1.2;
            result[i].yM = (i % 2 == 0) ? 0.75 : -0.75;
        }
        return result;
    }

    private FourWheelSolver.WheelInput[] contacts() {
        FourWheelSolver.WheelInput[] result = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelInput();
            result[i].compressionM = 0.0;
        }
        return result;
    }

    @Test
    public void staticLoadIsDistributedAcrossFourWheels() {
        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(configs(), contacts(), 1200.0, 1.0 / 60.0);
        assertEquals(1200.0 * 9.80665, result.totalNormalLoadN, 1.0e-6);
        for (FourWheelSolver.WheelResult wheel : result.wheels) {
            assertEquals(1200.0 * 9.80665 / 4.0, wheel.normalLoadN, 1.0e-6);
        }
    }

    @Test
    public void frictionCircleCapsCombinedTireForce() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        for (FourWheelSolver.WheelInput wheel : input) {
            wheel.slipRatio = 1.0;
            wheel.slipAngleRad = 0.8;
            wheel.surfaceGrip = 0.5;
        }
        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
        for (FourWheelSolver.WheelResult wheel : result.wheels) {
            double force = Math.hypot(wheel.longitudinalForceN, wheel.lateralForceN);
            assertTrue(force <= 0.5 * wheel.normalLoadN + 1.0e-6);
        }
    }

    @Test
    public void progressiveTireForceRisesSmoothlyAndApproachesGripLimit() {
        double load = 3000.0;
        double limit = 0.9 * load;
        TireForceModel.Result low = TireForceModel.calculate(80000.0, 0.002,
                60000.0, 0.0, 0.9, load);
        TireForceModel.Result medium = TireForceModel.calculate(80000.0, 0.02,
                60000.0, 0.0, 0.9, load);
        TireForceModel.Result high = TireForceModel.calculate(80000.0, 0.20,
                60000.0, 0.0, 0.9, load);
        assertTrue(low.longitudinalForceN > 0.0);
        assertTrue(medium.longitudinalForceN > low.longitudinalForceN);
        assertTrue(high.longitudinalForceN > medium.longitudinalForceN);
        assertTrue(high.longitudinalForceN < limit);
        assertTrue(high.longitudinalForceN > limit * 0.98);
    }

    @Test
    public void combinedSlipSharesGripWithoutExceedingFrictionCircle() {
        TireForceModel.Result result = TireForceModel.calculate(90000.0, 0.25,
                70000.0, 0.35, 1.0, 4000.0);
        assertTrue(result.longitudinalForceN > 0.0);
        assertTrue(result.lateralForceN < 0.0);
        assertTrue(result.combinedForceN <= result.frictionLimitN + 1.0e-8);
        assertTrue(Math.abs(result.longitudinalForceN) < result.frictionLimitN);
        assertTrue(Math.abs(result.lateralForceN) < result.frictionLimitN);
    }

    @Test
    public void tireForceIsContinuousAroundGripTransitionAndZeroWhenGripIsZero() {
        double load = 2500.0;
        TireForceModel.Result below = TireForceModel.calculate(70000.0, 0.04999,
                65000.0, 0.0, 0.8, load);
        TireForceModel.Result above = TireForceModel.calculate(70000.0, 0.05001,
                65000.0, 0.0, 0.8, load);
        assertTrue(Math.abs(above.longitudinalForceN - below.longitudinalForceN) < 5.0);
        TireForceModel.Result zero = TireForceModel.calculate(70000.0, 1.0,
                65000.0, 0.8, 0.0, load);
        assertEquals(0.0, zero.combinedForceN, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void tireModelRejectsNonFiniteCalibration() {
        TireForceModel.calculate(Double.NaN, 0.1, 60000.0, 0.1, 1.0, 3000.0);
    }

    @Test
    public void noContactProducesNoTireForceOrYawMoment() {
        FourWheelSolver.WheelInput[] input = contacts();
        for (FourWheelSolver.WheelInput wheel : input) wheel.inContact = false;
        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(configs(), input, 900.0, 1.0 / 60.0);
        assertEquals(0.0, result.totalNormalLoadN, 0.0);
        assertEquals(0.0, result.forceXNewtons, 0.0);
        assertEquals(0.0, result.forceYNewtons, 0.0);
        assertEquals(0.0, result.yawMomentNm, 0.0);
    }

    @Test
    public void wheelReactionTorqueUsesGripLimitedLongitudinalForce() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        for (FourWheelSolver.WheelInput wheel : input) {
            wheel.slipRatio = 1.0;
            wheel.surfaceGrip = 0.1;
        }
        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1200.0, 1.0 / 60.0);
        for (FourWheelSolver.WheelResult wheel : result.wheels) {
            // At 10% grip, tire reaction torque is bounded by mu * Fz * radius.
            assertTrue(Math.abs(wheel.wheelAngularAccelerationRadps2) < 100.0);
        }
    }

    @Test
    public void airborneWheelStillIntegratesDriveBrakeAndRotation() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].inContact = false;
        input[0].wheelAngularVelocityRadps = 10.0;
        config[0].driveTorqueNm = 12.0;
        config[0].brakeTorqueNm = 2.0;
        config[0].wheelInertiaKgM2 = 2.0;

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1000.0, 0.1);

        // Net torque is 10 N m, giving +5 rad/s^2 for 0.1 s.
        assertEquals(5.0, result.wheels[0].wheelAngularAccelerationRadps2, 0.0);
        assertEquals(10.5, result.wheels[0].wheelAngularVelocityRadps, 1.0e-12);
        assertEquals(1.025, result.wheels[0].wheelAngularDisplacementRad, 1.0e-12);
        assertEquals(0.0, result.wheels[0].normalLoadN, 0.0);
        assertEquals(1000.0 * 9.80665, result.totalNormalLoadN, 1.0e-6);
        for (int i = 1; i < 4; i++) {
            assertEquals(1000.0 * 9.80665 / 3.0,
                    result.wheels[i].normalLoadN, 1.0e-6);
        }
        assertEquals(0.0, result.forceXNewtons, 0.0);
    }

    @Test
    public void twoContactPatchesCarryTheSupportedChassisLoad() {
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].inContact = false;
        input[1].inContact = false;
        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(configs(), input, 900.0, 1.0 / 60.0);
        assertEquals(900.0 * 9.80665, result.totalNormalLoadN, 1.0e-6);
        assertEquals(0.0, result.wheels[0].normalLoadN, 0.0);
        assertEquals(0.0, result.wheels[1].normalLoadN, 0.0);
        assertEquals(900.0 * 9.80665 / 2.0, result.wheels[2].normalLoadN, 1.0e-6);
        assertEquals(900.0 * 9.80665 / 2.0, result.wheels[3].normalLoadN, 1.0e-6);
    }

    @Test
    public void contactingWheelUsesGripLimitedRoadReactionInSpinIntegration() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].wheelAngularVelocityRadps = 4.0;
        input[0].slipRatio = 1.0;
        input[0].surfaceGrip = 0.1;
        config[0].driveTorqueNm = 0.0;
        config[0].wheelInertiaKgM2 = 1.0;

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1200.0, 0.02);

        assertTrue(result.wheels[0].wheelAngularAccelerationRadps2 < 0.0);
        assertEquals(4.0 + result.wheels[0].wheelAngularAccelerationRadps2 * 0.02,
                result.wheels[0].wheelAngularVelocityRadps, 1.0e-12);
        assertEquals((4.0 + result.wheels[0].wheelAngularVelocityRadps) * 0.01,
                result.wheels[0].wheelAngularDisplacementRad, 1.0e-12);
    }

    @Test
    public void largeFiniteWheelSpeedDoesNotOverflowMeanAngularVelocity() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].inContact = false;
        input[0].wheelAngularVelocityRadps = Double.MAX_VALUE;

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1000.0, 0.01);

        assertEquals(Double.MAX_VALUE, result.wheels[0].wheelAngularVelocityRadps, 0.0);
        assertTrue(Double.isFinite(result.wheels[0].wheelAngularDisplacementRad));
    }

    @Test
    public void nonFiniteSlipInputsDoNotPoisonTheSolver() {
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].slipRatio = Double.NaN;
        input[0].slipAngleRad = Double.POSITIVE_INFINITY;
        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(configs(), input, 1000.0, 1.0 / 60.0);
        assertTrue(Double.isFinite(result.forceXNewtons));
        assertTrue(Double.isFinite(result.forceYNewtons));
        assertTrue(Double.isFinite(result.yawMomentNm));
    }

    @Test
    public void nonFiniteWheelConfigurationDoesNotPoisonForcesOrMoments() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        config[0].steerAngleRad = Double.NaN;
        config[0].longitudinalStiffnessN = Double.NaN;
        config[0].corneringStiffnessN = Double.POSITIVE_INFINITY;
        config[0].springRateNpm = Double.NaN;
        config[0].damperRateNspm = Double.POSITIVE_INFINITY;
        config[0].brakeTorqueNm = Double.NaN;
        input[0].slipRatio = 0.5;
        input[0].slipAngleRad = 0.2;
        input[0].compressionM = 0.1;
        input[0].compressionVelocityMps = 0.5;

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
        assertTrue(Double.isFinite(result.forceXNewtons));
        assertTrue(Double.isFinite(result.forceYNewtons));
        assertTrue(Double.isFinite(result.yawMomentNm));
        assertTrue(Double.isFinite(result.totalNormalLoadN));
        for (FourWheelSolver.WheelResult wheel : result.wheels) {
            assertTrue(Double.isFinite(wheel.normalLoadN));
            assertTrue(Double.isFinite(wheel.longitudinalForceN));
            assertTrue(Double.isFinite(wheel.lateralForceN));
            assertTrue(Double.isFinite(wheel.suspensionForceN));
            assertTrue(Double.isFinite(wheel.wheelAngularAccelerationRadps2));
        }
    }

    @Test
    public void measuredSuspensionTravelFeedsSpringAndDamperLoad() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        SuspensionKinematics suspension = new SuspensionKinematics();
        suspension.update(0.60, 0.56, 0.20, 0.10, 0.02);
        SuspensionKinematics.Result measured =
                suspension.update(0.60, 0.52, 0.20, 0.10, 0.02);
        for (FourWheelSolver.WheelInput wheel : input) {
            wheel.applySuspensionKinematics(measured);
        }

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1200.0, 1.0 / 60.0);
        double expectedSpring = config[0].springRateNpm * 0.08;
        double expectedDamper = config[0].damperRateNspm * 2.0;
        assertEquals(1200.0 * 9.80665 / 4.0 + expectedSpring + expectedDamper,
                result.wheels[0].normalLoadN, 1.0e-6);
    }

    @Test
    public void solverIntegratesProgressiveBumpStopAndAsymmetricReboundDamping() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        config[0].springRateNpm = 30000.0;
        config[0].damperRateNspm = 4000.0;
        config[0].reboundDamperRateNspm = 2500.0;
        config[0].bumpStopStartM = 0.24;
        config[0].bumpStopRateNpm = 120000.0;
        input[0].compressionM = 0.28;
        input[0].compressionVelocityMps = 0.5;

        FourWheelSolver.AxleResult compressed =
                FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
        assertEquals(8400.0, compressed.wheels[0].springForceN, 1.0e-9);
        assertEquals(2000.0, compressed.wheels[0].dampingForceN, 1.0e-9);
        assertEquals(4800.0, compressed.wheels[0].bumpStopForceN, 1.0e-9);
        assertEquals(15200.0, compressed.wheels[0].suspensionForceN, 1.0e-9);

        input[0].compressionVelocityMps = -0.5;
        FourWheelSolver.AxleResult rebound =
                FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
        assertEquals(-1250.0, rebound.wheels[0].dampingForceN, 1.0e-9);
        assertTrue(rebound.wheels[0].suspensionForceN < compressed.wheels[0].suspensionForceN);
    }

    @Test
    public void calibratedStaticRideSagDoesNotCountVehicleWeightTwice() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        for (int i = 0; i < 4; i++) {
            config[i].springRateNpm = 30000.0;
            config[i].staticRideCompressionM = 0.10;
            input[i].compressionM = 0.10;
        }

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1200.0, 1.0 / 60.0);

        assertEquals(1200.0 * 9.80665, result.totalNormalLoadN, 1.0e-6);
        for (FourWheelSolver.WheelResult wheel : result.wheels) {
            assertEquals(1200.0 * 9.80665 / 4.0, wheel.normalLoadN, 1.0e-6);
            assertEquals(3000.0, wheel.springForceN, 1.0e-9);
        }
    }

    @Test
    public void compressionAboveStaticSagAddsOnlyIncrementalWheelLoad() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        for (int i = 0; i < 4; i++) {
            config[i].springRateNpm = 30000.0;
            config[i].staticRideCompressionM = 0.10;
            input[i].compressionM = 0.15;
        }

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);

        double expectedPerWheel = 1000.0 * 9.80665 / 4.0 + 1500.0;
        assertEquals(expectedPerWheel * 4.0, result.totalNormalLoadN, 1.0e-6);
        for (FourWheelSolver.WheelResult wheel : result.wheels) {
            assertEquals(expectedPerWheel, wheel.normalLoadN, 1.0e-6);
        }
    }

    @Test
    public void antiRollBarTransfersLoadBetweenWheelsWithoutAddingNetSupport() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        config[0].springRateNpm = 0.0;
        config[1].springRateNpm = 0.0;
        config[0].antiRollBarRateNpm = 10000.0;
        config[1].antiRollBarRateNpm = 10000.0;
        input[0].compressionM = 0.10;
        input[1].compressionM = 0.0;

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);

        assertEquals(1000.0, result.wheels[0].antiRollForceN, 1.0e-9);
        assertEquals(-1000.0, result.wheels[1].antiRollForceN, 1.0e-9);
        assertEquals(0.0, result.wheels[0].antiRollForceN
                + result.wheels[1].antiRollForceN, 1.0e-9);
        assertEquals(1000.0 * 9.80665, result.totalNormalLoadN, 1.0e-6);
        assertEquals(1000.0 * 9.80665 / 4.0 + 1000.0,
                result.wheels[0].normalLoadN, 1.0e-6);
        assertEquals(1000.0 * 9.80665 / 4.0 - 1000.0,
                result.wheels[1].normalLoadN, 1.0e-6);
    }

    @Test
    public void tireEffectiveGripFallsAsVerticalLoadRises() {
        TireForceModel.Result light = TireForceModel.calculate(1.0e8, 1.0,
                1.0e8, 0.0, 1.0, 1000.0, 2500.0, 0.10);
        TireForceModel.Result heavy = TireForceModel.calculate(1.0e8, 1.0,
                1.0e8, 0.0, 1.0, 5000.0, 2500.0, 0.10);

        assertTrue(light.frictionLimitN / 1000.0 > heavy.frictionLimitN / 5000.0);
        assertTrue(light.frictionLimitN <= 1150.0);
        assertTrue(heavy.frictionLimitN >= 3250.0);
    }

    @Test
    public void fourWheelSolverUsesPerWheelLoadSensitiveTireCalibration() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        for (int i = 0; i < 4; i++) {
            config[i].longitudinalStiffnessN = 1.0e8;
            config[i].corneringStiffnessN = 1.0e8;
            config[i].tireReferenceLoadN = 2000.0;
            config[i].tireLoadSensitivityExponent = 0.12;
            input[i].slipRatio = 1.0;
        }
        input[0].surfaceGrip = 0.8;
        input[1].surfaceGrip = 0.8;
        config[0].springRateNpm = 0.0;
        config[1].springRateNpm = 0.0;
        input[0].compressionM = 0.0;
        input[1].compressionM = 0.0;

        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
        assertEquals(0.8 * result.wheels[0].normalLoadN
                * Math.pow(2000.0 / result.wheels[0].normalLoadN, 0.12),
                result.wheels[0].longitudinalForceN, 2.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void solverInputRejectsMissingSuspensionMeasurement() {
        new FourWheelSolver.WheelInput().applySuspensionKinematics(null);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsWrongWheelCount() {
        FourWheelSolver.solve(new FourWheelSolver.WheelConfig[2],
                new FourWheelSolver.WheelInput[2], 1000.0, 1.0 / 60.0);
    }

    @Test
    public void rejectsOverflowingSpringAndDamperProducts() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        config[0].springRateNpm = Double.MAX_VALUE;
        config[0].maxCompressionM = 2.0;
        input[0].compressionM = 2.0;
        try {
            FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
            fail("Expected an unrepresentable spring force to be rejected");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("spring force"));
        }

        config = configs();
        input = contacts();
        config[0].damperRateNspm = Double.MAX_VALUE;
        input[0].compressionVelocityMps = 2.0;
        try {
            FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
            fail("Expected an unrepresentable damper force to be rejected");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("damper force"));
        }
    }

    @Test
    public void extremeFiniteTireStiffnessRemainsBoundedByProgressiveGripLimit() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        config[0].longitudinalStiffnessN = Double.MAX_VALUE;
        config[0].corneringStiffnessN = Double.MAX_VALUE;
        input[0].slipRatio = 1.0;
        input[0].slipAngleRad = 0.5;
        FourWheelSolver.AxleResult result =
                FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
        double force = Math.hypot(result.wheels[0].longitudinalForceN,
                result.wheels[0].lateralForceN);
        assertTrue(Double.isFinite(force));
        assertTrue(force <= result.wheels[0].normalLoadN + 1.0e-8);
    }

    @Test
    public void rejectsOverflowingChassisMomentAndAggregateLoad() {
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        config[0].xM = Double.MAX_VALUE;
        config[0].longitudinalStiffnessN = 0.0;
        config[0].corneringStiffnessN = 1.0e308;
        input[0].slipAngleRad = 0.5;
        try {
            FourWheelSolver.solve(config, input, (Double.MAX_VALUE / 9.80665) * 0.9, 1.0 / 60.0);
            fail("Expected an unrepresentable wheel yaw moment to be rejected");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("wheel yaw moment"));
        }

        config = configs();
        input = contacts();
        for (int i = 0; i < 4; i++) {
            config[i].springRateNpm = Double.MAX_VALUE;
            input[i].compressionM = 0.30;
        }
        try {
            FourWheelSolver.solve(config, input, 1000.0, 1.0 / 60.0);
            fail("Expected an unrepresentable aggregate normal load to be rejected");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("total normal load"));
        }
    }
}
