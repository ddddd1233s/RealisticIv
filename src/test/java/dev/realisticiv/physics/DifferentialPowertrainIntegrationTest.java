package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class DifferentialPowertrainIntegrationTest {
    private PowertrainTorqueDistributor.TorqueCurve curve() {
        return new PowertrainTorqueDistributor.TorqueCurve(new PowertrainTorqueDistributor.TorquePoint[] {
            new PowertrainTorqueDistributor.TorquePoint(1000, 100),
            new PowertrainTorqueDistributor.TorquePoint(3000, 200)
        });
    }

    private PowertrainTorqueDistributor.EngineInput input(boolean[] driven,
            PowertrainTorqueDistributor.DifferentialSetup setup, int direction) {
        return new PowertrainTorqueDistributor.EngineInput(curve(), 3000, 1,
                1, 5, 1, direction, true, driven, setup);
    }

    @Test
    public void rearLsdUsesWheelTractionCapacityDuringEngineTorqueDistribution() {
        PowertrainTorqueDistributor.DifferentialSetup setup =
            new PowertrainTorqueDistributor.DifferentialSetup(
                new double[] {0, 0, 100, 500}, 1, 0, 3, 0, 0.5, 1, 0);
        PowertrainTorqueDistributor.Result result = PowertrainTorqueDistributor.calculate(
            new PowertrainTorqueDistributor.EngineInput[] {
                input(new boolean[] {false, false, true, true}, setup, 1)
            });
        assertArrayEquals(new double[] {0, 0, 100, 300}, result.wheelDriveTorqueNm, 1e-9);
        assertEquals(400, result.wheelDriveTorqueNm[2] + result.wheelDriveTorqueNm[3], 1e-9);
    }

    @Test
    public void awdCenterAndAxleDifferentialsComposeWithoutExceedingTireLimits() {
        PowertrainTorqueDistributor.DifferentialSetup setup =
            new PowertrainTorqueDistributor.DifferentialSetup(
                new double[] {100, 100, 500, 500}, 1, 0, 1, 0, 0.5, 3, 0);
        PowertrainTorqueDistributor.Result result = PowertrainTorqueDistributor.calculate(
            new PowertrainTorqueDistributor.EngineInput[] {
                input(new boolean[] {true, true, true, true}, setup, 1)
            });
        assertEquals(200, result.wheelDriveTorqueNm[0] + result.wheelDriveTorqueNm[1], 1e-9);
        assertEquals(600, result.wheelDriveTorqueNm[2] + result.wheelDriveTorqueNm[3], 1e-9);
        assertTrue(result.wheelDriveTorqueNm[0] <= 100);
        assertTrue(result.wheelDriveTorqueNm[1] <= 100);
        assertTrue(result.wheelDriveTorqueNm[2] <= 500);
        assertTrue(result.wheelDriveTorqueNm[3] <= 500);
    }

    @Test
    public void tractionLimitedAllocationPreservesReverseSign() {
        PowertrainTorqueDistributor.DifferentialSetup setup =
            new PowertrainTorqueDistributor.DifferentialSetup(
                new double[] {0, 0, 100, 500}, 1, 0, 3, 0, 0.5, 1, 0);
        PowertrainTorqueDistributor.Result result = PowertrainTorqueDistributor.calculate(
            new PowertrainTorqueDistributor.EngineInput[] {
                input(new boolean[] {false, false, true, true}, setup, -1)
            });
        assertArrayEquals(new double[] {0, 0, -100, -300}, result.wheelDriveTorqueNm, 1e-9);
    }

    @Test
    public void singleDrivenCornerIsLimitedByItsOwnTireCapacity() {
        PowertrainTorqueDistributor.DifferentialSetup setup =
            new PowertrainTorqueDistributor.DifferentialSetup(
                new double[] {120, 0, 0, 0}, 2, 0, 2, 0, 0.5, 2, 0);
        PowertrainTorqueDistributor.Result result = PowertrainTorqueDistributor.calculate(
            new PowertrainTorqueDistributor.EngineInput[] {
                input(new boolean[] {true, false, false, false}, setup, 1)
            });
        assertArrayEquals(new double[] {120, 0, 0, 0}, result.wheelDriveTorqueNm, 1e-9);
    }
}
