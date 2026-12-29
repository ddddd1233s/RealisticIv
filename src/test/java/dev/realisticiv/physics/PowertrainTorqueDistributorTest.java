package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class PowertrainTorqueDistributorTest {
    private PowertrainTorqueDistributor.TorqueCurve curve() {
        return new PowertrainTorqueDistributor.TorqueCurve(
                new PowertrainTorqueDistributor.TorquePoint[] {
                    new PowertrainTorqueDistributor.TorquePoint(1000, 100),
                    new PowertrainTorqueDistributor.TorquePoint(3000, 200),
                    new PowertrainTorqueDistributor.TorquePoint(5000, 150)
                });
    }

    private PowertrainTorqueDistributor.EngineInput engine(
            boolean[] driven, int direction, boolean running, double throttle,
            double gear, double finalDrive, double efficiency) {
        return new PowertrainTorqueDistributor.EngineInput(curve(), 3000, throttle,
                gear, finalDrive, efficiency, direction, running, driven);
    }

    @Test
    public void interpolatesTorqueCurveAndClampsAtEndpoints() {
        PowertrainTorqueDistributor.TorqueCurve curve = curve();
        assertEquals(100, curve.torqueAt(500), 0);
        assertEquals(150, curve.torqueAt(2000), 1.0e-12);
        assertEquals(175, curve.torqueAt(4000), 1.0e-12);
        assertEquals(150, curve.torqueAt(6000), 0);
    }

    @Test
    public void distributesFrontWheelDriveTorqueOnlyToFrontCorners() {
        PowertrainTorqueDistributor.Result result = PowertrainTorqueDistributor.calculate(
                new PowertrainTorqueDistributor.EngineInput[] {
                    engine(new boolean[] {true, true, false, false}, 1, true,
                            1.0, 3.0, 4.0, 0.9)
                });
        assertArrayEquals(new double[] {1080, 1080, 0, 0}, result.wheelDriveTorqueNm, 1.0e-9);
        assertEquals(200, result.engineCrankTorqueNm[0], 0);
        assertEquals(2160, result.engineOutputTorqueNm[0], 0);
    }

    @Test
    public void distributesRearWheelDriveAndAllWheelDriveCorrectly() {
        PowertrainTorqueDistributor.Result rear = PowertrainTorqueDistributor.calculate(
                new PowertrainTorqueDistributor.EngineInput[] {
                    engine(new boolean[] {false, false, true, true}, 1, true,
                            1.0, 2.0, 3.0, 1.0)
                });
        assertArrayEquals(new double[] {0, 0, 600, 600}, rear.wheelDriveTorqueNm, 1.0e-9);

        PowertrainTorqueDistributor.Result all = PowertrainTorqueDistributor.calculate(
                new PowertrainTorqueDistributor.EngineInput[] {
                    engine(new boolean[] {true, true, true, true}, 1, true,
                            1.0, 2.0, 3.0, 1.0)
                });
        assertArrayEquals(new double[] {300, 300, 300, 300}, all.wheelDriveTorqueNm, 1.0e-9);
    }

    @Test
    public void reverseGearProducesNegativeWheelTorque() {
        PowertrainTorqueDistributor.Result result = PowertrainTorqueDistributor.calculate(
                new PowertrainTorqueDistributor.EngineInput[] {
                    engine(new boolean[] {false, false, true, true}, -1, true,
                            0.5, 2.0, 3.0, 1.0)
                });
        assertArrayEquals(new double[] {0, 0, -300, -300}, result.wheelDriveTorqueNm, 1.0e-9);
    }

    @Test
    public void combinesMultipleEnginesWithoutLosingTheirWheelMappings() {
        PowertrainTorqueDistributor.Result result = PowertrainTorqueDistributor.calculate(
                new PowertrainTorqueDistributor.EngineInput[] {
                    engine(new boolean[] {true, true, false, false}, 1, true,
                            1.0, 2.0, 3.0, 1.0),
                    engine(new boolean[] {false, false, true, true}, 1, true,
                            0.5, 2.0, 3.0, 1.0)
                });
        assertArrayEquals(new double[] {600, 600, 300, 300}, result.wheelDriveTorqueNm, 1.0e-9);
    }

    @Test
    public void stoppedEngineNeutralAndNoDrivenWheelsProduceNoTorque() {
        PowertrainTorqueDistributor.Result stopped = PowertrainTorqueDistributor.calculate(
                new PowertrainTorqueDistributor.EngineInput[] {
                    engine(new boolean[] {true, true, true, true}, 1, false,
                            1.0, 3.0, 4.0, 1.0)
                });
        assertArrayEquals(new double[4], stopped.wheelDriveTorqueNm, 0);

        PowertrainTorqueDistributor.Result neutral = PowertrainTorqueDistributor.calculate(
                new PowertrainTorqueDistributor.EngineInput[] {
                    engine(new boolean[] {true, true, true, true}, 0, true,
                            1.0, 3.0, 4.0, 1.0)
                });
        assertArrayEquals(new double[4], neutral.wheelDriveTorqueNm, 0);
    }

    @Test
    public void appliesFourWheelTorqueOutputsToSolverConfigs() {
        FourWheelSolver.WheelConfig[] wheels = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) {
            wheels[i] = new FourWheelSolver.WheelConfig();
            wheels[i].driveTorqueNm = -7;
        }
        PowertrainTorqueDistributor.Result result = PowertrainTorqueDistributor.calculate(
                new PowertrainTorqueDistributor.EngineInput[] {
                    engine(new boolean[] {true, false, false, true}, 1, true,
                            1.0, 2.0, 2.0, 1.0)
                });
        result.applyTo(wheels);
        assertEquals(400, wheels[0].driveTorqueNm, 0);
        assertEquals(0, wheels[1].driveTorqueNm, 0);
        assertEquals(0, wheels[2].driveTorqueNm, 0);
        assertEquals(400, wheels[3].driveTorqueNm, 0);
    }

    @Test
    public void rejectsInvalidCurveAndNonFiniteInputs() {
        try {
            new PowertrainTorqueDistributor.TorqueCurve(
                    new PowertrainTorqueDistributor.TorquePoint[] {
                        new PowertrainTorqueDistributor.TorquePoint(2000, 100),
                        new PowertrainTorqueDistributor.TorquePoint(1000, 120)
                    });
            fail("Expected RPM order validation");
        } catch (IllegalArgumentException expected) { }

        try {
            new PowertrainTorqueDistributor.EngineInput(curve(), Double.NaN, 1,
                    2, 3, 1, 1, true, new boolean[] {true, true, true, true});
            fail("Expected invalid RPM rejection");
        } catch (IllegalArgumentException expected) { }
    }

    @Test
    public void rejectsTorqueOverflowInsteadOfPublishingPartialResult() {
        PowertrainTorqueDistributor.TorqueCurve huge =
                new PowertrainTorqueDistributor.TorqueCurve(
                    new PowertrainTorqueDistributor.TorquePoint[] {
                        new PowertrainTorqueDistributor.TorquePoint(1000, Double.MAX_VALUE),
                        new PowertrainTorqueDistributor.TorquePoint(2000, Double.MAX_VALUE)
                    });
        PowertrainTorqueDistributor.EngineInput input =
                new PowertrainTorqueDistributor.EngineInput(huge, 1500, 1.0,
                        Double.MAX_VALUE, 2.0, 1.0, 1, true,
                        new boolean[] {true, true, true, true});
        try {
            PowertrainTorqueDistributor.calculate(
                    new PowertrainTorqueDistributor.EngineInput[] {input});
            fail("Expected torque overflow rejection");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("gearbox torque"));
        }
    }
}
