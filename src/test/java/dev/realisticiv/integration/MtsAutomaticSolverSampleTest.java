package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.FourWheelVehicleProfile;
import dev.realisticiv.physics.VehicleState;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsAutomaticSolverSampleTest {
    private FourWheelSolver.WheelConfig[] configs() {
        FourWheelSolver.WheelConfig[] result = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelConfig();
            result[i].xM = i < 2 ? 1.1 : -1.1;
            result[i].yM = i % 2 == 0 ? 0.7 : -0.7;
            result[i].wheelRadiusM = 0.31;
            result[i].wheelInertiaKgM2 = 1.2;
            result[i].longitudinalStiffnessN = 90000;
            result[i].corneringStiffnessN = 70000;
            result[i].springRateNpm = 30000;
            result[i].maxCompressionM = 0.2;
        }
        return result;
    }

    private FourWheelSolver.WheelInput[] inputs() {
        FourWheelSolver.WheelInput[] result = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelInput();
            result[i].inContact = true;
            result[i].surfaceGrip = 0.0;
        }
        return result;
    }

    @Test
    public void automaticallyPublishesProfiledFourCornerSampleWithCalibratedSteering() {
        Object vehicle = new Object();
        FourWheelVehicleProfile profile = new FourWheelVehicleProfile(
                1320, 2100, configs());
        VehicleState chassis = new VehicleState();
        chassis.massKg = 1320;
        chassis.vz = 4.0;
        double[] steering = {0.18, 0.18, 0.0, 0.0};
        FourWheelSolver.WheelInput[] inputs = inputs();

        assertTrue(MtsAutomaticSolverSample.submit(
                vehicle, 77, chassis, inputs, profile, steering));
        assertEquals("Builder must not mutate the live MTS chassis snapshot",
                0.0, chassis.steering, 0.0);
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 77, null));
        MtsFourWheelSolverRuntime.Result result =
                MtsFourWheelSolverRuntime.getLatest(vehicle);
        assertNotNull(result);
        assertEquals(1320.0, result.predictedState.massKg, 0.0);
        assertEquals(0.18, result.predictedState.steering, 1.0e-12);
        assertFalse("Unmeasured tire state must not authorize ground replacement",
                result.groundReplacementReady);
    }

    @Test
    public void refusesMissingOrInvalidSteeringCalibration() {
        Object vehicle = new Object();
        FourWheelVehicleProfile profile = new FourWheelVehicleProfile(
                1320, 2100, configs());
        VehicleState chassis = new VehicleState();
        assertFalse(MtsAutomaticSolverSample.submit(
                vehicle, 78, chassis, inputs(), profile, null));
        assertFalse(MtsAutomaticSolverSample.submit(
                vehicle, 78, chassis, inputs(), profile,
                new double[] {0, 0, Double.NaN, 0}));
        assertNull(MtsFourWheelSolverRuntime.getLatest(vehicle));
    }

    @Test
    public void refusesIncompleteFourWheelTelemetry() {
        Object vehicle = new Object();
        FourWheelVehicleProfile profile = new FourWheelVehicleProfile(
                1320, 2100, configs());
        FourWheelSolver.WheelInput[] incomplete = inputs();
        incomplete[3] = null;
        assertFalse(MtsAutomaticSolverSample.submit(vehicle, 79,
                new VehicleState(), incomplete, profile, new double[] {0, 0, 0, 0}));
        assertNull(MtsFourWheelSolverRuntime.getLatest(vehicle));
    }
}
