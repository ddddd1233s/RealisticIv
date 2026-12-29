package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class FourWheelVehicleProfileTest {
    private FourWheelSolver.WheelConfig[] wheels() {
        FourWheelSolver.WheelConfig[] result = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelConfig();
            result[i].xM = i < 2 ? 1.3 : -1.3;
            result[i].yM = (i % 2 == 0) ? 0.78 : -0.78;
            result[i].springRateNpm = 30000 + i * 1000;
            result[i].wheelRadiusM = 0.31 + i * 0.01;
            result[i].wheelInertiaKgM2 = 1.1 + i * 0.1;
            result[i].driveTorqueNm = 1000 + i;
            result[i].steerAngleRad = 0.2;
        }
        return result;
    }

    @Test
    public void profileIsDetachedAndAppliesOnlyStaticPhysicalCalibration() {
        FourWheelSolver.WheelConfig[] source = wheels();
        FourWheelVehicleProfile profile = new FourWheelVehicleProfile(1325, 2100, source);
        source[0].springRateNpm = 1;
        FourWheelSolver.WheelConfig[] copy = profile.copyWheelConfigs();
        copy[0].wheelRadiusM = 1.9;
        assertEquals(30000, profile.copyWheelConfigs()[0].springRateNpm, 0.0);
        assertEquals(0.31, profile.copyWheelConfigs()[0].wheelRadiusM, 0.0);

        VehicleState state = new VehicleState();
        FourWheelSolver.WheelConfig[] target = wheels();
        profile.applyTo(state, target);
        assertEquals(1325, state.massKg, 0.0);
        assertEquals(650.0, profile.copyAttitudeConfig().rollInertiaKgM2, 0.0);
        assertEquals(2100, state.yawInertia, 0.0);
        assertEquals(30000, target[0].springRateNpm, 0.0);
        assertEquals(0.31, target[0].wheelRadiusM, 0.0);
        assertEquals(1000, target[0].driveTorqueNm, 0.0);
        assertEquals(0.2, target[0].steerAngleRad, 0.0);
    }

    @Test
    public void sprungBodyAttitudeCalibrationIsDefensivelyCopied() {
        FourWheelSolver.WheelConfig[] wheelConfigs = wheels();
        ChassisAttitudeModel.Config attitude = new ChassisAttitudeModel.Config();
        attitude.rollInertiaKgM2 = 910.0;
        attitude.pitchInertiaKgM2 = 2100.0;
        attitude.rollDampingNms = 2400.0;
        attitude.maxRollRad = 0.28;
        FourWheelVehicleProfile profile =
                new FourWheelVehicleProfile(1300.0, 1700.0, wheelConfigs, attitude);
        attitude.rollInertiaKgM2 = 1.0;
        ChassisAttitudeModel.Config copy = profile.copyAttitudeConfig();
        assertEquals(910.0, copy.rollInertiaKgM2, 0.0);
        assertEquals(2100.0, copy.pitchInertiaKgM2, 0.0);
        assertEquals(2400.0, copy.rollDampingNms, 0.0);
        copy.rollInertiaKgM2 = 2.0;
        assertEquals(910.0, profile.copyAttitudeConfig().rollInertiaKgM2, 0.0);
    }

    @Test
    public void rejectsInvalidProfileWithoutProducingPartialCalibration() {
        FourWheelSolver.WheelConfig[] invalid = wheels();
        invalid[3].wheelInertiaKgM2 = Double.NaN;
        try {
            new FourWheelVehicleProfile(1200, 1800, invalid);
            fail("Expected invalid wheel calibration");
        } catch (IllegalArgumentException expected) { }
        try {
            new FourWheelVehicleProfile(0, 1800, wheels());
            fail("Expected invalid sprung mass");
        } catch (IllegalArgumentException expected) { }
    }

    @Test
    public void applyValidatesAllTargetsBeforeMutatingState() {
        FourWheelVehicleProfile profile = new FourWheelVehicleProfile(1300, 2000, wheels());
        VehicleState state = new VehicleState();
        state.massKg = 999;
        FourWheelSolver.WheelConfig[] target = wheels();
        target[0].springRateNpm = 777;
        target[3] = null;
        try {
            profile.applyTo(state, target);
            fail("Expected invalid target");
        } catch (IllegalArgumentException expected) {
            assertEquals(999, state.massKg, 0.0);
            assertEquals(777, target[0].springRateNpm, 0.0);
        }
    }
}
