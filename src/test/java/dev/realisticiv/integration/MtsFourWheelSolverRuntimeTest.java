package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.ChassisAttitudeModel;
import dev.realisticiv.physics.FourWheelVehicleProfile;
import dev.realisticiv.physics.FourWheelContactSample;
import dev.realisticiv.physics.FourWheelSuspensionKinematics;
import dev.realisticiv.physics.PowertrainTorqueDistributor;
import dev.realisticiv.physics.VehicleState;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsFourWheelSolverRuntimeTest {
    private Object vehicle() { return new Object(); }

    private static final class LayoutWheel { }
    private static final class LayoutBox {
        private final Object wheel;
        LayoutBox(Object wheel) { this.wheel = wheel; }
        public java.util.List<Object> getGroundDevices() {
            return java.util.Collections.<Object>singletonList(wheel);
        }
    }
    private static final class LayoutCollective {
        public LayoutBox frontLeftGDB, frontRightGDB, rearLeftGDB, rearRightGDB;
        LayoutCollective(Object fl, Object fr, Object rl, Object rr) {
            frontLeftGDB = new LayoutBox(fl); frontRightGDB = new LayoutBox(fr);
            rearLeftGDB = new LayoutBox(rl); rearRightGDB = new LayoutBox(rr);
        }
    }
    private static final class LayoutEngine {
        public java.util.List<Object> drivenWheels;
        LayoutEngine(Object... wheels) { drivenWheels = java.util.Arrays.<Object>asList(wheels); }
    }
    private static final class LayoutVehicle {
        public java.util.List<Object> engines = new java.util.ArrayList<Object>();
        public LayoutCollective groundDeviceCollective;
        LayoutVehicle(Object fl, Object fr, Object rl, Object rr) {
            groundDeviceCollective = new LayoutCollective(fl, fr, rl, rr);
        }
    }

    private FourWheelSolver.WheelConfig[] configs() {
        FourWheelSolver.WheelConfig[] result = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelConfig();
            result[i].xM = i < 2 ? 1.2 : -1.2;
            result[i].yM = (i % 2 == 0) ? 0.75 : -0.75;
        }
        return result;
    }

    private FourWheelSolver.WheelInput[] inputs() {
        FourWheelSolver.WheelInput[] result = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelInput();
            result[i].inContact = true;
            result[i].surfaceGrip = 1.0;
            result[i].slipRatio = 0.0;
            result[i].slipAngleRad = 0.02;
            result[i].hasMeasuredSuspensionState = true;
            result[i].hasMeasuredSlipState = true;
            result[i].hasCalibratedSurfaceGrip = true;
            result[i].hasIndependentWheelSpinState = true;
        }
        return result;
    }

    @Test
    public void runtimeResultBuildsDifferentialSetupFromSameTickMeasuredWheelLoads() {
        Object vehicle = vehicle();
        LayoutWheel fl = new LayoutWheel(), fr = new LayoutWheel();
        LayoutWheel rl = new LayoutWheel(), rr = new LayoutWheel();
        LayoutVehicle mts = new LayoutVehicle(fl, fr, rl, rr);
        mts.engines.add(new LayoutEngine(rl, rr));
        MtsDrivetrainLayoutReader.Snapshot topology = MtsDrivetrainLayoutReader.read(mts);
        assertNotNull(topology);
        VehicleState state = new VehicleState();
        state.massKg = 1200.0;
        FourWheelSolver.WheelConfig[] wheelConfigs = configs();
        FourWheelSolver.WheelInput[] wheelInputs = inputs();
        for (FourWheelSolver.WheelConfig config : wheelConfigs) config.wheelRadiusM = 0.32;
        MtsFourWheelSolverRuntime.submitSample(vehicle, 71, state, wheelConfigs, wheelInputs);
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 71, null));
        MtsFourWheelSolverRuntime.Result result = MtsFourWheelSolverRuntime.getLatest(vehicle);
        PowertrainTorqueDistributor.DifferentialSetup setup =
                result.createDifferentialSetup(topology.engines[0],
                        1.5, 12.0, 2.0, 18.0, 0.4, 1.8, 20.0);
        assertNotNull(setup);
        assertEquals(0.0, setup.wheelCapacityNm[0], 0.0);
        assertEquals(0.0, setup.wheelCapacityNm[1], 0.0);
        assertTrue(setup.wheelCapacityNm[2] > 0.0);
        assertTrue(setup.wheelCapacityNm[3] > 0.0);
    }

    @Test
    public void completeCurrentTickSampleExecutesSolverAndReturnsDetachedResult() {
        Object vehicle = vehicle();
        VehicleState state = new VehicleState();
        state.massKg = 1200;
        FourWheelSolver.WheelConfig[] configs = configs();
        FourWheelSolver.WheelInput[] inputs = inputs();
        MtsFourWheelSolverRuntime.submitSample(vehicle, 42, state, configs, inputs);
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 42, null));
        MtsFourWheelSolverRuntime.Result result = MtsFourWheelSolverRuntime.getLatest(vehicle);
        assertNotNull(result);
        assertEquals(42, result.tick);
        assertTrue(result.axle.totalNormalLoadN > 0.0);
        assertFalse("Unprofiled solver data must never suppress stock MTS physics", result.groundReplacementReady);
        assertEquals("vehicle profile is not calibrated", result.groundReplacementBlockReason);
        assertNotNull(result.vertical);
        assertNotNull(result.attitude);
        assertFalse(result.vertical.airborne);
        assertEquals(0.0, result.vertical.verticalAccelerationMps2, 1.0e-8);
        result.predictedState.vx = 99999;
        result.axle.wheels[0].normalLoadN = -1;
        MtsFourWheelSolverRuntime.Result detached = MtsFourWheelSolverRuntime.getLatest(vehicle);
        assertNotEquals(99999, detached.predictedState.vx, 0.0);
        assertTrue(detached.axle.wheels[0].normalLoadN >= 0.0);
    }

    @Test
    public void vehicleProfileIsAppliedToTheActualSolverTransaction() {
        Object vehicle = vehicle();
        FourWheelSolver.WheelConfig[] calibrated = configs();
        for (FourWheelSolver.WheelConfig config : calibrated) {
            config.springRateNpm = 42000.0;
            config.wheelRadiusM = 0.29;
            config.wheelInertiaKgM2 = 1.35;
        }
        FourWheelVehicleProfile profile =
                new FourWheelVehicleProfile(1450.0, 2450.0, calibrated);
        VehicleState submitted = new VehicleState();
        submitted.massKg = 500.0;
        submitted.yawInertia = 500.0;
        FourWheelSolver.WheelConfig[] liveConfigs = configs();
        MtsFourWheelSolverRuntime.submitSample(
                vehicle, 43, submitted, liveConfigs, inputs(), profile);
        assertEquals(500.0, submitted.massKg, 0.0);
        assertEquals(35000.0, liveConfigs[0].springRateNpm, 0.0);
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 43, null));
        MtsFourWheelSolverRuntime.Result result = MtsFourWheelSolverRuntime.getLatest(vehicle);
        assertNotNull(result);
        assertTrue("Profiled four-corner tire samples should pass the writeback readiness gate", result.groundReplacementReady);
        assertNull(result.groundReplacementBlockReason);
        assertEquals(1450.0, result.predictedState.massKg, 0.0);
        assertEquals(2450.0, result.predictedState.yawInertia, 0.0);
        assertTrue(result.axle.totalNormalLoadN > 1450.0 * 9.80665 * 0.99);
    }

    @Test
    public void validatedContactSampleFeedsFourWheelSolverInCornerOrder() {
        Object vehicle = vehicle();
        FourWheelSolver.WheelConfig[] configs = configs();
        FourWheelContactSample.WheelContact[] corners = new FourWheelContactSample.WheelContact[4];
        for (int i = 0; i < 4; i++) {
            corners[i] = new FourWheelContactSample.WheelContact(
                    0.04 + i * 0.01, 0.2, 0.08, -0.03,
                    1.15, 12.0 + i, 0.5 + i, true);
        }
        FourWheelContactSample sample = new FourWheelContactSample(corners);
        MtsFourWheelSolverRuntime.submitSample(vehicle, 44, new VehicleState(), configs, sample, null);
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 44, null));
        MtsFourWheelSolverRuntime.Result result = MtsFourWheelSolverRuntime.getLatest(vehicle);
        assertNotNull(result);
        assertEquals(1.15, result.axle.wheels[0].normalLoadN > 0 ? 1.15 : 0.0, 0.0);
        assertTrue(result.axle.wheels[0].longitudinalForceN > 0.0);
        assertTrue(result.axle.wheels[3].longitudinalForceN > result.axle.wheels[0].longitudinalForceN);
    }

    @Test
    public void invalidContactSampleDoesNotReplacePendingRuntimeSample() {
        Object vehicle = vehicle();
        MtsFourWheelSolverRuntime.submitSample(vehicle, 45, new VehicleState(), configs(), inputs());
        FourWheelSolver.WheelConfig[] configs = configs();
        FourWheelContactSample.WheelContact[] corners = new FourWheelContactSample.WheelContact[4];
        for (int i = 0; i < 4; i++) {
            corners[i] = new FourWheelContactSample.WheelContact(
                    0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, true);
        }
        corners[2] = new FourWheelContactSample.WheelContact(
                0.50, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, true);
        try {
            MtsFourWheelSolverRuntime.submitSample(vehicle, 46, new VehicleState(),
                    configs, new FourWheelContactSample(corners), null);
            fail("Out-of-travel contact must be rejected");
        } catch (IllegalArgumentException expected) { }
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 45, null));
    }

    @Test
    public void contactSampleDefensivelyCopiesCornerArray() {
        FourWheelContactSample.WheelContact[] corners = new FourWheelContactSample.WheelContact[4];
        for (int i = 0; i < 4; i++) {
            corners[i] = new FourWheelContactSample.WheelContact(
                    0.01, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, true);
        }
        FourWheelContactSample sample = new FourWheelContactSample(corners);
        corners[0] = null;
        assertNotNull(sample.toSolverInputs(configs())[0]);
    }

    @Test
    public void suspensionGeometryResultCanBeAppliedToContactSample() {
        FourWheelSuspensionKinematics tracker = new FourWheelSuspensionKinematics();
        FourWheelSuspensionKinematics.Result measured = tracker.update(1,
                new double[] {0.5, 0.5, 0.5, 0.5},
                new double[] {0.45, 0.46, 0.47, 0.48},
                new double[] {0.2, 0.2, 0.2, 0.2},
                new double[] {0.1, 0.1, 0.1, 0.1}, 0.05);
        FourWheelContactSample.WheelContact[] contacts = new FourWheelContactSample.WheelContact[4];
        for (int i = 0; i < 4; i++) contacts[i] = new FourWheelContactSample.WheelContact(
                0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, true);
        FourWheelContactSample combined = new FourWheelContactSample(contacts).withSuspension(measured);
        FourWheelSolver.WheelInput[] inputs = combined.toSolverInputs(configs());
        assertEquals(0.05, inputs[0].compressionM, 1.0e-9);
        assertEquals(0.04, inputs[1].compressionM, 1.0e-9);
        assertEquals(0.0, inputs[0].compressionVelocityMps, 0.0);
    }


    @Test
    public void profileCannotEnableWritebackWhenAnyForceInputLacksMeasurementProvenance() {
        Object vehicle = vehicle();
        FourWheelVehicleProfile profile = new FourWheelVehicleProfile(1400.0, 2200.0, configs());
        FourWheelSolver.WheelInput[] incomplete = inputs();
        incomplete[2].hasMeasuredSlipState = false;
        MtsFourWheelSolverRuntime.submitSample(vehicle, 47, new VehicleState(),
                configs(), incomplete, profile);
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 47, null));
        assertFalse(MtsFourWheelSolverRuntime.getLatest(vehicle).groundReplacementReady);
        assertEquals("wheel 2: slip state is not measured",
                MtsFourWheelSolverRuntime.getLatest(vehicle).groundReplacementBlockReason);
    }

    @Test
    public void explicitFourWheelContactSampleCarriesMeasurementProvenance() {
        FourWheelContactSample.WheelContact[] contacts = new FourWheelContactSample.WheelContact[4];
        for (int i = 0; i < 4; i++) contacts[i] = new FourWheelContactSample.WheelContact(
                0.02, 0.01, 0.04, 0.02, 1.1, 8.0, 2.0, true);
        FourWheelSolver.WheelInput[] converted =
                new FourWheelContactSample(contacts).toSolverInputs(configs());
        for (FourWheelSolver.WheelInput input : converted) {
            assertTrue(input.hasMeasuredSuspensionState);
            assertTrue(input.hasMeasuredSlipState);
            assertTrue(input.hasCalibratedSurfaceGrip);
            assertTrue(input.hasIndependentWheelSpinState);
        }
    }

    @Test
    public void sampleForAnotherTickIsRejectedAndStaleResultCleared() {
        Object vehicle = vehicle();
        MtsFourWheelSolverRuntime.submitSample(vehicle, 7, new VehicleState(), configs(), inputs());
        assertFalse(MtsFourWheelSolverRuntime.step(vehicle, 8, null));
        assertNull(MtsFourWheelSolverRuntime.getLatest(vehicle));
    }

    @Test
    public void consumedTickCannotBeIntegratedTwice() {
        Object vehicle = vehicle();
        MtsFourWheelSolverRuntime.submitSample(vehicle, 10, new VehicleState(), configs(), inputs());
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 10, null));
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 10, null));
        assertEquals(10, MtsFourWheelSolverRuntime.getLatest(vehicle).tick);
    }

    @Test
    public void failedSolverTransactionPublishesNoPartialResult() {
        Object vehicle = vehicle();
        FourWheelSolver.WheelConfig[] configs = configs();
        FourWheelSolver.WheelInput[] inputs = inputs();
        VehicleState extremeMass = new VehicleState();
        extremeMass.massKg = Double.MAX_VALUE;
        MtsFourWheelSolverRuntime.submitSample(vehicle, 11, extremeMass, configs, inputs);
        assertFalse(MtsFourWheelSolverRuntime.step(vehicle, 11, null));
        assertNull(MtsFourWheelSolverRuntime.getLatest(vehicle));
    }

    @Test
    public void powertrainResultOverridesSampleTorqueForThisTick() {
        Object vehicle = vehicle();
        PowertrainTorqueDistributor.TorqueCurve curve =
                new PowertrainTorqueDistributor.TorqueCurve(
                        new PowertrainTorqueDistributor.TorquePoint[] {
                            new PowertrainTorqueDistributor.TorquePoint(1000, 100),
                            new PowertrainTorqueDistributor.TorquePoint(3000, 200)
                        });
        PowertrainTorqueDistributor.EngineInput engine =
                new PowertrainTorqueDistributor.EngineInput(curve, 2000, 1.0,
                        3.0, 4.0, 0.9, 1, true,
                        new boolean[] {true, true, false, false});
        PowertrainTorqueDistributor.Result torque =
                PowertrainTorqueDistributor.calculate(new PowertrainTorqueDistributor.EngineInput[] {engine});
        FourWheelSolver.WheelConfig[] configs = configs();
        for (FourWheelSolver.WheelConfig config : configs) config.driveTorqueNm = -5;
        MtsFourWheelSolverRuntime.submitSample(vehicle, 12, new VehicleState(), configs, inputs());
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 12, torque));
        MtsFourWheelSolverRuntime.Result result = MtsFourWheelSolverRuntime.getLatest(vehicle);
        assertTrue(result.wheelAngularVelocityRadps[0] > 0.0);
        assertEquals(0.0, result.wheelAngularVelocityRadps[2], 1.0e-9);
    }

    @Test
    public void calibratedCgLoadTransferUsesMeasuredPerVehicleAcceleration() {
        Object vehicle = vehicle();
        FourWheelSolver.WheelConfig[] wheelConfigs = configs();
        ChassisAttitudeModel.Config attitude = new ChassisAttitudeModel.Config();
        FourWheelVehicleProfile profile = new FourWheelVehicleProfile(
                1450.0, 2450.0, wheelConfigs, attitude, 0.0, 0.0, 0.82);

        VehicleState first = new VehicleState();
        first.massKg = 1450.0;
        MtsFourWheelSolverRuntime.submitSample(vehicle, 100, first,
                configs(), inputs(), profile);
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 100, null));
        MtsFourWheelSolverRuntime.Result initial = MtsFourWheelSolverRuntime.getLatest(vehicle);
        assertNotNull(initial.acceleration);
        assertFalse(initial.acceleration.valid);

        VehicleState accelerating = new VehicleState();
        accelerating.massKg = 1450.0;
        accelerating.vz = 0.10; // +6 m/s^2 longitudinal acceleration over one 60 Hz step.
        MtsFourWheelSolverRuntime.submitSample(vehicle, 101, accelerating,
                configs(), inputs(), profile);
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 101, null));
        MtsFourWheelSolverRuntime.Result result = MtsFourWheelSolverRuntime.getLatest(vehicle);
        assertTrue(result.acceleration.valid);
        assertEquals(6.0, result.acceleration.longitudinalMps2, 1.0e-9);
        assertTrue(result.axle.wheels[2].normalLoadN + result.axle.wheels[3].normalLoadN
                > result.axle.wheels[0].normalLoadN + result.axle.wheels[1].normalLoadN);
    }

    @Test
    public void clearRemovesPendingSampleAndPublishedResult() {
        Object vehicle = vehicle();
        MtsFourWheelSolverRuntime.submitSample(vehicle, 13, new VehicleState(), configs(), inputs());
        assertTrue(MtsFourWheelSolverRuntime.step(vehicle, 13, null));
        MtsFourWheelSolverRuntime.clear(vehicle);
        assertNull(MtsFourWheelSolverRuntime.getLatest(vehicle));
    }
}
