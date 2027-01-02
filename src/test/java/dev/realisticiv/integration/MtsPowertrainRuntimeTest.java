package dev.realisticiv.integration;

import dev.realisticiv.physics.PowertrainTorqueDistributor;
import dev.realisticiv.physics.FourWheelSolver;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsPowertrainRuntimeTest {
    private MtsPowertrainAdapter.EngineProfile profile() {
        PowertrainTorqueDistributor.TorqueCurve curve =
                new PowertrainTorqueDistributor.TorqueCurve(
                        new PowertrainTorqueDistributor.TorquePoint[] {
                            new PowertrainTorqueDistributor.TorquePoint(1000, 100),
                            new PowertrainTorqueDistributor.TorquePoint(3000, 200)
                        });
        return new MtsPowertrainAdapter.EngineProfile(curve, 4.0, 0.9, -1.0, 0.0);
    }

    private MtsPowertrainAdapterTest.Vehicle vehicle() {
        MtsPowertrainAdapterTest.Vehicle v = new MtsPowertrainAdapterTest.Vehicle();
        MtsPowertrainAdapterTest.Wheel fl = new MtsPowertrainAdapterTest.Wheel();
        MtsPowertrainAdapterTest.Wheel fr = new MtsPowertrainAdapterTest.Wheel();
        MtsPowertrainAdapterTest.Wheel rl = new MtsPowertrainAdapterTest.Wheel();
        MtsPowertrainAdapterTest.Wheel rr = new MtsPowertrainAdapterTest.Wheel();
        v.groundDeviceCollective.frontLeftGDB = new MtsPowertrainAdapterTest.Box(fl);
        v.groundDeviceCollective.frontRightGDB = new MtsPowertrainAdapterTest.Box(fr);
        v.groundDeviceCollective.rearLeftGDB = new MtsPowertrainAdapterTest.Box(rl);
        v.groundDeviceCollective.rearRightGDB = new MtsPowertrainAdapterTest.Box(rr);
        MtsPowertrainAdapterTest.Engine engine = new MtsPowertrainAdapterTest.Engine();
        engine.drivenWheels.add(fl);
        engine.drivenWheels.add(fr);
        v.engines.add(engine);
        return v;
    }

    @Test
    public void registeredProfileProducesLiveWheelTorqueAndDetachedResults() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        MtsPowertrainRuntime.register(v, new MtsPowertrainAdapter.EngineProfile[] {profile()});
        PowertrainTorqueDistributor.Result calculated = MtsPowertrainRuntime.update(v);
        assertNotNull(calculated);
        assertArrayEquals(new double[] {1080, 1080, 0, 0}, calculated.wheelDriveTorqueNm, 1.0e-9);
        calculated.wheelDriveTorqueNm[0] = -999;
        assertArrayEquals(new double[] {1080, 1080, 0, 0},
                MtsPowertrainRuntime.getLatest(v).wheelDriveTorqueNm, 1.0e-9);
    }

    @Test
    public void missingProfileDoesNotInventTorque() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        assertNull(MtsPowertrainRuntime.update(v));
        assertNull(MtsPowertrainRuntime.getLatest(v));
    }

    @Test
    public void invalidCurrentSampleClearsPreviouslyPublishedTorque() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        MtsPowertrainRuntime.register(v, new MtsPowertrainAdapter.EngineProfile[] {profile()});
        assertNotNull(MtsPowertrainRuntime.update(v));
        v.throttleVar.currentValue = Double.NaN;
        assertNull(MtsPowertrainRuntime.update(v));
        assertNull(MtsPowertrainRuntime.getLatest(v));
    }

    @Test
    public void unregisterRemovesProfileAndPublishedTorque() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        MtsPowertrainRuntime.register(v, new MtsPowertrainAdapter.EngineProfile[] {profile()});
        assertNotNull(MtsPowertrainRuntime.update(v));
        MtsPowertrainRuntime.unregister(v);
        assertNull(MtsPowertrainRuntime.update(v));
        assertNull(MtsPowertrainRuntime.getLatest(v));
    }

    @Test
    public void clearSampleKeepsProfileForNextValidTick() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        MtsPowertrainRuntime.register(v, new MtsPowertrainAdapter.EngineProfile[] {profile()});
        assertNotNull(MtsPowertrainRuntime.update(v));
        MtsPowertrainRuntime.clearSample(v);
        assertNull(MtsPowertrainRuntime.getLatest(v));
        assertNotNull(MtsPowertrainRuntime.update(v));
    }

    @Test
    public void liveTorqueIsCopiedToActualDrivenSolverCorners() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        MtsPowertrainRuntime.register(v, new MtsPowertrainAdapter.EngineProfile[] {profile()});
        assertNotNull(MtsPowertrainRuntime.update(v));
        FourWheelSolver.WheelConfig[] wheels = configs();
        assertTrue(MtsPowertrainRuntime.applyLatestTorqueTo(v, wheels));
        assertArrayEquals(new double[] {1080, 1080, 0, 0}, driveTorques(wheels), 1.0e-9);
    }

    @Test
    public void invalidCurrentTorqueClearsEveryPreviousWheelOutput() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        MtsPowertrainRuntime.register(v, new MtsPowertrainAdapter.EngineProfile[] {profile()});
        MtsPowertrainRuntime.update(v);
        FourWheelSolver.WheelConfig[] wheels = configs();
        assertTrue(MtsPowertrainRuntime.applyLatestTorqueTo(v, wheels));
        v.throttleVar.currentValue = Double.NaN;
        assertNull(MtsPowertrainRuntime.update(v));
        assertFalse(MtsPowertrainRuntime.applyLatestTorqueTo(v, wheels));
        assertArrayEquals(new double[] {0, 0, 0, 0}, driveTorques(wheels), 0.0);
    }

    @Test
    public void absentVehicleSampleClearsAllFourConfigs() {
        FourWheelSolver.WheelConfig[] wheels = configs();
        for (FourWheelSolver.WheelConfig wheel : wheels) wheel.driveTorqueNm = 123.0;
        assertFalse(MtsPowertrainRuntime.applyLatestTorqueTo(new Object(), wheels));
        assertArrayEquals(new double[] {0, 0, 0, 0}, driveTorques(wheels), 0.0);
    }

    @Test
    public void solverTractionCapacityRefreshesDifferentialForNextPowertrainTick() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        MtsPowertrainRuntime.register(v, new MtsPowertrainAdapter.EngineProfile[] {profile()});
        FourWheelSolver.WheelConfig[] wheelConfigs = configs();
        FourWheelSolver.WheelInput[] wheelInputs = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            wheelConfigs[i].wheelRadiusM = 0.32;
            wheelInputs[i] = new FourWheelSolver.WheelInput();
            wheelInputs[i].inContact = true;
            wheelInputs[i].surfaceGrip = 0.10;
            wheelInputs[i].hasCalibratedSurfaceGrip = true;
        }
        dev.realisticiv.physics.VehicleState state = new dev.realisticiv.physics.VehicleState();
        state.massKg = 1200.0;
        Object solverVehicle = new Object();
        MtsFourWheelSolverRuntime.submitSample(solverVehicle, 901, state, wheelConfigs, wheelInputs);
        assertTrue(MtsFourWheelSolverRuntime.step(solverVehicle, 901, null));
        MtsFourWheelSolverRuntime.Result solver = MtsFourWheelSolverRuntime.getLatest(solverVehicle);
        MtsDrivetrainLayoutReader.Snapshot layout = MtsDrivetrainLayoutReader.read(v);
        assertNotNull(layout);
        assertTrue(MtsPowertrainRuntime.refreshDifferentialSetups(v, solver, layout, 901));
        PowertrainTorqueDistributor.Result limited = MtsPowertrainRuntime.update(v);
        assertNotNull(limited);
        double totalFrontTorque = Math.abs(limited.wheelDriveTorqueNm[0])
                + Math.abs(limited.wheelDriveTorqueNm[1]);
        assertTrue("measured low-grip capacity must limit delivered axle torque", totalFrontTorque < 1080.0);
    }

    @Test
    public void differentialRefreshRejectsStaleSolverTickWithoutChangingProfile() {
        MtsPowertrainAdapterTest.Vehicle v = vehicle();
        MtsPowertrainRuntime.register(v, new MtsPowertrainAdapter.EngineProfile[] {profile()});
        FourWheelSolver.WheelConfig[] wheelConfigs = configs();
        FourWheelSolver.WheelInput[] wheelInputs = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            wheelConfigs[i].wheelRadiusM = 0.32;
            wheelInputs[i] = new FourWheelSolver.WheelInput();
            wheelInputs[i].inContact = true;
            wheelInputs[i].surfaceGrip = 0.5;
            wheelInputs[i].hasCalibratedSurfaceGrip = true;
        }
        dev.realisticiv.physics.VehicleState state = new dev.realisticiv.physics.VehicleState();
        state.massKg = 1200.0;
        Object solverVehicle = new Object();
        MtsFourWheelSolverRuntime.submitSample(solverVehicle, 902, state, wheelConfigs, wheelInputs);
        assertTrue(MtsFourWheelSolverRuntime.step(solverVehicle, 902, null));
        MtsFourWheelSolverRuntime.Result stale = MtsFourWheelSolverRuntime.getLatest(solverVehicle);
        MtsDrivetrainLayoutReader.Snapshot layout = MtsDrivetrainLayoutReader.read(v);
        assertFalse(MtsPowertrainRuntime.refreshDifferentialSetups(v, stale, layout, 903));
        PowertrainTorqueDistributor.Result unchanged = MtsPowertrainRuntime.update(v);
        assertNotNull(unchanged);
        assertArrayEquals(new double[] {1080, 1080, 0, 0}, unchanged.wheelDriveTorqueNm, 1.0e-9);
    }

    private FourWheelSolver.WheelConfig[] configs() {
        FourWheelSolver.WheelConfig[] wheels = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < wheels.length; i++) wheels[i] = new FourWheelSolver.WheelConfig();
        return wheels;
    }

    private double[] driveTorques(FourWheelSolver.WheelConfig[] wheels) {
        return new double[] {wheels[0].driveTorqueNm, wheels[1].driveTorqueNm,
                wheels[2].driveTorqueNm, wheels[3].driveTorqueNm};
    }

}
