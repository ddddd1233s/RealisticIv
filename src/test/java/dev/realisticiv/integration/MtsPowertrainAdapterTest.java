package dev.realisticiv.integration;

import dev.realisticiv.physics.PowertrainTorqueDistributor;
import org.junit.Test;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import static org.junit.Assert.*;

public class MtsPowertrainAdapterTest {
    public static final class Computed {
        public double currentValue;
        Computed(double value) { currentValue = value; }
    }
    public static final class Wheel { }
    public static final class Box {
        private final List<Object> devices;
        Box(Object... devices) { this.devices = Arrays.<Object>asList(devices); }
        public Iterable<?> getGroundDevices() { return devices; }
    }
    public static final class Collective {
        public Box frontLeftGDB, frontRightGDB, rearLeftGDB, rearRightGDB;
    }
    public static final class Engine {
        public double rpm = 3000;
        public Computed currentGearVar = new Computed(1);
        public Computed gearRatioVar = new Computed(3);
        public double propellerGearboxRatio = 1;
        public double engineForceValue = 123; // native diagnostic only
        public int forwardsGears = 5, reverseGears = 1;
        public boolean running = true;
        public List<Object> drivenWheels = new ArrayList<Object>();
    }
    public static final class Vehicle {
        public Computed throttleVar = new Computed(1);
        public boolean enginesOn = true, enginesRunning = true;
        public List<Object> engines = new ArrayList<Object>();
        public Collective groundDeviceCollective = new Collective();
    }

    private Vehicle vehicle(boolean frontDrive) {
        Vehicle v = new Vehicle();
        Wheel fl = new Wheel(), fr = new Wheel(), rl = new Wheel(), rr = new Wheel();
        v.groundDeviceCollective.frontLeftGDB = new Box(fl);
        v.groundDeviceCollective.frontRightGDB = new Box(fr);
        v.groundDeviceCollective.rearLeftGDB = new Box(rl);
        v.groundDeviceCollective.rearRightGDB = new Box(rr);
        Engine e = new Engine();
        if (frontDrive) {
            e.drivenWheels.add(fl); e.drivenWheels.add(fr);
        } else {
            e.drivenWheels.add(rl); e.drivenWheels.add(rr);
        }
        v.engines.add(e);
        return v;
    }

    private PowertrainTorqueDistributor.TorqueCurve curve() {
        return new PowertrainTorqueDistributor.TorqueCurve(
                new PowertrainTorqueDistributor.TorquePoint[] {
                    new PowertrainTorqueDistributor.TorquePoint(1000, 100),
                    new PowertrainTorqueDistributor.TorquePoint(3000, 200),
                    new PowertrainTorqueDistributor.TorquePoint(5000, 150)
                });
    }

    private MtsPowertrainAdapter.EngineProfile profile() {
        return new MtsPowertrainAdapter.EngineProfile(curve(), 4.0, 0.9, -1.0, 0.0);
    }

    @Test
    public void adaptsMtsFrontWheelDriveTelemetryIntoSiWheelTorque() {
        PowertrainTorqueDistributor.Result result =
                MtsPowertrainAdapter.adapt(vehicle(true),
                        new MtsPowertrainAdapter.EngineProfile[] {profile()});
        assertNotNull(result);
        assertArrayEquals(new double[] {1080, 1080, 0, 0},
                result.wheelDriveTorqueNm, 1.0e-9);
    }

    @Test
    public void adaptsMtsRearWheelDriveAndReverseGear() {
        Vehicle v = vehicle(false);
        ((Engine) v.engines.get(0)).currentGearVar.currentValue = -1;
        PowertrainTorqueDistributor.Result result =
                MtsPowertrainAdapter.adapt(v,
                        new MtsPowertrainAdapter.EngineProfile[] {profile()});
        assertNotNull(result);
        assertArrayEquals(new double[] {0, 0, -1080, -1080},
                result.wheelDriveTorqueNm, 1.0e-9);
    }

    @Test
    public void neutralAndEngineOffProduceZeroTorque() {
        Vehicle neutral = vehicle(true);
        ((Engine) neutral.engines.get(0)).currentGearVar.currentValue = 0;
        PowertrainTorqueDistributor.Result neutralResult =
                MtsPowertrainAdapter.adapt(neutral,
                        new MtsPowertrainAdapter.EngineProfile[] {profile()});
        assertNotNull(neutralResult);
        assertArrayEquals(new double[4], neutralResult.wheelDriveTorqueNm, 0);

        Vehicle off = vehicle(true);
        off.enginesOn = false;
        PowertrainTorqueDistributor.Result offResult =
                MtsPowertrainAdapter.adapt(off,
                        new MtsPowertrainAdapter.EngineProfile[] {profile()});
        assertNotNull(offResult);
        assertArrayEquals(new double[4], offResult.wheelDriveTorqueNm, 0);
    }

    @Test
    public void refusesUnknownOrUnmappedDrivenWheels() {
        Vehicle v = vehicle(true);
        ((Engine) v.engines.get(0)).drivenWheels.add(new Wheel());
        assertNull(MtsPowertrainAdapter.adapt(v,
                new MtsPowertrainAdapter.EngineProfile[] {profile()}));
    }

    @Test
    public void refusesMissingTelemetryOrWrongProfileCount() {
        Vehicle v = vehicle(true);
        v.throttleVar.currentValue = Double.NaN;
        assertNull(MtsPowertrainAdapter.adapt(v,
                new MtsPowertrainAdapter.EngineProfile[] {profile()}));

        v.throttleVar.currentValue = 1;
        assertNull(MtsPowertrainAdapter.adapt(v, new MtsPowertrainAdapter.EngineProfile[0]));
    }

    @Test
    public void supportsMultipleEnginesWhenAnEngineHasNoDrivenWheels() {
        Vehicle v = vehicle(true);
        v.engines.add(new Engine());
        PowertrainTorqueDistributor.Result result = MtsPowertrainAdapter.adapt(v,
                new MtsPowertrainAdapter.EngineProfile[] {profile(), profile()});
        assertNotNull(result);
        assertArrayEquals(new double[] {1080, 1080, 0, 0},
                result.wheelDriveTorqueNm, 1.0e-9);
    }

    @Test
    public void passesPerVehicleDifferentialCalibrationIntoLiveMtsAdapter() {
        Vehicle v = vehicle(false);
        PowertrainTorqueDistributor.DifferentialSetup setup =
            new PowertrainTorqueDistributor.DifferentialSetup(
                new double[] {0, 0, 100, 500}, 1, 0, 3, 0, 0.5, 1, 0);
        MtsPowertrainAdapter.EngineProfile calibrated =
            new MtsPowertrainAdapter.EngineProfile(curve(), 4.0, 0.9,
                    -1.0, 0.0, setup);
        PowertrainTorqueDistributor.Result result = MtsPowertrainAdapter.adapt(v,
                new MtsPowertrainAdapter.EngineProfile[] {calibrated});
        assertNotNull(result);
        assertArrayEquals(new double[] {0, 0, 100, 300},
                result.wheelDriveTorqueNm, 1.0e-9);
    }
}
