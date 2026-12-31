package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.PowertrainTorqueDistributor;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsDifferentialCapacityEstimatorTest {
    private static final class Wheel { }
    private static final class Box {
        private final Object wheel;
        Box(Object wheel) { this.wheel = wheel; }
        public java.util.List<Object> getGroundDevices() {
            return java.util.Collections.<Object>singletonList(wheel);
        }
    }
    private static final class Collective {
        public Box frontLeftGDB, frontRightGDB, rearLeftGDB, rearRightGDB;
        Collective(Object fl, Object fr, Object rl, Object rr) {
            frontLeftGDB = new Box(fl); frontRightGDB = new Box(fr);
            rearLeftGDB = new Box(rl); rearRightGDB = new Box(rr);
        }
    }
    private static final class Engine {
        public java.util.List<Object> drivenWheels;
        Engine(Object... wheels) { drivenWheels = java.util.Arrays.<Object>asList(wheels); }
    }
    private static final class Vehicle {
        public java.util.List<Object> engines = new java.util.ArrayList<Object>();
        public Collective groundDeviceCollective;
        Vehicle(Object fl, Object fr, Object rl, Object rr) {
            groundDeviceCollective = new Collective(fl, fr, rl, rr);
        }
    }

    private FourWheelSolver.WheelResult[] results(double load) {
        FourWheelSolver.WheelResult[] values = new FourWheelSolver.WheelResult[4];
        for (int i = 0; i < 4; i++) {
            values[i] = new FourWheelSolver.WheelResult();
            values[i].normalLoadN = load;
        }
        return values;
    }

    private FourWheelSolver.WheelConfig[] configs() {
        FourWheelSolver.WheelConfig[] values = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) {
            values[i] = new FourWheelSolver.WheelConfig();
            values[i].wheelRadiusM = 0.30 + i * 0.01;
        }
        return values;
    }

    private FourWheelSolver.WheelInput[] inputs() {
        FourWheelSolver.WheelInput[] values = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            values[i] = new FourWheelSolver.WheelInput();
            values[i].inContact = true;
            values[i].surfaceGrip = 0.8;
            values[i].hasCalibratedSurfaceGrip = true;
        }
        return values;
    }

    @Test
    public void computesCapacityFromMeasuredLoadGripAndRadius() {
        MtsDifferentialCapacityEstimator.Estimate estimate =
                MtsDifferentialCapacityEstimator.estimate(results(1000), configs(), inputs());
        assertTrue(estimate.isValid(0));
        assertEquals(240.0, estimate.capacityNm(0), 1.0e-9);
        assertEquals(264.0, estimate.capacityNm(3), 1.0e-9);
    }

    @Test
    public void rejectsUncalibratedGripAndAirborneWheelInsteadOfGuessing() {
        FourWheelSolver.WheelInput[] input = inputs();
        input[0].hasCalibratedSurfaceGrip = false;
        input[1].inContact = false;
        MtsDifferentialCapacityEstimator.Estimate estimate =
                MtsDifferentialCapacityEstimator.estimate(results(1000), configs(), input);
        assertFalse(estimate.isValid(0));
        assertFalse(estimate.isValid(1));
        assertTrue(estimate.isValid(2));
    }

    @Test
    public void buildsSetupOnlyWhenEveryDrivenCornerHasMeasuredCapacity() {
        FourWheelSolver.WheelInput[] input = inputs();
        input[0].hasCalibratedSurfaceGrip = false;
        MtsDifferentialCapacityEstimator.Estimate estimate =
                MtsDifferentialCapacityEstimator.estimate(results(1000), configs(), input);
        MtsDrivetrainLayoutReader.EngineLayout front =
                MtsDrivetrainLayoutReader.read(layoutVehicle(true)).engines[0];
        assertNull(estimate.toDifferentialSetup(front, 1.5, 10, 1.5, 10, 0.4, 1.5, 10));

        input[0].hasCalibratedSurfaceGrip = true;
        estimate = MtsDifferentialCapacityEstimator.estimate(results(1000), configs(), input);
        PowertrainTorqueDistributor.DifferentialSetup setup =
                estimate.toDifferentialSetup(front, 1.5, 10, 1.5, 10, 0.4, 1.5, 10);
        assertNotNull(setup);
        assertEquals(240.0, setup.wheelCapacityNm[0], 1.0e-9);
        assertEquals(0.0, setup.wheelCapacityNm[2], 0.0);
    }

    private Object layoutVehicle(boolean frontDrive) {
        Wheel fl = new Wheel(), fr = new Wheel(), rl = new Wheel(), rr = new Wheel();
        Vehicle v = new Vehicle(fl, fr, rl, rr);
        v.engines.add(frontDrive ? new Engine(fl, fr) : new Engine(rl, rr));
        return v;
    }

    @Test
    public void rejectsInvalidSolverLoadsAndInvalidGeometry() {
        FourWheelSolver.WheelResult[] r = results(1000);
        r[0].normalLoadN = Double.NaN;
        FourWheelSolver.WheelConfig[] c = configs();
        c[1].wheelRadiusM = 0.0;
        MtsDifferentialCapacityEstimator.Estimate estimate =
                MtsDifferentialCapacityEstimator.estimate(r, c, inputs());
        assertFalse(estimate.isValid(0));
        assertFalse(estimate.isValid(1));
        assertTrue(estimate.isValid(2));
    }
}
