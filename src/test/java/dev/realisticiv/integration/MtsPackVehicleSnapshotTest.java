package dev.realisticiv.integration;

import java.util.ArrayList;
import java.util.List;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsPackVehicleSnapshotTest {
    private static final class Variable {
        public final double currentValue;
        Variable(double value) { currentValue = value; }
    }
    private static final class Engine {
        public double rpm = 2200;
        public Variable currentGearVar = new Variable(2);
        public Variable gearRatioVar = new Variable(1.8);
        public boolean running = true;
    }
    private static final class Vehicle {
        public Variable throttleVar = new Variable(0.65);
        public boolean enginesOn = true;
        public boolean enginesRunning = true;
        public List<Object> engines = new ArrayList<Object>();
        public Variable axleRatioVar = new Variable(3.9);
        public Variable dragCoefficientVar = new Variable(0.29);
        public double getMass() { return 1320; }
        Vehicle() { engines.add(new Engine()); }
    }

    @Test
    public void combinesPackParametersAndEngineTelemetryInOneSnapshot() {
        MtsPackVehicleSnapshot snapshot = MtsPackVehicleSnapshot.read(new Vehicle());
        assertNotNull(snapshot);
        assertTrue(snapshot.hasCompletePackParameters());
        assertEquals(1320, snapshot.vehicleParameters.massNative, 0);
        assertEquals(0.29, snapshot.vehicleParameters.dragCoefficientNative, 0);
        assertEquals(3.9, snapshot.vehicleParameters.axleRatioNative, 0);
        assertTrue(snapshot.engineTelemetry.throttleValid);
        assertEquals(2200, snapshot.engineTelemetry.engines[0].rpm, 0);
        assertFalse(snapshot.hasCompleteDrivetrainTopology());
        assertFalse(snapshot.isPowertrainTelemetryUsable());
    }

    @Test
    public void doesNotInventMissingPackValuesOrDrivetrainTopology() {
        Vehicle vehicle = new Vehicle();
        vehicle.axleRatioVar = null;
        vehicle.dragCoefficientVar = null;
        MtsPackVehicleSnapshot snapshot = MtsPackVehicleSnapshot.read(vehicle);
        assertNotNull(snapshot);
        assertFalse(snapshot.hasCompletePackParameters());
        assertFalse(snapshot.vehicleParameters.axleRatioValid);
        assertFalse(snapshot.vehicleParameters.dragCoefficientValid);
        assertFalse(snapshot.hasCompleteDrivetrainTopology());
    }

    @Test
    public void rejectsNonPoweredEntitiesAndNull() {
        assertNull(MtsPackVehicleSnapshot.read(null));
        assertNull(MtsPackVehicleSnapshot.read(new Object()));
    }
}
