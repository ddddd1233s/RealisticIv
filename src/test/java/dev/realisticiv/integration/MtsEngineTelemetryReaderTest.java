package dev.realisticiv.integration;

import java.util.ArrayList;
import java.util.List;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsEngineTelemetryReaderTest {
    private static final class FakeVariable {
        public double currentValue;
        FakeVariable(double value) { currentValue = value; }
    }

    private static final class FakeEngine {
        public double rpm = 2450;
        public FakeVariable currentGearVar = new FakeVariable(3);
        private FakeVariable gearRatioVar = new FakeVariable(1.42);
        public double propellerGearboxRatio = 1.0;
        private double engineForceValue = 17.5;
        public byte forwardsGears = 5;
        public byte reverseGears = 1;
        public boolean running = true;
    }

    private static final class FakePoweredVehicle {
        public FakeVariable throttleVar = new FakeVariable(0.7);
        public boolean enginesOn = true;
        public boolean enginesRunning = true;
        public List<Object> engines = new ArrayList<Object>();
    }

    @Test
    public void readsPoweredVehicleAndEngineTelemetryWithoutInventingTorque() throws Exception {
        FakePoweredVehicle vehicle = new FakePoweredVehicle();
        vehicle.engines.add(new FakeEngine());

        MtsEngineTelemetryReader.Snapshot snapshot =
                MtsEngineTelemetryReader.read(vehicle);

        assertNotNull(snapshot);
        assertTrue(snapshot.throttleValid);
        assertEquals(0.7, snapshot.throttleNative, 0);
        assertTrue(snapshot.enginesOn);
        assertTrue(snapshot.enginesRunning);
        assertTrue(snapshot.hasRunningEngine());
        assertEquals(1, snapshot.engines.length);

        MtsEngineTelemetryReader.EngineSnapshot engine = snapshot.engines[0];
        assertTrue(engine.rpmValid);
        assertEquals(2450, engine.rpm, 0);
        assertTrue(engine.gearValid);
        assertEquals(3, engine.currentGear, 0);
        assertTrue(engine.gearRatioValid);
        assertEquals(1.42, engine.gearRatio, 0);
        assertEquals(17.5, engine.engineForceValueNative, 0);
        assertTrue(engine.engineForceValid);
        assertEquals(5, engine.forwardGears);
        assertEquals(1, engine.reverseGears);
    }

    @Test
    public void keepsMissingOptionalMeasurementsInvalid() throws Exception {
        FakePoweredVehicle vehicle = new FakePoweredVehicle();
        vehicle.throttleVar = null;
        vehicle.engines.add(new Object());

        MtsEngineTelemetryReader.Snapshot snapshot =
                MtsEngineTelemetryReader.read(vehicle);

        assertNotNull(snapshot);
        assertFalse(snapshot.throttleValid);
        assertEquals(1, snapshot.engines.length);
        assertFalse(snapshot.engines[0].rpmValid);
        assertFalse(snapshot.engines[0].gearValid);
        assertFalse(snapshot.engines[0].gearRatioValid);
        assertFalse(snapshot.engines[0].engineForceValid);
        assertFalse(snapshot.hasRunningEngine());
    }

    @Test
    public void returnsNullForNonPoweredOrMissingEngineList() throws Exception {
        assertNull(MtsEngineTelemetryReader.read(null));
        assertNull(MtsEngineTelemetryReader.read(new Object()));
    }

    @Test
    public void preservesMultipleEngineOrdering() throws Exception {
        FakePoweredVehicle vehicle = new FakePoweredVehicle();
        FakeEngine first = new FakeEngine();
        FakeEngine second = new FakeEngine();
        second.rpm = 3100;
        second.running = false;
        vehicle.engines.add(first);
        vehicle.engines.add(second);

        MtsEngineTelemetryReader.Snapshot snapshot =
                MtsEngineTelemetryReader.read(vehicle);

        assertEquals(2, snapshot.engines.length);
        assertEquals(2450, snapshot.engines[0].rpm, 0);
        assertEquals(3100, snapshot.engines[1].rpm, 0);
        assertTrue(snapshot.engines[0].running);
        assertFalse(snapshot.engines[1].running);
    }
}
