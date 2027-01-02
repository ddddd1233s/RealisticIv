package dev.realisticiv.integration;

import java.util.ArrayList;
import java.util.List;
import dev.realisticiv.physics.VehicleState;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsPackVehiclePhysicsCalibrationTest {
    private static final class Variable {
        public final double currentValue;
        Variable(double value) { currentValue = value; }
    }
    private static final class Engine {
        public double rpm = 1800;
        public Variable currentGearVar = new Variable(1);
        public Variable gearRatioVar = new Variable(2.0);
        public boolean running = true;
    }
    private static final class Vehicle {
        public Variable throttleVar = new Variable(0.4);
        public boolean enginesOn = true;
        public boolean enginesRunning = true;
        public List<Object> engines = new ArrayList<Object>();
        public Variable axleRatioVar = new Variable(3.5);
        public Variable dragCoefficientVar = new Variable(0.3);
        public double getMass() { return 1400; }
        Vehicle() { engines.add(new Engine()); }
    }

    @Test
    public void appliesExplicitMassAndAerodynamicConversion() {
        MtsPackVehicleSnapshot snapshot = MtsPackVehicleSnapshot.read(new Vehicle());
        VehicleState state = new VehicleState();
        MtsPackVehiclePhysicsCalibration calibration =
                new MtsPackVehiclePhysicsCalibration(1.0, 1.0, 2.4, 0.014);

        assertTrue(calibration.apply(snapshot, state));
        assertEquals(1400, state.massKg, 0);
        assertEquals(0.3, state.dragCoefficient, 0);
        assertEquals(2.4, state.frontalArea, 0);
        assertEquals(0.014, state.rollingResistance, 0);
    }

    @Test
    public void missingPackDataLeavesStateUnchanged() {
        Vehicle vehicle = new Vehicle();
        vehicle.dragCoefficientVar = null;
        MtsPackVehicleSnapshot snapshot = MtsPackVehicleSnapshot.read(vehicle);
        VehicleState state = new VehicleState();
        state.massKg = 1777;
        state.dragCoefficient = 0.41;
        state.frontalArea = 2.7;
        state.rollingResistance = 0.02;

        assertFalse(new MtsPackVehiclePhysicsCalibration(1, 1, 2.2, 0.015)
                .apply(snapshot, state));
        assertEquals(1777, state.massKg, 0);
        assertEquals(0.41, state.dragCoefficient, 0);
        assertEquals(2.7, state.frontalArea, 0);
        assertEquals(0.02, state.rollingResistance, 0);
    }

    @Test
    public void rejectsInvalidCalibration() {
        try {
            new MtsPackVehiclePhysicsCalibration(0, 1, 2.2, 0.015);
            fail("zero mass conversion must be rejected");
        } catch (IllegalArgumentException expected) { }
        try {
            new MtsPackVehiclePhysicsCalibration(1, 1, Double.NaN, 0.015);
            fail("non-finite frontal area must be rejected");
        } catch (IllegalArgumentException expected) { }
    }
}
