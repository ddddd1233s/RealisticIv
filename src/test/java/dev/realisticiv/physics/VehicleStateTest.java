package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class VehicleStateTest {
    @Test
    public void clampInputsReplacesNonFiniteDynamicStateAndParameters() {
        VehicleState state = new VehicleState();
        state.x = Double.NaN;
        state.z = Double.POSITIVE_INFINITY;
        state.vx = Double.NEGATIVE_INFINITY;
        state.vz = Double.NaN;
        state.yaw = Double.POSITIVE_INFINITY;
        state.yawRate = Double.NaN;
        state.throttle = Double.NaN;
        state.brake = Double.POSITIVE_INFINITY;
        state.steering = Double.NEGATIVE_INFINITY;
        state.massKg = Double.NaN;
        state.yawInertia = Double.POSITIVE_INFINITY;
        state.engineTorqueNm = Double.NaN;
        state.gearRatio = Double.POSITIVE_INFINITY;
        state.finalDrive = Double.NaN;
        state.wheelRadius = Double.NEGATIVE_INFINITY;
        state.dragCoefficient = Double.NaN;
        state.frontalArea = Double.POSITIVE_INFINITY;
        state.rollingResistance = Double.NaN;
        state.maxSteerRadians = Double.POSITIVE_INFINITY;
        state.wheelBase = Double.NaN;
        state.maxBrakeForceN = Double.NEGATIVE_INFINITY;
        state.surface = null;

        state.clampInputs();

        assertEquals(0.0, state.x, 0.0);
        assertEquals(0.0, state.z, 0.0);
        assertEquals(0.0, state.vx, 0.0);
        assertEquals(0.0, state.vz, 0.0);
        assertEquals(0.0, state.yaw, 0.0);
        assertEquals(0.0, state.yawRate, 0.0);
        assertEquals(0.0, state.throttle, 0.0);
        assertEquals(0.0, state.brake, 0.0);
        assertEquals(0.0, state.steering, 0.0);
        assertEquals(1200.0, state.massKg, 0.0);
        assertEquals(1800.0, state.yawInertia, 0.0);
        assertEquals(280.0, state.engineTorqueNm, 0.0);
        assertEquals(3.2, state.gearRatio, 0.0);
        assertEquals(3.7, state.finalDrive, 0.0);
        assertEquals(0.34, state.wheelRadius, 0.0);
        assertEquals(0.32, state.dragCoefficient, 0.0);
        assertEquals(2.2, state.frontalArea, 0.0);
        assertEquals(0.015, state.rollingResistance, 0.0);
        assertEquals(0.55, state.maxSteerRadians, 0.0);
        assertEquals(2.65, state.wheelBase, 0.0);
        assertEquals(11000.0, state.maxBrakeForceN, 0.0);
        assertEquals(Surface.ASPHALT, state.surface);
    }

    @Test
    public void clampInputsKeepsFiniteValuesAndBoundsControls() {
        VehicleState state = new VehicleState();
        state.x = 12.5;
        state.vx = -4.0;
        state.throttle = 1.5;
        state.brake = -0.5;
        state.steering = -2.0;
        state.massKg = -10.0;
        state.yawInertia = 0.0;
        state.wheelRadius = 0.0;
        state.clampInputs();

        assertEquals(12.5, state.x, 0.0);
        assertEquals(-4.0, state.vx, 0.0);
        assertEquals(1.0, state.throttle, 0.0);
        assertEquals(0.0, state.brake, 0.0);
        assertEquals(-1.0, state.steering, 0.0);
        assertEquals(1.0, state.massKg, 0.0);
        assertEquals(1.0, state.yawInertia, 0.0);
        assertEquals(0.05, state.wheelRadius, 0.0);
    }

    @Test
    public void physicsStepRemainsFiniteAfterCorruptedStateIsSanitized() {
        VehicleState state = new VehicleState();
        state.vx = Double.NaN;
        state.vz = Double.POSITIVE_INFINITY;
        state.yaw = Double.NEGATIVE_INFINITY;
        state.yawRate = Double.NaN;
        state.engineTorqueNm = Double.POSITIVE_INFINITY;
        state.massKg = Double.NaN;
        state.throttle = 1.0;

        new PhysicsEngine().step(state);

        assertTrue(Double.isFinite(state.x));
        assertTrue(Double.isFinite(state.z));
        assertTrue(Double.isFinite(state.vx));
        assertTrue(Double.isFinite(state.vz));
        assertTrue(Double.isFinite(state.yaw));
        assertTrue(Double.isFinite(state.yawRate));
    }
}
