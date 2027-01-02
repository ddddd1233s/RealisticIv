package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class PhysicsEngineTransactionalStepTest {
    private FourWheelSolver.WheelConfig[] configs() {
        FourWheelSolver.WheelConfig[] result = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < result.length; i++) result[i] = new FourWheelSolver.WheelConfig();
        return result;
    }

    private FourWheelSolver.WheelInput[] noContacts() {
        FourWheelSolver.WheelInput[] result = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < result.length; i++) {
            result[i] = new FourWheelSolver.WheelInput();
            result[i].inContact = false;
        }
        return result;
    }

    private void assertStateUnchanged(VehicleState state, double x, double z,
            double vx, double vz, double yaw, double yawRate, double mass,
            double throttle, Surface surface) {
        assertEquals(x, state.x, 0.0);
        assertEquals(z, state.z, 0.0);
        assertEquals(vx, state.vx, 0.0);
        assertEquals(vz, state.vz, 0.0);
        assertEquals(yaw, state.yaw, 0.0);
        assertEquals(yawRate, state.yawRate, 0.0);
        assertEquals(mass, state.massKg, 0.0);
        assertEquals(throttle, state.throttle, 0.0);
        assertSame(surface, state.surface);
    }

    @Test
    public void basicStepRejectsOverflowWithoutPublishingAnyPartialOrSanitizedState() {
        VehicleState state = new VehicleState();
        state.z = Double.MAX_VALUE;
        state.vz = Double.MAX_VALUE;
        state.dragCoefficient = 0.0;
        state.massKg = Double.NaN;
        state.throttle = 0.75;
        double originalZ = state.z;
        double originalVz = state.vz;
        double originalMass = state.massKg;

        try {
            new PhysicsEngine().step(state);
            fail("unrepresentable position must reject the whole step");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("longitudinal resistance"));
        }

        assertStateUnchanged(state, 0.0, originalZ, 0.0, originalVz,
                0.0, 0.0, originalMass, 0.75, Surface.ASPHALT);
    }

    @Test
    public void wheelStepRejectsOverflowWithoutPublishingPartialState() {
        VehicleState state = new VehicleState();
        state.z = Double.MAX_VALUE;
        state.vz = Double.MAX_VALUE;
        state.massKg = Double.NaN;
        state.yawRate = 0.125;
        double originalZ = state.z;
        double originalVz = state.vz;
        double originalMass = state.massKg;

        try {
            new PhysicsEngine().stepWithWheels(state, configs(), noContacts());
            fail("unrepresentable position must reject the whole wheel step");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("world Z position"));
        }

        assertStateUnchanged(state, 0.0, originalZ, 0.0, originalVz,
                0.0, 0.125, originalMass, 0.0, Surface.ASPHALT);
    }

    @Test
    public void solverInputFailureDoesNotSanitizeOrMutateVehicleState() {
        VehicleState state = new VehicleState();
        state.x = 17.0;
        state.vz = -3.0;
        state.massKg = 900.0;
        FourWheelSolver.WheelInput[] invalid = noContacts();
        invalid[2] = null;

        try {
            new PhysicsEngine().stepWithWheels(state, configs(), invalid);
            fail("invalid solver input must reject the step");
        } catch (IllegalArgumentException expected) {
            // Expected: solver rejects the invalid wheel array entry.
        }

        assertEquals(17.0, state.x, 0.0);
        assertEquals(-3.0, state.vz, 0.0);
        assertEquals(900.0, state.massKg, 0.0);
    }

    @Test
    public void successfulStepStillCommitsSanitizedInputsAndIntegratedState() {
        VehicleState state = new VehicleState();
        state.throttle = 2.0;

        new PhysicsEngine().step(state);

        assertEquals(1.0, state.throttle, 0.0);
        assertTrue(state.vz > 0.0);
        assertTrue(Double.isFinite(state.x));
        assertTrue(Double.isFinite(state.z));
    }
}
