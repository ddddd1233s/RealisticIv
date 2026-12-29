package dev.realisticiv.integration;

import dev.realisticiv.physics.VehicleState;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsChassisStateAdapterTest {
    private static MtsVehicleKinematicsReader.Snapshot snapshot(
            double headingX, double headingZ, double motionX, double motionZ) {
        return new MtsVehicleKinematicsReader.Snapshot(
                1200, 1200, 0, 0,
                headingX, 0, headingZ, 1, 0, 0,
                0, 0, 0, 0, 0, 0,
                motionX, 0, motionZ);
    }

    private static MtsChassisVelocityAdapter.Velocity velocity(
            double headingX, double headingZ, double motionX, double motionZ) {
        return MtsChassisVelocityAdapter.adapt(
                snapshot(headingX, headingZ, motionX, motionZ));
    }

    @Test
    public void mapsPositionVelocityAndForwardHeadingIntoSolverState() {
        VehicleState state = new VehicleState();
        state.massKg = 1450;
        state.engineTorqueNm = 410;
        state.throttle = 0.65;

        assertTrue(MtsChassisStateAdapter.apply(snapshot(1, 1, 0.6, -0.2),
                velocity(1, 1, 0.6, -0.2), 30, -8, 0.75, state));

        assertEquals(30, state.x, 0);
        assertEquals(-8, state.z, 0);
        assertEquals(12, state.vx, 0);
        assertEquals(-4, state.vz, 0);
        assertEquals(Math.PI / 4, state.yaw, 1.0E-12);
        assertEquals(0.75, state.yawRate, 0);
        assertEquals(1450, state.massKg, 0);
        assertEquals(410, state.engineTorqueNm, 0);
        assertEquals(0.65, state.throttle, 0);
    }

    @Test
    public void preservesReverseHeadingSign() {
        VehicleState state = new VehicleState();
        assertTrue(MtsChassisStateAdapter.apply(snapshot(0, -1, 0, -0.35),
                velocity(0, -1, 0, -0.35), 0, 0, 0, state));
        assertEquals(Math.PI, state.yaw, 1.0E-12);
        assertEquals(-7, state.vz, 0);
    }

    @Test
    public void rejectsInvalidSampleWithoutPartiallyMutatingTarget() {
        VehicleState state = new VehicleState();
        state.x = 5;
        state.z = 6;
        state.vx = 7;
        state.vz = 8;
        state.yaw = 0.4;
        state.yawRate = 0.2;

        assertFalse(MtsChassisStateAdapter.apply(snapshot(0, 0, 0, 1),
                velocity(0, 0, 0, 1), 50, 60, 1, state));

        assertEquals(5, state.x, 0);
        assertEquals(6, state.z, 0);
        assertEquals(7, state.vx, 0);
        assertEquals(8, state.vz, 0);
        assertEquals(0.4, state.yaw, 0);
        assertEquals(0.2, state.yawRate, 0);
    }

    @Test
    public void rejectsNonFiniteVelocityAndPosition() {
        VehicleState state = new VehicleState();
        assertFalse(MtsChassisStateAdapter.apply(snapshot(0, 1, Double.NaN, 0),
                velocity(0, 1, Double.NaN, 0), 0, 0, 0, state));
        assertFalse(MtsChassisStateAdapter.apply(snapshot(0, 1, 0, 0),
                velocity(0, 1, 0, 0), Double.POSITIVE_INFINITY, 0, 0, state));
        assertEquals(0, state.vx, 0);
        assertEquals(0, state.x, 0);
    }

    @Test
    public void rejectsMissingOrInvalidInputs() {
        VehicleState state = new VehicleState();
        assertFalse(MtsChassisStateAdapter.apply(null, velocity(0, 1, 0, 0), 0, 0, 0, state));
        assertFalse(MtsChassisStateAdapter.apply(snapshot(0, 1, 0, 0), null, 0, 0, 0, state));
        assertFalse(MtsChassisStateAdapter.apply(snapshot(0, 1, 0, 0),
                velocity(0, 1, Double.NaN, 0), 0, 0, 0, state));
        assertFalse(MtsChassisStateAdapter.apply(snapshot(0, 1, 0, 0),
                velocity(0, 1, 0, 0), 0, 0, Double.NaN, state));
    }

    @Test
    public void copiedStateIsDetachedAndPreservesPhysicalConfiguration() {
        VehicleState original = new VehicleState();
        original.x = 12;
        original.vz = -9;
        original.engineTorqueNm = 525;
        original.surface = dev.realisticiv.physics.Surface.GRAVEL;

        VehicleState copy = MtsChassisStateAdapter.copyOf(original);
        assertNotSame(original, copy);
        assertEquals(12, copy.x, 0);
        assertEquals(-9, copy.vz, 0);
        assertEquals(525, copy.engineTorqueNm, 0);
        assertSame(original.surface, copy.surface);

        copy.x = 100;
        copy.engineTorqueNm = 1;
        assertEquals(12, original.x, 0);
        assertEquals(525, original.engineTorqueNm, 0);
    }
}
