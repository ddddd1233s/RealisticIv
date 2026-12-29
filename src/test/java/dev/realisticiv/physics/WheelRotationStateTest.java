package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class WheelRotationStateTest {
    private FourWheelSolver.WheelInput[] inputs() {
        FourWheelSolver.WheelInput[] result = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) result[i] = new FourWheelSolver.WheelInput();
        return result;
    }

    @Test
    public void restoresAllFourCornerSpeedsAndAngles() {
        WheelRotationState state = new WheelRotationState();
        FourWheelSolver.WheelInput[] solved = inputs();
        for (int i = 0; i < 4; i++) {
            solved[i].wheelAngularVelocityRadps = 2.0 + i;
            solved[i].wheelAngularPositionRad = 10.0 + i;
        }
        state.captureFrom(solved);
        assertTrue(state.isInitialized());

        FourWheelSolver.WheelInput[] nextTick = inputs();
        state.applyTo(nextTick);
        for (int i = 0; i < 4; i++) {
            assertEquals(2.0 + i, nextTick[i].wheelAngularVelocityRadps, 0.0);
            assertEquals(10.0 + i, nextTick[i].wheelAngularPositionRad, 0.0);
        }
    }

    @Test
    public void invalidCaptureDoesNotPartiallyReplaceAnyCorner() {
        WheelRotationState state = new WheelRotationState();
        FourWheelSolver.WheelInput[] original = inputs();
        for (int i = 0; i < 4; i++) {
            original[i].wheelAngularVelocityRadps = 5.0 + i;
            original[i].wheelAngularPositionRad = 20.0 + i;
        }
        state.captureFrom(original);

        FourWheelSolver.WheelInput[] invalid = inputs();
        invalid[0].wheelAngularVelocityRadps = 99.0;
        invalid[3].wheelAngularPositionRad = Double.NaN;
        try {
            state.captureFrom(invalid);
            fail("Expected invalid wheel state rejection");
        } catch (IllegalArgumentException expected) {
            assertEquals(5.0, state.getAngularVelocityRadps(0), 0.0);
            assertEquals(20.0, state.getAngularPositionRad(0), 0.0);
            assertEquals(8.0, state.getAngularVelocityRadps(3), 0.0);
            assertEquals(23.0, state.getAngularPositionRad(3), 0.0);
        }
    }

    @Test
    public void capturesDetachedSolverResultArraysAtomically() {
        WheelRotationState state = new WheelRotationState();
        double[] speeds = {3.0, 4.0, 5.0, 6.0};
        double[] positions = {30.0, 40.0, 50.0, 60.0};
        state.captureFrom(speeds, positions);
        speeds[0] = 999.0;
        positions[3] = 999.0;
        assertEquals(3.0, state.getAngularVelocityRadps(0), 0.0);
        assertEquals(60.0, state.getAngularPositionRad(3), 0.0);
        assertTrue(state.isInitialized());

        double[] invalidSpeeds = {7.0, 8.0, Double.NaN, 10.0};
        try {
            state.captureFrom(invalidSpeeds, positions);
            fail("Expected invalid wheel snapshot rejection");
        } catch (IllegalArgumentException expected) {
            assertEquals(3.0, state.getAngularVelocityRadps(0), 0.0);
            assertEquals(6.0, state.getAngularVelocityRadps(3), 0.0);
            assertEquals(30.0, state.getAngularPositionRad(0), 0.0);
            assertEquals(60.0, state.getAngularPositionRad(3), 0.0);
        }
    }

    @Test
    public void resetClearsOnlyThisVehiclesFourWheelState() {
        WheelRotationState first = new WheelRotationState();
        WheelRotationState second = new WheelRotationState();
        FourWheelSolver.WheelInput[] values = inputs();
        values[1].wheelAngularVelocityRadps = 12.0;
        values[1].wheelAngularPositionRad = 30.0;
        first.captureFrom(values);
        second.captureFrom(values);

        first.reset();
        assertFalse(first.isInitialized());
        assertTrue(second.isInitialized());

        assertEquals(0.0, first.getAngularVelocityRadps(1), 0.0);
        assertEquals(0.0, first.getAngularPositionRad(1), 0.0);
        assertEquals(12.0, second.getAngularVelocityRadps(1), 0.0);
        assertEquals(30.0, second.getAngularPositionRad(1), 0.0);
    }
}
