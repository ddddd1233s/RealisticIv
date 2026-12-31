package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class TireRelaxationStateTest {
    @Test
    public void firstSampleInitializesWithoutArtificialLag() {
        TireRelaxationState state = new TireRelaxationState();
        TireRelaxationState.Result result = state.update(0.2, 0.1,
                20.0, 1.0 / 60.0, 0.5, 0.7);
        assertEquals(0.2, result.slipRatio, 0.0);
        assertEquals(0.1, result.slipAngleRad, 0.0);
        assertEquals(1.0, result.longitudinalBlend, 0.0);
        assertEquals(1.0, result.lateralBlend, 0.0);
    }

    @Test
    public void slipBuildsOverRollingDistanceInsteadOfJumpingInstantly() {
        TireRelaxationState state = new TireRelaxationState();
        state.update(0.0, 0.0, 20.0, 1.0 / 60.0, 0.5, 0.8);
        TireRelaxationState.Result result = state.update(0.4, 0.2,
                20.0, 1.0 / 60.0, 0.5, 0.8);
        assertTrue(result.slipRatio > 0.0 && result.slipRatio < 0.4);
        assertTrue(result.slipAngleRad > 0.0 && result.slipAngleRad < 0.2);
        assertTrue(result.longitudinalBlend > result.lateralBlend);
    }

    @Test
    public void longerRelaxationLengthRespondsMoreSlowly() {
        TireRelaxationState shortState = new TireRelaxationState();
        TireRelaxationState longState = new TireRelaxationState();
        shortState.update(0.0, 0.0, 15.0, 0.02, 0.2, 0.2);
        longState.update(0.0, 0.0, 15.0, 0.02, 1.0, 1.0);
        double shortResponse = shortState.update(0.5, 0.3,
                15.0, 0.02, 0.2, 0.2).slipRatio;
        double longResponse = longState.update(0.5, 0.3,
                15.0, 0.02, 1.0, 1.0).slipRatio;
        assertTrue(shortResponse > longResponse);
    }

    @Test
    public void standstillClearsOldSlipImmediately() {
        TireRelaxationState state = new TireRelaxationState();
        state.update(0.4, 0.3, 10.0, 0.02, 0.5, 0.5);
        TireRelaxationState.Result stopped = state.update(0.0, 0.0,
                0.0, 0.02, 0.5, 0.5);
        assertEquals(0.0, stopped.slipRatio, 0.0);
        assertEquals(0.0, stopped.slipAngleRad, 0.0);
    }

    @Test
    public void resetRequiresFreshInitialization() {
        TireRelaxationState state = new TireRelaxationState();
        state.update(0.4, 0.2, 10.0, 0.02, 0.5, 0.5);
        state.reset();
        assertFalse(state.isInitialized());
        assertEquals(0.0, state.getSlipRatio(), 0.0);
        assertEquals(0.0, state.getSlipAngleRad(), 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsInvalidRelaxationLength() {
        new TireRelaxationState().update(0.1, 0.1,
                10.0, 0.02, 0.0, 0.5);
    }
}
