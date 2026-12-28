package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class SuspensionKinematicsTest {
    @Test
    public void derivesCompressionFromMeasuredSuspensionLength() {
        SuspensionKinematics state = new SuspensionKinematics();
        SuspensionKinematics.Result result = state.update(0.60, 0.52, 0.20, 0.10, 0.02);
        assertEquals(0.08, result.rawCompressionM, 1.0e-12);
        assertEquals(0.08, result.compressionM, 1.0e-12);
        assertEquals(0.0, result.compressionVelocityMps, 0.0);
        assertTrue(result.valid);
    }

    @Test
    public void compressionVelocityUsesMeasuredTimestep() {
        SuspensionKinematics state = new SuspensionKinematics();
        state.update(0.60, 0.55, 0.20, 0.10, 0.02);
        SuspensionKinematics.Result result = state.update(0.60, 0.51, 0.20, 0.10, 0.02);
        assertEquals(2.0, result.compressionVelocityMps, 1.0e-12);
    }

    @Test
    public void reboundProducesNegativeCompressionVelocity() {
        SuspensionKinematics state = new SuspensionKinematics();
        state.update(0.60, 0.50, 0.20, 0.10, 0.02);
        SuspensionKinematics.Result result = state.update(0.60, 0.54, 0.20, 0.10, 0.02);
        assertEquals(-2.0, result.compressionVelocityMps, 1.0e-12);
    }

    @Test
    public void clampsCompressionAndDroopWithoutLosingRawMeasurement() {
        SuspensionKinematics state = new SuspensionKinematics();
        SuspensionKinematics.Result bump = state.update(0.60, 0.30, 0.15, 0.08, 0.02);
        assertEquals(0.30, bump.rawCompressionM, 1.0e-12);
        assertEquals(0.15, bump.compressionM, 1.0e-12);
        SuspensionKinematics.Result droop = state.update(0.60, 0.80, 0.15, 0.08, 0.02);
        assertEquals(-0.20, droop.rawCompressionM, 1.0e-12);
        assertEquals(-0.08, droop.compressionM, 1.0e-12);
    }

    @Test
    public void invalidationReseedsHistoryWithoutVelocitySpike() {
        SuspensionKinematics state = new SuspensionKinematics();
        state.update(0.60, 0.50, 0.20, 0.10, 0.02);
        state.invalidate();
        SuspensionKinematics.Result result = state.update(0.60, 0.40, 0.20, 0.10, 0.02);
        assertEquals(0.0, result.compressionVelocityMps, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNonPositiveMeasuredLength() {
        new SuspensionKinematics().update(0.60, 0.0, 0.20, 0.10, 0.02);
    }

 
    @Test
    public void overflowingVelocitySampleIsRejectedWithoutAdvancingHistory() {
        SuspensionKinematics state = new SuspensionKinematics();
        state.update(1.0, 0.5, Double.MAX_VALUE, Double.MAX_VALUE, 1.0);
        try {
            state.update(1.0, Double.MAX_VALUE, Double.MAX_VALUE,
                    Double.MAX_VALUE, Double.MIN_VALUE);
            fail("Expected non-finite compression velocity to be rejected");
        } catch (IllegalArgumentException expected) {
            SuspensionKinematics.Result next = state.update(
                    1.0, 0.4, Double.MAX_VALUE, Double.MAX_VALUE, 1.0);
            assertEquals(0.1, next.compressionVelocityMps, 1.0e-12);
        }
    }

    @Test
    public void rejectsOverflowingRawCompression() {
        try {
            new SuspensionKinematics().update(Double.MAX_VALUE, Double.MIN_VALUE,
                    Double.MAX_VALUE, Double.MAX_VALUE, 0.02);
            fail("Expected invalid raw compression to be rejected");
        } catch (IllegalArgumentException expected) {
            // Expected: subtraction cannot be represented as a finite double.
        }
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsInvalidTimestep() {
        new SuspensionKinematics().update(0.60, 0.50, 0.20, 0.10, Double.NaN);
    }
}
