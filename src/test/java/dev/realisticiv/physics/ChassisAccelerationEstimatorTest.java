package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class ChassisAccelerationEstimatorTest {
    @Test
    public void projectsWorldAccelerationIntoBodyAxes() {
        ChassisAccelerationEstimator estimator = new ChassisAccelerationEstimator();
        assertFalse(estimator.update(1, 0, 0, 0, 1.0/60.0).valid);
        ChassisAccelerationEstimator.State forward =
                estimator.update(2, 0, 0.1, 0, 1.0/60.0);
        assertTrue(forward.valid);
        assertEquals(6.0, forward.longitudinalMps2, 1.0e-9);
        assertEquals(0.0, forward.lateralMps2, 1.0e-9);
    }

    @Test
    public void yawRotatesAccelerationProjectionAndReverseRemainsSigned() {
        ChassisAccelerationEstimator estimator = new ChassisAccelerationEstimator();
        estimator.update(10, 0, 0, Math.PI/2, 0.05);
        ChassisAccelerationEstimator.State state =
                estimator.update(11, 0.2, 0, Math.PI/2, 0.05);
        assertEquals(4.0, state.longitudinalMps2, 1.0e-9);
        assertEquals(0.0, state.lateralMps2, 1.0e-9);
    }

    @Test
    public void rejectsDuplicateTicksWithoutChangingHistory() {
        ChassisAccelerationEstimator estimator = new ChassisAccelerationEstimator();
        estimator.update(4, 1, 2, 0, 1.0/60.0);
        try {
            estimator.update(4, 50, 60, 0, 1.0/60.0);
            fail("Expected duplicate tick rejection");
        } catch (IllegalArgumentException expected) { }
        ChassisAccelerationEstimator.State next =
                estimator.update(5, 1, 2.1, 0, 1.0/60.0);
        assertEquals(6.0, next.longitudinalMps2, 1.0e-9);
    }

    @Test
    public void copyAndResetAreIndependent() {
        ChassisAccelerationEstimator original = new ChassisAccelerationEstimator();
        original.update(1, 0, 0, 0, 1.0/60.0);
        ChassisAccelerationEstimator copy = original.copy();
        copy.update(2, 0, 0.1, 0, 1.0/60.0);
        assertFalse(original.copy().update(2, 0, 0.1, 0, 1.0/60.0).valid);
        original.reset();
        assertFalse(original.update(2, 0, 0, 0, 1.0/60.0).valid);
    }
}
