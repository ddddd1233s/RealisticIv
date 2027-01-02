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
    public void steadySpeedCorneringProducesCentripetalLateralAcceleration() {
        ChassisAccelerationEstimator estimator = new ChassisAccelerationEstimator();
        double yaw0=0.0, yaw1=0.1, speed=10.0, dt=0.05;
        estimator.update(1, 0.0, speed, yaw0, dt);
        ChassisAccelerationEstimator.State state = estimator.update(2,
                speed*Math.sin(yaw1), speed*Math.cos(yaw1), yaw1, dt);
        assertTrue(state.valid);
        assertEquals(0.0, state.longitudinalMps2, 1.0e-9);
        assertEquals(20.0, state.lateralMps2, 1.0e-9);
    }

    @Test
    public void yawWraparoundUsesShortestAngularDelta() {
        ChassisAccelerationEstimator estimator = new ChassisAccelerationEstimator();
        double yaw0=Math.PI-0.02, yaw1=-Math.PI+0.02, dt=0.05, speed=8.0;
        estimator.update(1, speed*Math.sin(yaw0), speed*Math.cos(yaw0), yaw0, dt);
        ChassisAccelerationEstimator.State state = estimator.update(2,
                speed*Math.sin(yaw1), speed*Math.cos(yaw1), yaw1, dt);
        assertEquals(0.0, state.longitudinalMps2, 1.0e-8);
        // 0.04 rad yaw change over 0.05 s at 8 m/s = 6.4 m/s^2.
        assertEquals(6.4, state.lateralMps2, 1.0e-8);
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
        assertTrue(original.copy().update(2, 0, 0.1, 0, 1.0/60.0).valid);
        original.reset();
        assertFalse(original.update(2, 0, 0, 0, 1.0/60.0).valid);
    }
}
