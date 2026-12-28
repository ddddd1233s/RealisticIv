package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class WheelSpinStateTest {
    @Test
    public void rollingSeedUsesSignedLongitudinalSpeed() {
        WheelSpinState wheel = new WheelSpinState();
        wheel.seedRolling(12.0, 0.4);
        assertEquals(30.0, wheel.getAngularVelocityRadps(), 1.0e-12);
        wheel.seedRolling(-4.0, 0.4);
        assertEquals(-10.0, wheel.getAngularVelocityRadps(), 1.0e-12);
    }

    @Test
    public void driveTorqueAcceleratesIndependentWheelState() {
        WheelSpinState wheel = new WheelSpinState();
        double acceleration = wheel.step(120.0, 0.0, 0.0, 2.0, 0.1);
        assertEquals(60.0, acceleration, 1.0e-12);
        assertEquals(6.0, wheel.getAngularVelocityRadps(), 1.0e-12);
    }

    @Test
    public void roadReactionTorqueSlowsDrivenWheel() {
        WheelSpinState wheel = new WheelSpinState(10.0);
        wheel.step(0.0, 0.0, -20.0, 2.0, 0.1);
        assertEquals(9.0, wheel.getAngularVelocityRadps(), 1.0e-12);
    }

    @Test
    public void brakeStopsWheelWithoutReversingIt() {
        WheelSpinState wheel = new WheelSpinState(2.0);
        wheel.step(0.0, 100.0, 0.0, 1.0, 0.1);
        assertEquals(0.0, wheel.getAngularVelocityRadps(), 0.0);
    }

    @Test
    public void brakeHoldsStationaryWheelAgainstSubThresholdTorque() {
        WheelSpinState wheel = new WheelSpinState();
        wheel.step(5.0, 10.0, 0.0, 1.0, 0.05);
        assertEquals(0.0, wheel.getAngularVelocityRadps(), 0.0);
    }

    @Test
    public void driveTorqueCanOvercomeBrakeTorque() {
        WheelSpinState wheel = new WheelSpinState();
        wheel.step(30.0, 10.0, 0.0, 1.0, 0.1);
        assertEquals(2.0, wheel.getAngularVelocityRadps(), 1.0e-12);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNegativeBrakeTorque() {
        new WheelSpinState().step(0.0, -1.0, 0.0, 1.0, 0.1);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsInvalidRadiusWhenSeeding() {
        new WheelSpinState().seedRolling(1.0, 0.0);
    }

    @Test
    public void overflowingRollingSeedIsRejectedWithoutChangingState() {
        WheelSpinState wheel = new WheelSpinState(3.0);
        try {
            wheel.seedRolling(Double.MAX_VALUE, Double.MIN_VALUE);
            fail("Expected overflowing seed to be rejected");
        } catch (IllegalArgumentException expected) {
            assertEquals(3.0, wheel.getAngularVelocityRadps(), 0.0);
        }
    }

    @Test
    public void overflowingCombinedTorqueIsRejectedWithoutChangingState() {
        assertStepRejectedWithoutMutation(new WheelSpinState(4.0),
                Double.MAX_VALUE, 0.0, Double.MAX_VALUE, 1.0, 0.1);
    }

    @Test
    public void overflowingAccelerationIsRejectedWithoutChangingState() {
        assertStepRejectedWithoutMutation(new WheelSpinState(4.0),
                Double.MAX_VALUE, 0.0, 0.0, Double.MIN_VALUE, 1.0);
    }

    @Test
    public void overflowingAngularVelocityDeltaIsRejectedWithoutChangingState() {
        assertStepRejectedWithoutMutation(new WheelSpinState(4.0),
                Double.MAX_VALUE, 0.0, 0.0, 1.0, 2.0);
    }

    @Test
    public void overflowingNextAngularVelocityIsRejectedWithoutChangingState() {
        assertStepRejectedWithoutMutation(new WheelSpinState(Double.MAX_VALUE),
                Double.MAX_VALUE, 0.0, 0.0, 1.0, 1.0);
    }

    private static void assertStepRejectedWithoutMutation(WheelSpinState wheel,
            double driveTorqueNm, double brakeTorqueNm, double roadReactionTorqueNm,
            double inertiaKgM2, double dtSeconds) {
        double before = wheel.getAngularVelocityRadps();
        try {
            wheel.step(driveTorqueNm, brakeTorqueNm, roadReactionTorqueNm,
                    inertiaKgM2, dtSeconds);
            fail("Expected non-finite integration result to be rejected");
        } catch (IllegalArgumentException expected) {
            assertEquals(before, wheel.getAngularVelocityRadps(), 0.0);
        }
    }

}
