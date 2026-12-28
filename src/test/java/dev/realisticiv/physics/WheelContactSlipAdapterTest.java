package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class WheelContactSlipAdapterTest {
    @Test
    public void pureRollingHasZeroSlipAfterYawVelocityCorrection() {
        // Contact point at +X, positive Y-axis yaw gives -Z tangential speed.
        // Wheel tread speed is set to the resulting longitudinal contact speed.
        WheelContactSlipAdapter.Result r=WheelContactSlipAdapter.calculate(
                0,0,0, 0,2,0, 3,0,0,
                0,0,-1, 1,0,0,
                6.0,1.0);
        assertEquals(6.0,r.contactVelocity.longitudinalMetresPerSecond,1.0e-12);
        assertEquals(0.0,r.tireSlip.longitudinalSlipRatio,1.0e-12);
    }

    @Test
    public void independentWheelSpinExposesWheelspin() {
        WheelContactSlipAdapter.Result r=WheelContactSlipAdapter.calculate(
                4,0,0, 0,0,0, 0,0,0,
                1,0,0, 0,0,1,
                12,0.5);
        assertEquals(6.0,r.tireSlip.wheelCircumferentialSpeedMps,1.0e-12);
        assertEquals(0.3333333333333333,r.tireSlip.longitudinalSlipRatio,1.0e-12);
    }

    @Test
    public void lateralContactMotionProducesSlipAngle() {
        WheelContactSlipAdapter.Result r=WheelContactSlipAdapter.calculate(
                10,0,2, 0,0,0, 0,0,0,
                1,0,0, 0,0,1,
                20,0.5);
        assertTrue(r.tireSlip.slipAngleRad>0.0);
        assertEquals(Math.atan2(2.0,10.0),r.tireSlip.slipAngleRad,1.0e-12);
    }
}
