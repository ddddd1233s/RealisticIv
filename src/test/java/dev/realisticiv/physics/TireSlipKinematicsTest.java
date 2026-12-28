package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class TireSlipKinematicsTest {
    @Test
    public void pureRollingHasZeroSlipInForwardMotion() {
        TireSlipKinematics.Result r = TireSlipKinematics.calculate(20.0, 0.5, 10.0, 0.0);
        assertEquals(10.0, r.wheelCircumferentialSpeedMps, 1.0e-12);
        assertEquals(0.0, r.longitudinalSlipRatio, 1.0e-12);
        assertEquals(0.0, r.slipAngleRad, 1.0e-12);
    }

    @Test
    public void pureRollingHasZeroSlipInReverseMotion() {
        TireSlipKinematics.Result r = TireSlipKinematics.calculate(-20.0, 0.5, -10.0, 0.0);
        assertEquals(0.0, r.longitudinalSlipRatio, 1.0e-12);
    }

    @Test
    public void wheelspinProducesPositiveLongitudinalSlip() {
        TireSlipKinematics.Result r = TireSlipKinematics.calculate(30.0, 0.5, 10.0, 0.0);
        assertEquals(1.0 / 3.0, r.longitudinalSlipRatio, 1.0e-12);
    }

    @Test
    public void brakingLockupProducesNegativeLongitudinalSlip() {
        TireSlipKinematics.Result r = TireSlipKinematics.calculate(0.0, 0.5, 10.0, 0.0);
        assertEquals(-1.0, r.longitudinalSlipRatio, 1.0e-12);
    }

    @Test
    public void lateralVelocityProducesSignedSlipAngle() {
        TireSlipKinematics.Result r = TireSlipKinematics.calculate(20.0, 0.5, 10.0, 2.0);
        TireSlipKinematics.Result opposite = TireSlipKinematics.calculate(20.0, 0.5, 10.0, -2.0);
        assertEquals(Math.atan2(2.0, 10.0), r.slipAngleRad, 1.0e-12);
        assertEquals(-r.slipAngleRad, opposite.slipAngleRad, 1.0e-12);
    }

    @Test
    public void lowSpeedRegularizationRemainsFiniteAtStandstill() {
        TireSlipKinematics.Result r = TireSlipKinematics.calculate(0.0, 0.4, 0.0, 0.2);
        assertEquals(0.0, r.longitudinalSlipRatio, 0.0);
        assertTrue(Double.isFinite(r.slipAngleRad));
        assertEquals(Math.atan2(0.2, 1.0), r.slipAngleRad, 1.0e-12);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsZeroRadius() {
        TireSlipKinematics.calculate(0.0, 0.0, 0.0, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNonFiniteContactSpeed() {
        TireSlipKinematics.calculate(0.0, 0.4, Double.NaN, 0.0);
    }

    @Test
    public void oppositeExtremeFiniteSpeedsKeepSlipRatioFinite() {
        TireSlipKinematics.Result r = TireSlipKinematics.calculate(
                Double.MAX_VALUE, 1.0, -Double.MAX_VALUE, 0.0);
        assertEquals(2.0, r.longitudinalSlipRatio, 1.0e-12);
        assertTrue(Double.isFinite(r.slipAngleRad));
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsOverflowInWheelCircumferentialSpeed() {
        TireSlipKinematics.calculate(Double.MAX_VALUE, 2.0, 0.0, 0.0);
    }

    @Test
    public void extremeLateralSpeedProducesFiniteSlipAngle() {
        TireSlipKinematics.Result r = TireSlipKinematics.calculate(
                0.0, 0.4, 1.0, Double.MAX_VALUE);
        assertTrue(Double.isFinite(r.slipAngleRad));
        assertEquals(Math.PI / 2.0, r.slipAngleRad, 1.0e-12);
    }
}
