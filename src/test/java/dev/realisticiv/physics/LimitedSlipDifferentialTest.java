package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class LimitedSlipDifferentialTest {
    @Test
    public void openDifferentialLimitsBothWheelsToWeakestTraction() {
        LimitedSlipDifferential.Result result =
                LimitedSlipDifferential.allocate(200.0, 30.0, 100.0, 1.0, 0.0);
        assertEquals(30.0, result.leftTorqueNm, 1.0e-9);
        assertEquals(30.0, result.rightTorqueNm, 1.0e-9);
        assertEquals(60.0, result.transmittedTorqueNm, 1.0e-9);
        assertEquals(140.0, result.unusedRequestedTorqueNm, 1.0e-9);
    }

    @Test
    public void limitedSlipBiasesTorqueTowardHigherTractionWheel() {
        LimitedSlipDifferential.Result result =
                LimitedSlipDifferential.allocate(200.0, 30.0, 100.0, 3.0, 0.0);
        assertEquals(30.0, result.leftTorqueNm, 1.0e-9);
        assertEquals(90.0, result.rightTorqueNm, 1.0e-9);
        assertEquals(120.0, result.transmittedTorqueNm, 1.0e-9);
        assertTrue(result.rightTorqueNm / result.leftTorqueNm <= 3.0 + 1.0e-9);
    }

    @Test
    public void preloadAllowsAdditionalTorqueBiasBeforeRatioLimit() {
        LimitedSlipDifferential.Result result =
                LimitedSlipDifferential.allocate(100.0, 20.0, 100.0, 2.0, 10.0);
        assertEquals(20.0, result.leftTorqueNm, 1.0e-9);
        assertEquals(50.0, result.rightTorqueNm, 1.0e-9);
        assertEquals(70.0, result.transmittedTorqueNm, 1.0e-9);
        assertTrue(result.rightTorqueNm <= 2.0 * result.leftTorqueNm + 10.0 + 1.0e-9);
    }

    @Test
    public void swapsOutputWhenRightWheelHasLessTraction() {
        LimitedSlipDifferential.Result result =
                LimitedSlipDifferential.allocate(120.0, 100.0, 30.0, 3.0, 0.0);
        assertEquals(90.0, result.leftTorqueNm, 1.0e-9);
        assertEquals(30.0, result.rightTorqueNm, 1.0e-9);
    }

    @Test
    public void reverseTorqueKeepsItsSign() {
        LimitedSlipDifferential.Result result =
                LimitedSlipDifferential.allocate(-120.0, 30.0, 100.0, 3.0, 0.0);
        assertEquals(-30.0, result.leftTorqueNm, 1.0e-9);
        assertEquals(-90.0, result.rightTorqueNm, 1.0e-9);
    }

    @Test
    public void zeroTractionWheelCannotTransmitTorque() {
        LimitedSlipDifferential.Result result =
                LimitedSlipDifferential.allocate(100.0, 0.0, 100.0, 5.0, 20.0);
        assertEquals(0.0, result.transmittedTorqueNm, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsBiasBelowOpenDifferentialRatio() {
        LimitedSlipDifferential.allocate(100.0, 50.0, 50.0, 0.5, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNonFiniteWheelCapacity() {
        LimitedSlipDifferential.allocate(100.0, Double.NaN, 50.0, 2.0, 0.0);
    }
}
