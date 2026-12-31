package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class CenterDifferentialTest {
    @Test
    public void preservesNominalSplitWhenBothAxlesHaveGrip() {
        CenterDifferential.Result result = CenterDifferential.allocate(
                1000, 2000, 2000, 0.4, 1.0, 0.0);
        assertEquals(400, result.frontTorqueNm, 1.0e-9);
        assertEquals(600, result.rearTorqueNm, 1.0e-9);
        assertEquals(1000, result.transmittedTorqueNm, 1.0e-9);
    }

    @Test
    public void openCenterDifferentialCannotExceedLowGripAxleCapacity() {
        CenterDifferential.Result result = CenterDifferential.allocate(
                1000, 200, 2000, 0.5, 1.0, 0.0);
        assertEquals(200, result.frontTorqueNm, 1.0e-9);
        assertEquals(200, result.rearTorqueNm, 1.0e-9);
        assertEquals(600, result.unusedRequestedTorqueNm, 1.0e-9);
    }

    @Test
    public void lockingBiasMovesTorqueTowardHigherTractionAxle() {
        CenterDifferential.Result result = CenterDifferential.allocate(
                1000, 200, 2000, 0.5, 3.0, 0.0);
        assertEquals(200, result.frontTorqueNm, 1.0e-9);
        assertEquals(600, result.rearTorqueNm, 1.0e-9);
        assertEquals(800, result.transmittedTorqueNm, 1.0e-9);
    }

    @Test
    public void preloadAllowsAdditionalTorqueDifferenceWithinCapacity() {
        CenterDifferential.Result result = CenterDifferential.allocate(
                1000, 200, 2000, 0.5, 2.0, 100.0);
        assertEquals(200, result.frontTorqueNm, 1.0e-9);
        assertEquals(500, result.rearTorqueNm, 1.0e-9);
    }

    @Test
    public void biasesTowardFrontWhenFrontAxleHasMoreGrip() {
        CenterDifferential.Result result = CenterDifferential.allocate(
                1000, 2000, 200, 0.5, 3.0, 0.0);
        assertEquals(600, result.frontTorqueNm, 1.0e-9);
        assertEquals(200, result.rearTorqueNm, 1.0e-9);
    }

    @Test
    public void preservesReverseTorqueSign() {
        CenterDifferential.Result result = CenterDifferential.allocate(
                -600, 1000, 1000, 0.4, 2.0, 0.0);
        assertEquals(-240, result.frontTorqueNm, 1.0e-9);
        assertEquals(-360, result.rearTorqueNm, 1.0e-9);
    }

    @Test
    public void rejectsInvalidParametersAndNeverExceedsAxleCapacities() {
        try {
            CenterDifferential.allocate(500, 100, 100, 1.0, 2.0, 0.0);
            fail("Expected invalid nominal split rejection");
        } catch (IllegalArgumentException expected) { }

        CenterDifferential.Result result = CenterDifferential.allocate(
                5000, 300, 900, 0.5, 4.0, 0.0);
        assertTrue(Math.abs(result.frontTorqueNm) <= 300.0);
        assertTrue(Math.abs(result.rearTorqueNm) <= 900.0);
        assertTrue(result.transmittedTorqueNm <= 1200.0);
    }
}
