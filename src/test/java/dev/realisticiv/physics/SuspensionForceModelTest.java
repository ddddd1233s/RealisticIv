package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class SuspensionForceModelTest {
    @Test
    public void compressionAndReboundUseDifferentDamperRates() {
        SuspensionForceModel.Result compression = SuspensionForceModel.calculate(
                0.10, 0.50, 30000.0, 0.0, 4000.0, 2500.0,
                0.24, 120000.0, 0.0);
        SuspensionForceModel.Result rebound = SuspensionForceModel.calculate(
                0.10, -0.50, 30000.0, 0.0, 4000.0, 2500.0,
                0.24, 120000.0, 0.0);
        assertEquals(3000.0, compression.springForceN, 1.0e-9);
        assertEquals(2000.0, compression.dampingForceN, 1.0e-9);
        assertEquals(-1250.0, rebound.dampingForceN, 1.0e-9);
        assertEquals(1750.0, rebound.totalForceN, 1.0e-9);
        assertTrue(compression.totalForceN > rebound.totalForceN);
    }

    @Test
    public void bumpStopAddsProgressiveForceOnlyAfterEngagement() {
        SuspensionForceModel.Result before = SuspensionForceModel.calculate(
                0.20, 0.0, 30000.0, 10000.0, 4000.0, 2500.0,
                0.24, 120000.0, 50000.0);
        SuspensionForceModel.Result engaged = SuspensionForceModel.calculate(
                0.28, 0.0, 30000.0, 10000.0, 4000.0, 2500.0,
                0.24, 120000.0, 50000.0);
        assertEquals(0.0, before.bumpStopForceN, 0.0);
        assertEquals(4800.0 + 80.0, engaged.bumpStopForceN, 1.0e-9);
        assertTrue(engaged.totalForceN > before.totalForceN);
    }

    @Test
    public void reboundDampingCannotPullTheTireBelowZeroSupport() {
        SuspensionForceModel.Result result = SuspensionForceModel.calculate(
                0.01, -10.0, 20000.0, 0.0, 4000.0, 5000.0,
                0.24, 120000.0, 0.0);
        assertTrue(result.dampingForceN < 0.0);
        assertEquals(0.0, result.totalForceN, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNegativeSpringRate() {
        SuspensionForceModel.calculate(0.1, 0.0, -1.0, 0.0,
                4000.0, 2500.0, 0.24, 120000.0, 0.0);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNonFiniteSuspensionCalibration() {
        SuspensionForceModel.calculate(0.1, Double.NaN, 30000.0, 0.0,
                4000.0, 2500.0, 0.24, 120000.0, 0.0);
    }
}
