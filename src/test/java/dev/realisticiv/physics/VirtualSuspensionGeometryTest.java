package dev.realisticiv.physics;

import static org.junit.Assert.*;

import org.junit.Test;

public class VirtualSuspensionGeometryTest {
    @Test
    public void derivesCompressionAndDamperVelocityFromMovingHub() {
        VirtualSuspensionGeometry suspension = new VirtualSuspensionGeometry(
                0, 0, 0, 0, 0, 0.60, 0.05);
        VirtualSuspensionGeometry.Result first =
                suspension.update(0, 0, 0.52, 0.20, 0.10, 0.02);
        assertTrue(first.valid);
        assertEquals(0.60, suspension.getRestLengthM(), 1e-12);
        assertEquals(0.08, first.rawCompressionM, 1e-12);
        assertEquals(0.08, first.compressionM, 1e-12);
        assertEquals(0.0, first.compressionVelocityMps, 0.0);

        VirtualSuspensionGeometry.Result second =
                suspension.update(0, 0, 0.48, 0.20, 0.10, 0.02);
        assertEquals(2.0, second.compressionVelocityMps, 1e-12);
    }

    @Test
    public void reboundAndDroopUseTheRestAxis() {
        VirtualSuspensionGeometry suspension = new VirtualSuspensionGeometry(
                0, 0, 0, 0, 0, 0.60, 0.05);
        suspension.update(0, 0, 0.50, 0.20, 0.10, 0.02);
        VirtualSuspensionGeometry.Result rebound =
                suspension.update(0, 0, 0.54, 0.20, 0.10, 0.02);
        assertEquals(-2.0, rebound.compressionVelocityMps, 1e-12);

        VirtualSuspensionGeometry.Result droop =
                suspension.update(0, 0, 0.80, 0.20, 0.08, 0.02);
        assertEquals(-0.20, droop.rawCompressionM, 1e-12);
        assertEquals(-0.08, droop.compressionM, 1e-12);
    }

    @Test
    public void rejectsLateralHubMotionAndReseedsDamperHistory() {
        VirtualSuspensionGeometry suspension = new VirtualSuspensionGeometry(
                0, 0, 0, 0, 0, 0.60, 0.02);
        suspension.update(0, 0, 0.55, 0.20, 0.10, 0.02);
        VirtualSuspensionGeometry.Result invalid =
                suspension.update(0.10, 0, 0.50, 0.20, 0.10, 0.02);
        assertFalse(invalid.valid);
        assertTrue(invalid.lateralDeviationM > 0.02);

        VirtualSuspensionGeometry.Result reseeded =
                suspension.update(0, 0, 0.45, 0.20, 0.10, 0.02);
        assertTrue(reseeded.valid);
        assertEquals(0.0, reseeded.compressionVelocityMps, 0.0);
    }

    @Test
    public void clampsTravelWithoutDiscardingRawCompression() {
        VirtualSuspensionGeometry suspension = new VirtualSuspensionGeometry(
                0, 0, 0, 0, 0, 0.60, 0.05);
        VirtualSuspensionGeometry.Result result =
                suspension.update(0, 0, 0.30, 0.15, 0.08, 0.02);
        assertEquals(0.30, result.rawCompressionM, 1e-12);
        assertEquals(0.15, result.compressionM, 1e-12);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsZeroRestLength() {
        new VirtualSuspensionGeometry(1, 2, 3, 1, 2, 3, 0.01);
    }
}
