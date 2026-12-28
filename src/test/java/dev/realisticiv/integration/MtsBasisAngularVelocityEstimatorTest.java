package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsBasisAngularVelocityEstimatorTest {
    @Test
    public void firstSampleOnlySeedsEstimator() {
        MtsBasisAngularVelocityEstimator e=new MtsBasisAngularVelocityEstimator();
        assertFalse(e.update(1,0,0,0,1,0,1.0).valid);
    }

    @Test
    public void estimatesWorldYawFromHeadingAndSideBasis() {
        MtsBasisAngularVelocityEstimator e=new MtsBasisAngularVelocityEstimator();
        e.update(1,0,0,0,1,0,1.0);
        MtsBasisAngularVelocityEstimator.Result r=e.update(0,1,0,-1,0,0,1.1);
        assertTrue(r.valid);
        assertEquals(0.0,r.worldXRadPerSecond,1.0e-8);
        assertEquals(0.0,r.worldYRadPerSecond,1.0e-8);
        assertEquals(Math.PI/2.0/0.1,r.worldZRadPerSecond,1.0e-7);
    }

    @Test
    public void extractsSignedAxisForExactHalfTurnWithDiagonalAxis() {
        MtsBasisAngularVelocityEstimator e=new MtsBasisAngularVelocityEstimator();
        e.update(1,0,0,0,1,0,1.0);
        // R(pi, (1,1,0)/sqrt(2)) = [[0,1,0],[1,0,0],[0,0,-1]].
        MtsBasisAngularVelocityEstimator.Result r=e.update(0,1,0,1,0,0,1.1);
        assertTrue(r.valid);
        double rate=Math.PI/0.1/Math.sqrt(2.0);
        assertEquals(rate,r.worldXRadPerSecond,1.0e-6);
        assertEquals(rate,r.worldYRadPerSecond,1.0e-6);
        assertEquals(0.0,r.worldZRadPerSecond,1.0e-6);
    }

    @Test
    public void preservesNegativeComponentForHalfTurnAxis() {
        MtsBasisAngularVelocityEstimator e=new MtsBasisAngularVelocityEstimator();
        e.update(1,0,0,0,1,0,1.0);
        // R(pi, (1,-1,0)/sqrt(2)) = [[0,-1,0],[-1,0,0],[0,0,-1]].
        MtsBasisAngularVelocityEstimator.Result r=e.update(0,-1,0,-1,0,0,1.1);
        assertTrue(r.valid);
        double rate=Math.PI/0.1/Math.sqrt(2.0);
        assertEquals(rate,r.worldXRadPerSecond,1.0e-6);
        assertEquals(-rate,r.worldYRadPerSecond,1.0e-6);
        assertEquals(0.0,r.worldZRadPerSecond,1.0e-6);
    }

    @Test
    public void rejectsNonOrthogonalBasisAndReseeds() {
        MtsBasisAngularVelocityEstimator e=new MtsBasisAngularVelocityEstimator();
        e.update(1,0,0,0,1,0,1.0);
        assertFalse(e.update(1,0,0,1,1,0,1.05).valid);
        assertFalse(e.update(1,0,0,0,1,0,1.1).valid);
        assertTrue(e.update(0,1,0,-1,0,0,1.2).valid);
    }

    @Test
    public void rejectsUnreasonableSampleGap() {
        MtsBasisAngularVelocityEstimator e=new MtsBasisAngularVelocityEstimator();
        e.update(1,0,0,0,1,0,1.0);
        assertFalse(e.update(0,1,0,-1,0,0,2.0).valid);
    }

    @Test
    public void resetRequiresFreshSeed() {
        MtsBasisAngularVelocityEstimator e=new MtsBasisAngularVelocityEstimator();
        e.update(1,0,0,0,1,0,1.0);
        e.reset();
        assertFalse(e.update(0,1,0,-1,0,0,1.1).valid);
    }
}
