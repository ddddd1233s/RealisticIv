package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class ContactPointVelocityTest {
    @Test
    public void zeroAngularVelocityMatchesChassisTranslation() {
        ContactPointVelocity.Result r=ContactPointVelocity.calculate(
                5,0,2, 0,0,0, 1,0,1, 1,0,0, 0,0,1);
        assertEquals(5.0,r.longitudinalMetresPerSecond,1.0e-12);
        assertEquals(2.0,r.lateralMetresPerSecond,1.0e-12);
    }

    @Test
    public void yawRateAddsTangentialVelocityAtOffset() {
        ContactPointVelocity.Result r=ContactPointVelocity.calculate(
                0,0,0, 0,2,0, 3,0,0, 1,0,0, 0,0,1);
        assertEquals(0.0,r.longitudinalMetresPerSecond,1.0e-12);
        assertEquals(-6.0,r.lateralMetresPerSecond,1.0e-12);
    }

    @Test
    public void projectsOntoSteeredWheelAxes() {
        double q=Math.sqrt(0.5);
        ContactPointVelocity.Result r=ContactPointVelocity.calculate(
                4,0,0, 0,0,0, 0,0,0, q,0,q, -q,0,q);
        assertEquals(2.0*Math.sqrt(2.0),r.longitudinalMetresPerSecond,1.0e-12);
        assertEquals(-2.0*Math.sqrt(2.0),r.lateralMetresPerSecond,1.0e-12);
    }

    @Test(expected=IllegalArgumentException.class)
    public void rejectsZeroWheelAxis() {
        ContactPointVelocity.calculate(0,0,0,0,0,0,0,0,0,0,0,0,0,0,1);
    }

    @Test(expected=IllegalArgumentException.class)
    public void rejectsNonFiniteInput() {
        ContactPointVelocity.calculate(Double.NaN,0,0,0,0,0,0,0,0,1,0,0,0,0,1);
    }

    @Test
    public void normalizesVeryLargeFiniteWheelAxesWithoutOverflow() {
        ContactPointVelocity.Result r=ContactPointVelocity.calculate(
                3,0,4, 0,0,0, 0,0,0, 1.0e308,0,1.0e308, 0,1.0e308,0);
        assertEquals(7.0/Math.sqrt(2.0),r.longitudinalMetresPerSecond,1.0e-12);
        assertEquals(0.0,r.lateralMetresPerSecond,1.0e-12);
        assertTrue(Double.isFinite(r.worldXMetresPerSecond));
    }

    @Test(expected=IllegalArgumentException.class)
    public void rejectsOverflowInAngularCrossOffset() {
        ContactPointVelocity.calculate(0,0,0, 0,1.0e308,0, 0,0,1.0e308,
                1,0,0, 0,0,1);
    }

    @Test(expected=IllegalArgumentException.class)
    public void rejectsOverflowInProjectedContactSpeed() {
        ContactPointVelocity.calculate(Double.MAX_VALUE,0,Double.MAX_VALUE, 0,0,0, 0,0,0,
                1,0,1, 0,0,1);
    }

    @Test
    public void normalizesAxisWhoseUnscaledNormWouldOverflow() {
        ContactPointVelocity.Result r=ContactPointVelocity.calculate(
                1,0,0,0,0,0,0,0,0,
                Double.MAX_VALUE,Double.MAX_VALUE,Double.MAX_VALUE,0,0,1);
        assertEquals(1.0/Math.sqrt(3.0),r.longitudinalMetresPerSecond,1.0e-12);
        assertEquals(0.0,r.lateralMetresPerSecond,1.0e-12);
    }
}
