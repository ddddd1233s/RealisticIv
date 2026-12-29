package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class FourWheelSuspensionKinematicsTest {
    private double[] four(double value) { return new double[] {value, value, value, value}; }

    @Test
    public void computesIndependentCompressionAndDamperVelocityForEachCorner() {
        FourWheelSuspensionKinematics tracker = new FourWheelSuspensionKinematics();
        double[] rest = four(0.50);
        double[] measured = new double[] {0.45, 0.46, 0.47, 0.48};
        FourWheelSuspensionKinematics.Result first = tracker.update(100, rest, measured,
                four(0.20), four(0.10), 0.05);
        assertEquals(0.05, first.getCompressionM(0), 1.0e-9);
        assertEquals(0.02, first.getCompressionM(3), 1.0e-9);
        assertEquals(0.0, first.getCompressionVelocityMps(0), 0.0);
        measured = new double[] {0.43, 0.46, 0.49, 0.50};
        FourWheelSuspensionKinematics.Result second = tracker.update(101, rest, measured,
                four(0.20), four(0.10), 0.05);
        assertEquals(0.4, second.getCompressionVelocityMps(0), 1.0e-9);
        assertEquals(-0.2, second.getCompressionVelocityMps(2), 1.0e-9);
    }

    @Test
    public void clampsTravelAndDoesNotAdvanceHistoryOnInvalidCorner() {
        FourWheelSuspensionKinematics tracker = new FourWheelSuspensionKinematics();
        tracker.update(1, four(0.5), four(0.5), four(0.1), four(0.1), 0.05);
        try {
            tracker.update(2, four(0.5), new double[] {0.4, 0.4, Double.NaN, 0.4},
                    four(0.1), four(0.1), 0.05);
            fail("NaN corner must reject whole sample");
        } catch (IllegalArgumentException expected) { }
        FourWheelSuspensionKinematics.Result next = tracker.update(2, four(0.5),
                new double[] {0.45, 0.50, 0.50, 0.50}, four(0.1), four(0.1), 0.05);
        assertEquals(1.0, next.getCompressionVelocityMps(0), 1.0e-9);
        assertEquals(0.0, next.getCompressionVelocityMps(1), 0.0);
        assertEquals(0.1, tracker.update(3, four(0.5),
                new double[] {0.1, 0.1, 0.1, 0.1}, four(0.1), four(0.1), 0.05)
                .getCompressionM(0), 1.0e-9);
    }

    @Test
    public void duplicateOrOlderTickIsRejectedAndInvalidationReseedsHistory() {
        FourWheelSuspensionKinematics tracker = new FourWheelSuspensionKinematics();
        tracker.update(9, four(0.5), four(0.5), four(0.2), four(0.2), 0.05);
        try {
            tracker.update(9, four(0.5), four(0.4), four(0.2), four(0.2), 0.05);
            fail("Duplicate tick must be rejected");
        } catch (IllegalArgumentException expected) { }
        tracker.invalidate();
        FourWheelSuspensionKinematics.Result seeded = tracker.update(1, four(0.5),
                four(0.4), four(0.2), four(0.2), 0.05);
        assertEquals(0.0, seeded.getCompressionVelocityMps(0), 0.0);
    }
}
