package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class LongitudinalResistanceModelTest {
    @Test
    public void aerodynamicDragScalesWithSquareOfSpeed() {
        double atTen = LongitudinalResistanceModel.opposingForceNewtons(10, 1200, 0.3, 2.2, 0);
        double atTwenty = LongitudinalResistanceModel.opposingForceNewtons(20, 1200, 0.3, 2.2, 0);
        assertEquals(4.0, atTwenty / atTen, 1.0e-12);
    }

    @Test
    public void resistanceReversesDirectionWhenVehicleReverses() {
        double forward = LongitudinalResistanceModel.opposingForceNewtons(12, 1200, 0.3, 2.2, 0.015);
        double reverse = LongitudinalResistanceModel.opposingForceNewtons(-12, 1200, 0.3, 2.2, 0.015);
        assertEquals(-forward, reverse, 1.0e-10);
    }

    @Test
    public void noMovingResistanceAtZeroSpeed() {
        assertEquals(0.0, LongitudinalResistanceModel.opposingForceNewtons(
                0, 1200, 0.3, 2.2, 0.015), 0.0);
    }

    @Test
    public void rejectsInvalidInputs() {
        try {
            LongitudinalResistanceModel.opposingForceNewtons(Double.NaN, 1200, 0.3, 2.2, 0.015);
            fail("NaN speed must be rejected");
        } catch (IllegalArgumentException expected) { }
    }
}
