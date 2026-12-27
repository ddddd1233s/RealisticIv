package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsWheelUnitsTest {
    @Test
    public void mtsHeightIsWheelDiameterNotRadius() {
        assertEquals(0.35, MtsWheelUnits.radiusMetersFromHeight(0.70), 1.0e-12);
    }

    @Test
    public void angularVelocityIsConvertedFromPerTickToPerSecond() {
        assertEquals(20.0, MtsWheelUnits.radiansPerSecondFromAngularVelocity(1.0), 1.0e-12);
        assertEquals(-10.0, MtsWheelUnits.radiansPerSecondFromAngularVelocity(-0.5), 1.0e-12);
    }

    @Test
    public void invalidGeometryAndKinematicsAreRejected() {
        assertTrue(Double.isNaN(MtsWheelUnits.radiusMetersFromHeight(0.0)));
        assertTrue(Double.isNaN(MtsWheelUnits.radiusMetersFromHeight(Double.NaN)));
        assertTrue(Double.isNaN(MtsWheelUnits.radiansPerSecondFromAngularVelocity(Double.POSITIVE_INFINITY)));
    }
}
