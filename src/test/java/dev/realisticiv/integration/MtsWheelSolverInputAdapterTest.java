package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsWheelSolverInputAdapterTest {
    @Test
    public void emptyMtsCornersBecomeFourNonContactSolverInputs() {
        MtsWheelSolverInputAdapter.AdaptedWheels adapted =
                MtsWheelSolverInputAdapter.adapt(MtsWheelContactReader.emptyCorners());
        assertEquals(4, adapted.configs.length);
        assertEquals(4, adapted.inputs.length);
        for (int i = 0; i < 4; i++) {
            assertFalse(adapted.inputs[i].inContact);
            assertEquals(0.0, adapted.inputs[i].surfaceGrip, 0.0);
            assertEquals(0.0, adapted.inputs[i].wheelAngularVelocityRadps, 0.0);
            assertTrue(Double.isNaN(adapted.wheelCircumferentialSpeedMps[i]));
        }
    }

    @Test
    public void validContactKeepsMtsAnimationSpeedDiagnosticOnly() {
        MtsWheelContactReader.CornerContact[] corners = MtsWheelContactReader.emptyCorners();
        corners[0] = new MtsWheelContactReader.CornerContact(
                0, 1, 0.4, 0.2, 1.1, 0.5, 0.3, 0.8, 123.0, 456.0);

        MtsWheelSolverInputAdapter.AdaptedWheels adapted =
                MtsWheelSolverInputAdapter.adapt(corners);

        assertTrue(adapted.inputs[0].inContact);
        assertEquals(0.4, adapted.configs[0].wheelRadiusM, 1.0e-12);
        // Physical spin is independent; the MTS animation value is not copied.
        assertEquals(0.0, adapted.inputs[0].wheelAngularVelocityRadps, 0.0);
        // 0.4 m radius * 10 rad/s animation telemetry = 4 m/s diagnostic.
        assertEquals(4.0, adapted.wheelCircumferentialSpeedMps[0], 1.0e-12);
        assertTrue(Double.isNaN(adapted.wheelCircumferentialSpeedMps[1]));
        assertEquals(0.0, adapted.inputs[0].surfaceGrip, 0.0);
        assertEquals(0.0, adapted.inputs[0].slipRatio, 0.0);
        assertEquals(0.0, adapted.inputs[0].slipAngleRad, 0.0);
        assertEquals(0.0, adapted.inputs[0].compressionM, 0.0);
        assertEquals(0.0, adapted.inputs[0].compressionVelocityMps, 0.0);
        assertFalse(adapted.inputs[1].inContact);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsWrongCornerCount() {
        MtsWheelSolverInputAdapter.adapt(new MtsWheelContactReader.CornerContact[3]);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsNullCornerSlot() {
        MtsWheelContactReader.CornerContact[] corners = MtsWheelContactReader.emptyCorners();
        corners[2] = null;
        MtsWheelSolverInputAdapter.adapt(corners);
    }
}
