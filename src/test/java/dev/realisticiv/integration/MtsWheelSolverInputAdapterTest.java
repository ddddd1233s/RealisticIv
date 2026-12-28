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
        }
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
