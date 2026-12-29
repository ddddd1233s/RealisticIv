package dev.realisticiv.integration;

import dev.realisticiv.physics.WheelRotationState;
import dev.realisticiv.physics.FourWheelSolver;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsWheelSolverInputAdapterTest {
    private static final class MtsWheelRotationStateFixture {
        final WheelRotationState state = new WheelRotationState();
    }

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

    @Test
    public void physicalWheelRotationSurvivesFreshMtsTelemetryAdaptation() {
        MtsWheelContactReader.CornerContact[] corners = MtsWheelContactReader.emptyCorners();
        MtsWheelRotationStateFixture fixture = new MtsWheelRotationStateFixture();
        MtsWheelSolverInputAdapter.AdaptedWheels first =
                MtsWheelSolverInputAdapter.adapt(corners, fixture.state);
        first.inputs[0].wheelAngularVelocityRadps = 18.0;
        first.inputs[0].wheelAngularPositionRad = 42.0;
        first.inputs[3].wheelAngularVelocityRadps = -6.0;
        first.inputs[3].wheelAngularPositionRad = -12.0;
        first.commitRotationState();

        MtsWheelSolverInputAdapter.AdaptedWheels next =
                MtsWheelSolverInputAdapter.adapt(corners, fixture.state);

        assertEquals(18.0, next.inputs[0].wheelAngularVelocityRadps, 0.0);
        assertEquals(42.0, next.inputs[0].wheelAngularPositionRad, 0.0);
        assertEquals(-6.0, next.inputs[3].wheelAngularVelocityRadps, 0.0);
        assertEquals(-12.0, next.inputs[3].wheelAngularPositionRad, 0.0);
        assertTrue(Double.isNaN(next.wheelCircumferentialSpeedMps[0]));
    }


    @Test
    public void mtsTelemetryPlaceholdersNeverClaimMeasuredTireOrSuspensionInputs() {
        MtsWheelContactReader.CornerContact[] corners = MtsWheelContactReader.emptyCorners();
        for (int i = 0; i < 4; i++) corners[i] = new MtsWheelContactReader.CornerContact(
                i, 1, 0.0, 0.0, i < 2 ? 1.0 : -1.0, 1.0, 0.3, 0.8, 100.0, 100.0);
        MtsWheelSolverInputAdapter.AdaptedWheels adapted =
                MtsWheelSolverInputAdapter.adapt(corners, new WheelRotationState());
        for (FourWheelSolver.WheelInput input : adapted.inputs) {
            assertFalse(input.hasMeasuredSuspensionState);
            assertFalse(input.hasMeasuredSlipState);
            assertFalse(input.hasCalibratedSurfaceGrip);
            assertFalse(input.hasIndependentWheelSpinState);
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
