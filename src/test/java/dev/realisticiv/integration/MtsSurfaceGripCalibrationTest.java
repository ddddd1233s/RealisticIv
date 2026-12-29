package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsSurfaceGripCalibrationTest {
    private MtsTerrainContactAdapter.Contact terrain(double slipperiness, boolean solid, boolean liquid) {
        return new MtsTerrainContactAdapter.Contact(0, true, 0, 0, 0, 0, 0, 0,
                0, true, 0, "Y", true, 0, 1, 0, solid, liquid, slipperiness);
    }

    private MtsTerrainContactAdapter.Snapshot snapshot(MtsTerrainContactAdapter.Contact[] contacts) {
        return new MtsTerrainContactAdapter.Snapshot(contacts);
    }

    @Test
    public void resolvesOnlyExplicitlyCalibratedSolidGroundContact() {
        MtsSurfaceGripCalibration calibration =
                new MtsSurfaceGripCalibration(new double[] {0.6, 0.98}, new double[] {0.9, 0.18}, 1.0e-5);
        MtsGroundContactReader.CornerContact ground = MtsGroundContactReader.fromValues(0,
                1, -0.5, 2, true, false, false, true, false, false, false, 0);
        assertEquals(0.9, calibration.resolve(terrain(0.6, true, false), ground), 0.0);
        assertTrue(Double.isNaN(calibration.resolve(terrain(0.7, true, false), ground)));
        assertTrue(Double.isNaN(calibration.resolve(terrain(0.6, false, false), ground)));
        assertTrue(Double.isNaN(calibration.resolve(terrain(0.6, true, true), ground)));
    }

    @Test
    public void appliesPerCornerAndClearsUncalibratedGrip() {
        MtsSurfaceGripCalibration calibration =
                new MtsSurfaceGripCalibration(new double[] {0.6}, new double[] {1.1}, 1.0e-5);
        MtsTerrainContactAdapter.Contact[] contacts = new MtsTerrainContactAdapter.Contact[4];
        MtsGroundContactReader.CornerContact[] ground = new MtsGroundContactReader.CornerContact[4];
        FourWheelSolver.WheelInput[] inputs = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            contacts[i] = terrain(i == 0 ? 0.6 : 0.98, true, false);
            ground[i] = MtsGroundContactReader.fromValues(i, 1, -0.5, i + 1,
                    true, false, false, true, false, false, false, 0);
            inputs[i] = new FourWheelSolver.WheelInput();
            inputs[i].surfaceGrip = 0.0;
        }
        assertEquals(1, calibration.applyToInputs(snapshot(contacts), ground, inputs));
        assertEquals(1.1, inputs[0].surfaceGrip, 0.0);
        assertTrue(inputs[0].hasCalibratedSurfaceGrip);
        for (int i = 1; i < 4; i++) {
            assertEquals(0.0, inputs[i].surfaceGrip, 0.0);
            assertFalse(inputs[i].hasCalibratedSurfaceGrip);
        }
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsOverlappingCalibrationBands() {
        new MtsSurfaceGripCalibration(new double[] {0.6, 0.600001},
                new double[] {1.0, 0.8}, 0.001);
    }
}
