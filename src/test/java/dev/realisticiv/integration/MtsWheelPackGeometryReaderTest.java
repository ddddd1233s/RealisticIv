package dev.realisticiv.integration;

import static org.junit.Assert.*;
import org.junit.Test;

public class MtsWheelPackGeometryReaderTest {
    @Test
    public void capturesFourPackWheelDimensionsAndReferencePoints() {
        double[][] points = {
            new double[] {1.0, -0.2, 1.4}, new double[] {-1.0, -0.2, 1.4},
            new double[] {1.0, -0.2, -1.3}, new double[] {-1.0, -0.2, -1.3}
        };
        MtsWheelPackGeometryReader.Snapshot snapshot =
                MtsWheelPackGeometryReader.adapt(points,
                        new double[] {0.25, 0.25, 0.26, 0.26},
                        new double[] {0.72, 0.72, 0.70, 0.70},
                        new int[] {1, 1, 1, 1});
        assertEquals(4, snapshot.getValidDimensionCornerCount());
        assertEquals(0.36, snapshot.getCorner(0).radiusNative, 1.0E-9);
        assertEquals(0.25, snapshot.getCorner(0).widthNative, 1.0E-9);
        assertTrue(snapshot.getCorner(2).positionValid);
    }

    @Test
    public void missingAndInvalidPackValuesRemainUnavailable() {
        MtsWheelPackGeometryReader.Snapshot snapshot =
                MtsWheelPackGeometryReader.adapt(new double[4][3],
                        new double[] {0.2, Double.NaN, -1, 0.2},
                        new double[] {0.6, 0.6, 0.6, 0.0},
                        new int[] {1, 1, 1, 0});
        assertTrue(snapshot.getCorner(0).dimensionsValid);
        assertFalse(snapshot.getCorner(1).dimensionsValid);
        assertFalse(snapshot.getCorner(2).dimensionsValid);
        assertFalse(snapshot.getCorner(3).dimensionsValid);
        assertEquals(1, snapshot.getValidDimensionCornerCount());
    }

    @Test
    public void appliesPackGeometryInSolverAxisOrderAndPreservesUnknowns() {
        double[][] points = {
            new double[] {1.1, -0.3, 1.6}, new double[] {-1.1, -0.3, 1.6},
            new double[] {1.0, -0.3, -1.4}, new double[] {-1.0, -0.3, -1.4}
        };
        MtsWheelPackGeometryReader.Snapshot snapshot =
                MtsWheelPackGeometryReader.adapt(points,
                        new double[] {0.24, Double.NaN, 0.25, 0.25},
                        new double[] {0.68, 0.68, 0.70, 0.70},
                        new int[] {1, 1, 1, 1});
        dev.realisticiv.physics.FourWheelSolver.WheelConfig[] configs =
                new dev.realisticiv.physics.FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) configs[i] =
                new dev.realisticiv.physics.FourWheelSolver.WheelConfig();
        double defaultRadius = configs[1].wheelRadiusM;
        MtsWheelPackGeometryReader.applyToSolverConfigs(snapshot, configs);
        assertEquals(1.6, configs[0].xM, 1.0E-9);
        assertEquals(1.1, configs[0].yM, 1.0E-9);
        assertEquals(0.34, configs[0].wheelRadiusM, 1.0E-9);
        assertEquals(defaultRadius, configs[1].wheelRadiusM, 1.0E-9);
        assertEquals(-1.4, configs[2].xM, 1.0E-9);
    }

    @Test
    public void rejectsWrongCornerArraySizes() {
        try {
            MtsWheelPackGeometryReader.adapt(new double[3][3],
                    new double[4], new double[4], new int[4]);
            fail("expected validation failure");
        } catch (IllegalArgumentException expected) { }
    }
}
