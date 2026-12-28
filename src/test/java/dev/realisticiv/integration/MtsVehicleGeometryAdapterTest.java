package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsVehicleGeometryAdapterTest {
    private static MtsVehicleKinematicsReader.Snapshot kinematics(
            double hx, double hy, double hz, double sx, double sy, double sz) {
        return new MtsVehicleKinematicsReader.Snapshot(
                1000, 1000, 0, 0,
                hx, hy, hz, sx, sy, sz,
                0, 0, 0, 0, 0, 0, 0, 0, 0);
    }

    @Test
    public void mapsMtsXToSideYToUpAndZToHeading() {
        double[][] points = {
            { 2, 1, 3 }, { -2, 1, 3 }, { 2, 1, -3 }, { -2, 1, -3 }
        };
        MtsVehicleGeometryAdapter.Snapshot snapshot =
                MtsVehicleGeometryAdapter.adapt(10, 20, 30,
                        kinematics(0, 0, 1, 1, 0, 0), points, new double[4]);
        assertEquals(12, snapshot.getWheel(0).worldX, 1e-12);
        assertEquals(21, snapshot.getWheel(0).worldY, 1e-12);
        assertEquals(33, snapshot.getWheel(0).worldZ, 1e-12);
        assertEquals(-2, snapshot.getWheel(1).localX, 1e-12);
        assertTrue(snapshot.getWheel(0).valid);
    }

    @Test
    public void preservesStableFlFrRlRrSlotsAndAirborneGeometry() {
        double[][] points = {
            { 1, 0, 2 }, { -1, 0, 2 }, { 1, 0, -2 }, { -1, 0, -2 }
        };
        MtsVehicleGeometryAdapter.Snapshot snapshot =
                MtsVehicleGeometryAdapter.adapt(0, 0, 0,
                        kinematics(1, 0, 0, 0, 1, 0), points, new double[4]);
        for (int i = 0; i < 4; i++) {
            assertEquals(i, snapshot.getWheel(i).cornerIndex);
            assertTrue(snapshot.getWheel(i).valid);
        }
    }

    @Test
    public void convertsPitchedAndRolledWorldBasis() {
        double inv = 1.0 / Math.sqrt(2.0);
        double[][] points = {{0, 2, 3}, null, null, null};
        MtsVehicleGeometryAdapter.Snapshot snapshot =
                MtsVehicleGeometryAdapter.adapt(5, 6, 7,
                        kinematics(0, inv, inv, 1, 0, 0), points, new double[4]);
        assertEquals(5, snapshot.getWheel(0).worldX, 1e-12);
        assertEquals(6 + 5 * inv, snapshot.getWheel(0).worldY, 1e-12);
        assertEquals(7 + 1 * inv, snapshot.getWheel(0).worldZ, 1e-12);
        assertFalse(snapshot.getWheel(1).valid);
    }

    @Test
    public void explicitSteeringRotatesOnlyTheSelectedWheelAxes() {
        double[][] points = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
        double[] steering = {Math.PI / 2, 0, 0, 0};
        MtsVehicleGeometryAdapter.Snapshot snapshot =
                MtsVehicleGeometryAdapter.adapt(0, 0, 0,
                        kinematics(1, 0, 0, 0, 1, 0), points, steering);
        assertEquals(0, snapshot.getWheel(0).forwardX, 1e-12);
        assertEquals(1, snapshot.getWheel(0).forwardY, 1e-12);
        assertEquals(1, snapshot.getWheel(1).forwardX, 1e-12);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsInvalidVehicleOrigin() {
        MtsVehicleGeometryAdapter.adapt(Double.NaN, 0, 0,
                kinematics(1, 0, 0, 0, 1, 0), new double[4][3], new double[4]);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsMissingCornerSlots() {
        MtsVehicleGeometryAdapter.adapt(0, 0, 0,
                kinematics(1, 0, 0, 0, 1, 0), new double[3][3], new double[4]);
    }
}
