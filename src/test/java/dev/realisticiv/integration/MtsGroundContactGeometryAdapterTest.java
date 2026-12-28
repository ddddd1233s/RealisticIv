package dev.realisticiv.integration;

import static org.junit.Assert.*;

import org.junit.Test;

public class MtsGroundContactGeometryAdapterTest {
    private static MtsVehicleKinematicsReader.Snapshot kinematics(
            double hx, double hy, double hz, double sx, double sy, double sz) {
        return new MtsVehicleKinematicsReader.Snapshot(
                1000, 1000, 0, 0, hx, hy, hz, sx, sy, sz,
                0, 0, 0, 0, 0, 0, 0, 0, 0);
    }

    @Test
    public void convertsLocalProbeToWorldUsingMtsAxisMapping() {
        MtsGroundContactReader.CornerContact[] contacts = MtsGroundContactReader.emptyCorners();
        contacts[0] = MtsGroundContactReader.fromValues(
                0, 2, -1, 3, true, false, false, true, false, false, false, 0);
        MtsGroundContactGeometryAdapter.Snapshot snapshot =
                MtsGroundContactGeometryAdapter.adapt(10, 20, 30,
                        kinematics(0, 0, 1, 1, 0, 0), contacts);

        assertEquals(12, snapshot.getProbe(0).worldX, 1e-12);
        assertEquals(19, snapshot.getProbe(0).worldY, 1e-12);
        assertEquals(33, snapshot.getProbe(0).worldZ, 1e-12);
        assertTrue(snapshot.getProbe(0).grounded);
        assertTrue(snapshot.getProbe(0).valid);
        assertTrue(snapshot.getProbe(0).tireRoadContactCandidate);
    }

    @Test
    public void transformsProbeThroughPitchedAndRolledFrame() {
        MtsGroundContactReader.CornerContact[] contacts = MtsGroundContactReader.emptyCorners();
        contacts[0] = MtsGroundContactReader.fromValues(
                0, 0, 2, 3, false, true, false, false, false, false, false, 0);
        double inv = 1.0 / Math.sqrt(2.0);
        MtsGroundContactGeometryAdapter.Snapshot snapshot =
                MtsGroundContactGeometryAdapter.adapt(1, 2, 3,
                        kinematics(0, inv, inv, 1, 0, 0), contacts);

        assertEquals(1, snapshot.getProbe(0).worldX, 1e-12);
        assertEquals(2 + 5 * inv, snapshot.getProbe(0).worldY, 1e-12);
        assertEquals(3 + inv, snapshot.getProbe(0).worldZ, 1e-12);
        assertTrue(snapshot.getProbe(0).airborne);
    }

    @Test
    public void missingProbeRemainsInvalidAndDoesNotInventWorldPoint() {
        MtsGroundContactGeometryAdapter.Snapshot snapshot =
                MtsGroundContactGeometryAdapter.adapt(0, 0, 0,
                        kinematics(0, 0, 1, 1, 0, 0),
                        MtsGroundContactReader.emptyCorners());
        assertFalse(snapshot.getProbe(2).valid);
        assertTrue(Double.isNaN(snapshot.getProbe(2).worldX));
    }


    @Test
    public void liquidBoxProbeIsNotPublishedAsCurrentWorldGroundPoint() {
        MtsGroundContactReader.CornerContact[] contacts = MtsGroundContactReader.emptyCorners();
        contacts[0] = MtsGroundContactReader.fromValues(
                0, 2, -1, 3, true, false, false, true, false, false, true, 0.2);
        MtsGroundContactGeometryAdapter.Snapshot snapshot =
                MtsGroundContactGeometryAdapter.adapt(10, 20, 30,
                        kinematics(0, 0, 1, 1, 0, 0), contacts);

        assertFalse(snapshot.getProbe(0).valid);
        assertFalse(snapshot.getProbe(0).tireRoadContactCandidate);
        assertTrue(Double.isNaN(snapshot.getProbe(0).worldX));
        assertTrue(snapshot.getProbe(0).usingLiquidBoxes);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsWrongContactSlotCount() {
        MtsGroundContactGeometryAdapter.adapt(0, 0, 0,
                kinematics(0, 0, 1, 1, 0, 0),
                new MtsGroundContactReader.CornerContact[3]);
    }
}
