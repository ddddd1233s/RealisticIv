package dev.realisticiv.integration;

import static org.junit.Assert.*;

import org.junit.Test;

public class MtsGroundContactReaderTest {
    @Test
    public void preservesStableCornerSlotsAndLocalProbeCoordinates() {
        MtsGroundContactReader.CornerContact[] contacts = {
                MtsGroundContactReader.fromValues(0, -1, -0.5, 2,
                        true, false, false, true, false, false, false, 0),
                MtsGroundContactReader.fromValues(1, 1, -0.5, 2,
                        true, false, false, true, false, false, false, 0),
                MtsGroundContactReader.fromValues(2, -1, -0.5, -2,
                        false, true, false, false, false, false, false, 0),
                MtsGroundContactReader.fromValues(3, 1, -0.5, -2,
                        true, false, true, false, true, false, false, 0.2)
        };

        assertEquals(0, contacts[0].cornerIndex);
        assertEquals(-1, contacts[0].localX, 0);
        assertTrue(contacts[0].isUsableGroundContact());
        assertFalse(contacts[2].isUsableGroundContact());
        assertTrue(contacts[2].airborne);
        assertFalse(contacts[3].isUsableGroundContact());
        assertTrue(contacts[3].blockedVertically);
        assertTrue(contacts[3].collided);
    }

    @Test
    public void zeroSentinelAndNonFiniteCoordinatesAreNotValidPoints() {
        MtsGroundContactReader.CornerContact zero =
                MtsGroundContactReader.fromValues(0, 0, 0, 0,
                        true, false, false, true, false, false, false, 0);
        MtsGroundContactReader.CornerContact nan =
                MtsGroundContactReader.fromValues(1, Double.NaN, -1, 2,
                        true, false, false, true, false, false, false, 0);

        assertFalse(zero.pointValid);
        assertFalse(nan.pointValid);
        assertFalse(zero.isUsableGroundContact());
        assertFalse(nan.isUsableGroundContact());
    }

    @Test
    public void liquidAndEntityContactsAreNotTireRoadContacts() {
        MtsGroundContactReader.CornerContact liquid =
                MtsGroundContactReader.fromValues(0, 1, -1, 2,
                        true, false, false, true, false, false, true, 0.3);
        MtsGroundContactReader.CornerContact entity =
                MtsGroundContactReader.fromValues(1, 1, -1, 2,
                        true, false, false, true, false, true, false, 0);

        assertFalse(liquid.isUsableGroundContact());
        assertTrue(liquid.usingLiquidBoxes);
        assertFalse(entity.isUsableGroundContact());
        assertTrue(entity.contactedEntity);
    }

    @Test
    public void emptySnapshotHasFourInvalidSlotsAndNeutralFlags() {
        MtsGroundContactReader.CornerContact[] empty = MtsGroundContactReader.emptyCorners();
        assertEquals(4, empty.length);
        for (int i = 0; i < empty.length; i++) {
            assertEquals(i, empty[i].cornerIndex);
            assertFalse(empty[i].pointValid);
            assertFalse(empty[i].airborne);
            assertFalse(empty[i].usingLiquidBoxes);
            assertFalse(empty[i].contactedEntity);
            assertFalse(empty[i].isUsableGroundContact());
        }
    }
}
