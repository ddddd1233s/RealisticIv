package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsWheelContactReaderTest {
    @Test
    public void emptySnapshotHasFourStableCornerSlots() {
        MtsWheelContactReader.CornerContact[] corners =
                MtsWheelContactReader.emptyCorners();
        assertEquals(4, corners.length);
        for (int i = 0; i < 4; i++) {
            assertNotNull(corners[i]);
            assertEquals(i, corners[i].cornerIndex);
            assertEquals(0, corners[i].contactCount);
            assertTrue(Double.isNaN(corners[i].x));
        }
    }

    @Test
    public void nullVehicleProducesFourEmptyCorners() throws Exception {
        MtsWheelContactReader.CornerContact[] corners =
                MtsWheelContactReader.readCorners(null);
        assertEquals(4, corners.length);
        for (MtsWheelContactReader.CornerContact corner : corners) {
            assertEquals(0, corner.contactCount);
        }
    }
}
