package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsVehicleKinematicsDeltaTest {
    @Test
    public void computesNativeUnitDeltaBetweenSnapshots() throws Exception {
        MtsVehicleKinematicsReader.Snapshot before =
                MtsVehicleKinematicsReader.read(vehicle(1.0, 2.0, 3.0, 4.0, 5.0));
        MtsVehicleKinematicsReader.Snapshot after =
                MtsVehicleKinematicsReader.read(vehicle(1.5, 1.0, 3.25, 4.5, 7.0));

        MtsVehicleKinematicsDelta delta = MtsVehicleKinematicsDelta.between(before, after);
        assertEquals(0.5, delta.motionX, 0.0);
        assertEquals(-1.0, delta.motionY, 0.0);
        assertEquals(0.25, delta.motionZ, 0.0);
        assertEquals(0.5, delta.axialVelocity, 0.0);
        assertEquals(2.0, delta.groundVelocity, 0.0);
        assertEquals(0.0, delta.rotationAngleX, 0.0);
        assertEquals(0.0, delta.orientationAngleY, 0.0);
    }

    @Test
    public void missingSnapshotReturnsNull() {
        assertNull(MtsVehicleKinematicsDelta.between(null, null));
    }

    private static Object vehicle(double mx, double my, double mz,
                                  double axial, double ground) {
        return new TestVehicle(mx, my, mz, axial, ground);
    }

    public static class Point {
        public double x, y, z;
        Point(double x, double y, double z) {
            this.x=x; this.y=y; this.z=z;
        }
    }
    public static class Angles { public Point angles = new Point(1, 2, 3); }
    public static class Orientation { public Point angles = new Point(4, 5, 6); }
    public static class TestVehicle {
        public Point headingVector = new Point(0, 0, 1);
        public Point sideVector = new Point(1, 0, 0);
        public Angles rotation = new Angles();
        public Orientation orientation = new Orientation();
        public Point motion;
        public double currentMass = 1000;
        public double axialVelocity;
        public double groundVelocity;
        TestVehicle(double x, double y, double z, double axial, double ground) {
            motion = new Point(x, y, z);
            axialVelocity = axial;
            groundVelocity = ground;
        }
        public double getMass() { return 1000; }
    }
    @Test
    public void overflowingDifferenceBecomesUnavailableInsteadOfInfinity() throws Exception {
        MtsVehicleKinematicsReader.Snapshot before =
                MtsVehicleKinematicsReader.read(vehicle(Double.MAX_VALUE, 0.0, 0.0, 0.0, 0.0));
        MtsVehicleKinematicsReader.Snapshot after =
                MtsVehicleKinematicsReader.read(vehicle(-Double.MAX_VALUE, 0.0, 0.0, 0.0, 0.0));

        MtsVehicleKinematicsDelta delta = MtsVehicleKinematicsDelta.between(before, after);
        assertTrue(Double.isNaN(delta.motionX));
        assertEquals(0.0, delta.motionY, 0.0);
    }

    @Test
    public void unavailableSourceSampleRemainsUnavailableInDelta() throws Exception {
        MtsVehicleKinematicsReader.Snapshot before =
                MtsVehicleKinematicsReader.read(vehicle(Double.NaN, 0.0, 0.0, 0.0, 0.0));
        MtsVehicleKinematicsReader.Snapshot after =
                MtsVehicleKinematicsReader.read(vehicle(1.0, 1.0, 0.0, 0.0, 0.0));

        MtsVehicleKinematicsDelta delta = MtsVehicleKinematicsDelta.between(before, after);
        assertTrue(Double.isNaN(delta.motionX));
        assertEquals(1.0, delta.motionY, 0.0);
    }

}
