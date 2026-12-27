package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsVehicleKinematicsReaderTest {
    public static class Point {
        public double x;
        public double y;
        public double z;
        Point(double x, double y, double z) {
            this.x = x; this.y = y; this.z = z;
        }
    }

    public static class Rotation {
        public Point angles = new Point(11.0, 22.0, 33.0);
    }

    public static class ParentVehicle {
        public double currentMass = 1250.0;
        public double axialVelocity = 4.5;
        public Point headingVector = new Point(0.0, 0.0, 1.0);
        public double getMass() { return 1300.0; }
    }

    public static class Vehicle extends ParentVehicle {
        public double groundVelocity = 5.25;
        public Rotation rotation = new Rotation();
    }

    @Test
    public void readsInheritedMassAndVelocityAlongWithOrientation() throws Exception {
        MtsVehicleKinematicsReader.Snapshot state =
                MtsVehicleKinematicsReader.read(new Vehicle());
        assertEquals(1300.0, state.reportedMass, 0.0);
        assertEquals(1250.0, state.currentMass, 0.0);
        assertEquals(4.5, state.axialVelocity, 0.0);
        assertEquals(5.25, state.groundVelocity, 0.0);
        assertEquals(1.0, state.headingZ, 0.0);
        assertEquals(11.0, state.angleX, 0.0);
        assertEquals(22.0, state.angleY, 0.0);
        assertEquals(33.0, state.angleZ, 0.0);
    }

    @Test
    public void nullVehicleReturnsNoSnapshot() throws Exception {
        assertNull(MtsVehicleKinematicsReader.read(null));
    }
}
