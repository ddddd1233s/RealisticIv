package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsChassisVelocityAdapterTest {
    public static class Point {
        public double x, y, z;
        Point(double x, double y, double z) {
            this.x = x; this.y = y; this.z = z;
        }
    }

    public static class Rotation {
        public Point angles = new Point(0, 0, 0);
    }

    public static class Orientation {
        public Point angles = new Point(0, 0, 0);
    }

    public static class Vehicle {
        public double currentMass = 1000;
        public double axialVelocity = 0.5;
        public double groundVelocity = 0.5;
        public Point headingVector = new Point(0, 0, 1);
        public Point sideVector = new Point(1, 0, 0);
        public Point motion = new Point(0.25, 0, -0.5);
        public Rotation rotation = new Rotation();
        public Orientation orientation = new Orientation();
        public double getMass() { return 1000; }
    }

    @Test
    public void convertsMotionToSignedLocalMetresPerSecond() throws Exception {
        MtsVehicleKinematicsReader.Snapshot state =
                MtsVehicleKinematicsReader.read(new Vehicle());
        MtsChassisVelocityAdapter.Velocity velocity =
                MtsChassisVelocityAdapter.adapt(state);

        assertTrue(velocity.valid);
        assertEquals(5.0, velocity.worldXMetresPerSecond, 1.0E-12);
        assertEquals(0.0, velocity.worldYMetresPerSecond, 1.0E-12);
        assertEquals(-10.0, velocity.worldZMetresPerSecond, 1.0E-12);
        assertEquals(-10.0, velocity.longitudinalMetresPerSecond, 1.0E-12);
        assertEquals(5.0, velocity.lateralMetresPerSecond, 1.0E-12);
    }

    @Test
    public void preservesReverseSignUnlikeMtsAxialVelocity() throws Exception {
        Vehicle vehicle = new Vehicle();
        vehicle.motion = new Point(0, 0, -0.75);
        vehicle.axialVelocity = 0.75;
        MtsVehicleKinematicsReader.Snapshot state =
                MtsVehicleKinematicsReader.read(vehicle);

        MtsChassisVelocityAdapter.Velocity velocity =
                MtsChassisVelocityAdapter.adapt(state);
        assertEquals(-15.0, velocity.longitudinalMetresPerSecond, 1.0E-12);
        assertEquals(0.75, state.axialVelocity, 1.0E-12);
    }

    @Test
    public void invalidBasisProducesInvalidVelocityInsteadOfGuessing() throws Exception {
        Vehicle vehicle = new Vehicle();
        vehicle.headingVector = new Point(0, 0, 0);
        MtsVehicleKinematicsReader.Snapshot state =
                MtsVehicleKinematicsReader.read(vehicle);
        MtsChassisVelocityAdapter.Velocity velocity =
                MtsChassisVelocityAdapter.adapt(state);
        assertFalse(velocity.valid);
        assertTrue(Double.isNaN(velocity.longitudinalMetresPerSecond));
    }
    @Test
    public void normalizesFiniteBasisEvenWhenItsTrueLengthOverflows() throws Exception {
        Vehicle vehicle = new Vehicle();
        vehicle.headingVector = new Point(Double.MAX_VALUE, Double.MAX_VALUE, 0.0);
        vehicle.sideVector = new Point(Double.MAX_VALUE, 0.0, Double.MAX_VALUE);
        vehicle.motion = new Point(0.0, 0.0, 0.5);

        MtsChassisVelocityAdapter.Velocity velocity =
                MtsChassisVelocityAdapter.adapt(MtsVehicleKinematicsReader.read(vehicle));
        assertTrue(velocity.valid);
        assertEquals(0.0, velocity.longitudinalMetresPerSecond, 1.0E-12);
        assertEquals(10.0 / Math.sqrt(2.0), velocity.lateralMetresPerSecond, 1.0E-12);
    }

    @Test
    public void projectionAvoidsIntermediateOverflowWhenLargeComponentsCancel() throws Exception {
        Vehicle vehicle = new Vehicle();
        vehicle.headingVector = new Point(1.0, -1.0, 0.0);
        vehicle.sideVector = new Point(1.0, -1.0, 0.0);
        vehicle.motion = new Point(8.0E306, 8.0E306, 0.0);

        MtsChassisVelocityAdapter.Velocity velocity =
                MtsChassisVelocityAdapter.adapt(MtsVehicleKinematicsReader.read(vehicle));
        assertTrue(velocity.valid);
        assertEquals(0.0, velocity.longitudinalMetresPerSecond, 1.0E292);
        assertEquals(0.0, velocity.lateralMetresPerSecond, 1.0E292);
    }

}
