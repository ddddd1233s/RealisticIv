package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsWheelSpeedMismatchTelemetryTest {
    public static class Point {
        public double x, y, z;
        Point(double x, double y, double z) { this.x=x; this.y=y; this.z=z; }
    }
    public static class Rotation { public Point angles = new Point(0, 0, 0); }
    public static class Orientation { public Point angles = new Point(0, 0, 0); }
    public static class Vehicle {
        public double currentMass = 1000;
        public double axialVelocity = 0;
        public double groundVelocity = 0;
        public Point headingVector = new Point(0, 0, 1);
        public Point sideVector = new Point(1, 0, 0);
        public Point motion = new Point(0, 0, 0.5);
        public Rotation rotation = new Rotation();
        public Orientation orientation = new Orientation();
        public double getMass() { return 1000; }
    }

    @Test
    public void computesMagnitudeMismatchForContactingWheel() throws Exception {
        MtsWheelContactReader.CornerContact[] corners = MtsWheelContactReader.emptyCorners();
        // 0.4 m radius * 25 rad/s = 10 m/s tread speed.
        corners[0] = new MtsWheelContactReader.CornerContact(
                0, 1, 0, 0, 0, 1.25, 0.3, 0.8, 0, 0);
        MtsWheelSolverInputAdapter.AdaptedWheels wheels =
                MtsWheelSolverInputAdapter.adapt(corners);
        Vehicle vehicle = new Vehicle(); // 0.5 blocks/tick => 10 m/s at 20 TPS.
        MtsChassisVelocityAdapter.Velocity chassis = MtsChassisVelocityAdapter.adapt(
                MtsVehicleKinematicsReader.read(vehicle));

        MtsWheelSpeedMismatchTelemetry result =
                MtsWheelSpeedMismatchTelemetry.calculate(wheels, chassis);
        assertTrue(result.chassisVelocityValid);
        assertTrue(result.valid[0]);
        assertEquals(10.0, result.wheelTreadSpeedMps[0], 1.0e-12);
        assertEquals(0.0, result.absoluteSpeedMismatchMps[0], 1.0e-12);
        assertEquals(0.0, result.absoluteLongitudinalSpeedMismatchRatio[0], 1.0e-12);
        assertFalse(result.valid[1]);
        assertTrue(Double.isNaN(result.absoluteLongitudinalSpeedMismatchRatio[1]));
    }

    @Test
    public void reportsMagnitudeOnlyForReverseChassisMotion() throws Exception {
        Vehicle vehicle = new Vehicle();
        vehicle.motion = new Point(0, 0, -0.5);
        MtsChassisVelocityAdapter.Velocity chassis = MtsChassisVelocityAdapter.adapt(
                MtsVehicleKinematicsReader.read(vehicle));
        MtsWheelContactReader.CornerContact[] corners = MtsWheelContactReader.emptyCorners();
        corners[0] = new MtsWheelContactReader.CornerContact(
                0, 1, 0, 0, 0, 1.25, 0.3, 0.8, 0, 0);
        MtsWheelSolverInputAdapter.AdaptedWheels wheels =
                MtsWheelSolverInputAdapter.adapt(corners);
        MtsWheelSpeedMismatchTelemetry result =
                MtsWheelSpeedMismatchTelemetry.calculate(wheels, chassis);

        assertEquals(-10.0, result.chassisLongitudinalSpeedMps, 1.0e-12);
        assertEquals(0.0, result.absoluteSpeedMismatchMps[0], 1.0e-12);
    }

    @Test
    public void invalidChassisVelocityInvalidatesEveryWheelComparison() {
        MtsWheelSolverInputAdapter.AdaptedWheels wheels =
                MtsWheelSolverInputAdapter.adapt(MtsWheelContactReader.emptyCorners());
        MtsWheelSpeedMismatchTelemetry result =
                MtsWheelSpeedMismatchTelemetry.calculate(wheels, null);
        assertFalse(result.chassisVelocityValid);
        for (int i = 0; i < 4; i++) {
            assertFalse(result.valid[i]);
            assertTrue(Double.isNaN(result.absoluteSpeedMismatchMps[i]));
        }
    }
}
