package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsForceOutputReaderTest {
    public static class Vector {
        public double x;
        public double y;
        public double z;
        Vector(double x, double y, double z) {
            this.x = x; this.y = y; this.z = z;
        }
    }

    public static class Parent {
        private Vector thrustForce = new Vector(3.0, 4.0, 0.0);
        private Vector thrustTorque = new Vector(0.0, 0.0, 12.0);
    }

    public static class Vehicle extends Parent {
        private double thrustForceValue = 15.0;
    }

    @Test
    public void readsInheritedPrivateForceAccumulators() throws Exception {
        MtsForceOutputReader.Snapshot output =
                MtsForceOutputReader.read(new Vehicle());
        assertEquals(3.0, output.thrustX, 0.0);
        assertEquals(4.0, output.thrustY, 0.0);
        assertEquals(12.0, output.torqueZ, 0.0);
        assertEquals(15.0, output.thrustForceValue, 0.0);
        assertEquals(5.0, output.getThrustMagnitude(), 0.0);
        assertEquals(12.0, output.getTorqueMagnitude(), 0.0);
    }

    @Test
    public void nullVehicleReturnsNoSnapshot() throws Exception {
        assertNull(MtsForceOutputReader.read(null));
    }
}
