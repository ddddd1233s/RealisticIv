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
        private Vector totalForce = new Vector(1.0, 2.0, 3.0);
        private Vector totalTorque = new Vector(4.0, 5.0, 6.0);
        private Vector motion = new Vector(7.0, 8.0, 9.0);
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
        assertEquals(1.0, output.totalForceX, 0.0);
        assertEquals(6.0, output.totalTorqueZ, 0.0);
        assertEquals(7.0, output.motionX, 0.0);
        assertEquals(9.0, output.motionZ, 0.0);
    }

    @Test
    public void nullVehicleReturnsNoSnapshot() throws Exception {
        assertNull(MtsForceOutputReader.read(null));
    }
}
