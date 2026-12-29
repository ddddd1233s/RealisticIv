package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsPlanarMotionWriterTest {
    public static class Vector { public double x, y, z; }
    public static class Rotation { public Vector angles = new Vector(); }
    public static class FakeVehicle { public Vector motion = new Vector(); public Rotation rotation = new Rotation(); }

    @Test public void writesWorldVelocityInMtsBlocksPerTickAndCalibratedYaw() {
        FakeVehicle v = new FakeVehicle();
        assertTrue(MtsPlanarMotionWriter.apply(v, 20.0, -10.0, Math.PI / 2.0, 2.0, 0.25));
        assertEquals(1.0, v.motion.x, 0.0);
        assertEquals(-0.5, v.motion.z, 0.0);
        assertEquals(0.25 + Math.PI, v.rotation.angles.y, 1.0e-12);
        assertEquals(0.0, v.motion.y, 0.0);
    }
    @Test public void invalidInputsDoNotMutateEntity() {
        FakeVehicle v = new FakeVehicle(); v.motion.x = 3; v.motion.z = 4; v.rotation.angles.y = 5;
        assertFalse(MtsPlanarMotionWriter.apply(v, 2, 3, 1, 0, 0));
        assertFalse(MtsPlanarMotionWriter.apply(v, Double.NaN, 3, 1, 1, 0));
        assertEquals(3, v.motion.x, 0); assertEquals(4, v.motion.z, 0); assertEquals(5, v.rotation.angles.y, 0);
    }
    @Test public void missingFieldsFailClosed() {
        assertFalse(MtsPlanarMotionWriter.apply(new Object(), 1, 2, 0, 1, 0));
    }
    @Test public void supportsFloatBackedCoordinates() {
        class V { public float x, y, z; }
        class R { public V angles = new V(); }
        class F { public V motion = new V(); public R rotation = new R(); }
        F v = new F();
        assertTrue(MtsPlanarMotionWriter.apply(v, 4, 8, 0.5, 1, 0));
        assertEquals(0.2, v.motion.x, 1.0e-7);
        assertEquals(0.4, v.motion.z, 1.0e-7);
        assertEquals(0.5, v.rotation.angles.y, 1.0e-7);
    }
}
