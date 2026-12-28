package dev.realisticiv.integration;

import static org.junit.Assert.*;

import org.junit.Test;

public class MtsTerrainContactAdapterTest {
    public static final class Point {
        public double x, y, z;
        public Point() { }
        Point(double x, double y, double z) { this.x=x; this.y=y; this.z=z; }
    }

    public enum Axis { X, Y, Z }

    public static final class Hit {
        public final Point blockPosition;
        public final Point hitPosition;
        public final Axis side;
        Hit(Point blockPosition, Point hitPosition, Axis side) {
            this.blockPosition=blockPosition; this.hitPosition=hitPosition; this.side=side;
        }
    }

    public static final class World {
        boolean liquid;
        boolean solid = true;
        boolean miss;
        Point lastStart, lastEnd;
        public Hit getBlockHit(Point start, Point end) {
            lastStart=start; lastEnd=end;
            return miss ? null : new Hit(new Point(4, 63, 8), new Point(4.25, 63, 8.5), Axis.Y);
        }
        public boolean isBlockLiquid(Point position) { return liquid; }
        public boolean isBlockSolid(Point position, Axis side) { return solid && side == Axis.Y; }
        public float getBlockSlipperiness(Point position) { return 0.6F; }
    }

    private static MtsGroundContactGeometryAdapter.Snapshot probes() {
        MtsGroundContactReader.CornerContact[] contacts = MtsGroundContactReader.emptyCorners();
        contacts[0] = MtsGroundContactReader.fromValues(
                0, 0.5, -0.5, 1.0, true, false, false, true,
                false, false, false, 0.0);
        MtsVehicleKinematicsReader.Snapshot kinematics =
                new MtsVehicleKinematicsReader.Snapshot(
                        1000, 1000, 0, 0, 0, 0, 1, 1, 0, 0,
                        0, 0, 0, 0, 0, 0, 0, 0, 0);
        return MtsGroundContactGeometryAdapter.adapt(0, 0, 0, kinematics, contacts);
    }

    @Test
    public void recordsBlockHitFaceAndSurfaceSlipperiness() throws Exception {
        World world = new World();
        MtsTerrainContactAdapter.Contact contact =
                MtsTerrainContactAdapter.query(world, probes(), 0.2, 0.7).getContact(0);

        assertTrue(contact.valid);
        assertEquals(4.0, contact.blockX, 0.0);
        assertEquals(63.0, contact.blockY, 0.0);
        assertEquals(4.25, contact.hitX, 0.0);
        assertEquals(63.0, contact.hitY, 0.0);
        assertEquals("Y", contact.sideAxis);
        assertEquals(0.6, contact.slipperiness, 1e-6);
        assertEquals(0.2, world.lastStart.y - 0.5, 1e-12);
        assertEquals(-0.7, world.lastEnd.y - 0.5, 1e-12);
    }

    @Test
    public void rejectsLiquidAndNonSolidHits() throws Exception {
        World world = new World();
        world.liquid = true;
        assertFalse(MtsTerrainContactAdapter.query(world, probes()).getContact(0).valid);
        world.liquid = false;
        world.solid = false;
        assertFalse(MtsTerrainContactAdapter.query(world, probes()).getContact(0).valid);
    }

    @Test
    public void missAndIneligibleProbeRemainInvalid() throws Exception {
        World world = new World();
        world.miss = true;
        assertFalse(MtsTerrainContactAdapter.query(world, probes()).getContact(0).valid);
        assertFalse(MtsTerrainContactAdapter.query(world, nullSafeInvalidProbes())
                .getContact(1).valid);
    }

    private static MtsGroundContactGeometryAdapter.Snapshot nullSafeInvalidProbes() {
        MtsGroundContactReader.CornerContact[] contacts = MtsGroundContactReader.emptyCorners();
        MtsVehicleKinematicsReader.Snapshot kinematics =
                new MtsVehicleKinematicsReader.Snapshot(
                        1000, 1000, 0, 0, 0, 0, 1, 1, 0, 0,
                        0, 0, 0, 0, 0, 0, 0, 0, 0);
        return MtsGroundContactGeometryAdapter.adapt(0, 0, 0, kinematics, contacts);
    }
}
