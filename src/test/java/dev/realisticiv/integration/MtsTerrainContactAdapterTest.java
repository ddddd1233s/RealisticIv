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
        Axis axis = Axis.Y;
        Point hitPosition = new Point(4.25, -1.0, 8.5);
        Point lastStart, lastEnd;
        public Hit getBlockHit(Point start, Point end) {
            lastStart=start; lastEnd=end;
            return miss ? null : new Hit(new Point(4, -2, 8), hitPosition, axis);
        }
        public boolean isBlockLiquid(Point position) { return liquid; }
        public boolean isBlockSolid(Point position, Axis side) { return solid; }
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
        assertEquals(-2.0, contact.blockY, 0.0);
        assertEquals(4.25, contact.hitX, 0.0);
        assertEquals(-1.0, contact.hitY, 0.0);
        assertEquals(0.5, contact.probeToTerrainVerticalDistanceM, 1e-12);
        assertEquals("Y", contact.sideAxis);
        assertTrue(contact.normalValid);
        assertEquals(0.0, contact.normalX, 0.0);
        assertEquals(1.0, contact.normalY, 0.0);
        assertEquals(0.0, contact.normalZ, 0.0);
        assertEquals(0.6, contact.slipperiness, 1e-6);
        assertEquals(-0.3, world.lastStart.y, 1e-12);
        assertEquals(-1.2, world.lastEnd.y, 1e-12);
    }

    @Test
    public void resolvesSignedNormalsForAllSixBlockFaces() throws Exception {
        World world = new World();
        Axis[] axes = {Axis.X, Axis.X, Axis.Y, Axis.Y, Axis.Z, Axis.Z};
        Point[] hits = {
                new Point(4, 63.5, 8.5), new Point(5, 63.5, 8.5),
                new Point(4.5, -2, 8.5), new Point(4.5, -1, 8.5),
                new Point(4.5, 63.5, 8), new Point(4.5, 63.5, 9)
        };
        double[][] expected = {
                {-1,0,0}, {1,0,0}, {0,-1,0}, {0,1,0}, {0,0,-1}, {0,0,1}
        };
        for (int i = 0; i < axes.length; i++) {
            world.axis = axes[i];
            world.hitPosition = hits[i];
            MtsTerrainContactAdapter.Contact contact =
                    MtsTerrainContactAdapter.query(world, probes()).getContact(0);
            assertTrue("face " + i, contact.valid);
            assertTrue("normal " + i, contact.normalValid);
            assertEquals(expected[i][0], contact.normalX, 0.0);
            assertEquals(expected[i][1], contact.normalY, 0.0);
            assertEquals(expected[i][2], contact.normalZ, 0.0);
        }
    }

    @Test
    public void ambiguousFaceDoesNotInventNormal() throws Exception {
        World world = new World();
        world.hitPosition = new Point(4.25, -1.5, 8.5);
        MtsTerrainContactAdapter.Contact contact =
                MtsTerrainContactAdapter.query(world, probes()).getContact(0);
        assertTrue(contact.valid);
        assertFalse(contact.normalValid);
        assertTrue(Double.isNaN(contact.normalX));
    }

    @Test
    public void computesSignedClearanceAlongResolvedFaceNormal() throws Exception {
        World world = new World();
        // Lower probe is at world Y=-0.5; hit lies at Y=-1 on the block top.
        MtsTerrainContactAdapter.Contact top =
                MtsTerrainContactAdapter.query(world, probes(), 0.2, 0.7).getContact(0);
        assertTrue(top.normalDistanceValid);
        assertEquals(0.5, top.probeToTerrainNormalDistanceM, 1e-12);

        // A side face normal is valid too; distance is projected onto that face.
        world.axis = Axis.X;
        world.hitPosition = new Point(4, -0.75, 8.5);
        MtsTerrainContactAdapter.Contact side =
                MtsTerrainContactAdapter.query(world, probes(), 0.2, 0.7).getContact(0);
        assertTrue(side.normalDistanceValid);
        double expectedSideDistance = (probes().getProbe(0).worldX - 4.0) * -1.0;
        assertEquals(expectedSideDistance, side.probeToTerrainNormalDistanceM, 1e-12);
    }

    @Test
    public void ambiguousFaceHasNoNormalClearance() throws Exception {
        World world = new World();
        world.hitPosition = new Point(4.25, -1.5, 8.5);
        MtsTerrainContactAdapter.Contact contact =
                MtsTerrainContactAdapter.query(world, probes()).getContact(0);
        assertFalse(contact.normalDistanceValid);
        assertTrue(Double.isNaN(contact.probeToTerrainNormalDistanceM));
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
