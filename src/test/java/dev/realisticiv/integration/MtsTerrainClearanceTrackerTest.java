package dev.realisticiv.integration;

import static org.junit.Assert.*;

import org.junit.Test;

public class MtsTerrainClearanceTrackerTest {
    public static final class Point {
        public double x, y, z;
        public Point() { }
        Point(double x, double y, double z) {
            this.x = x; this.y = y; this.z = z;
        }
    }

    public enum Axis { X, Y, Z }

    public static final class Hit {
        public final Point blockPosition;
        public final Point hitPosition;
        public final Axis side;
        Hit(Point blockPosition, Point hitPosition, Axis side) {
            this.blockPosition = blockPosition;
            this.hitPosition = hitPosition;
            this.side = side;
        }
    }

    public static final class World {
        double hitY;
        public Hit getBlockHit(Point start, Point end) {
            // The normal-rate fixture uses Y=-1 as the block's top face (block Y=-2).
            return new Hit(new Point(4, -2, 8),
                    new Point(4.25, hitY, 8.5), Axis.Y);
        }
        public boolean isBlockLiquid(Point position) { return false; }
        public boolean isBlockSolid(Point position, Axis side) { return true; }
        public float getBlockSlipperiness(Point position) { return 0.6F; }
    }

    private static MtsGroundContactGeometryAdapter.Snapshot probes() {
        return probes(0.0);
    }

    private static MtsGroundContactGeometryAdapter.Snapshot probes(double originY) {
        MtsGroundContactReader.CornerContact[] contacts = MtsGroundContactReader.emptyCorners();
        contacts[0] = MtsGroundContactReader.fromValues(
                0, 0.5, -0.5, 1.0, true, false, false, true,
                false, false, false, 0.0);
        MtsVehicleKinematicsReader.Snapshot kinematics =
                new MtsVehicleKinematicsReader.Snapshot(
                        1000, 1000, 0, 0, 0, 0, 1, 1, 0, 0,
                        0, 0, 0, 0, 0, 0, 0, 0, 0);
        return MtsGroundContactGeometryAdapter.adapt(0, originY, 0, kinematics, contacts);
    }

    private static MtsTerrainContactAdapter.Snapshot terrain(World world)
            throws Exception {
        return MtsTerrainContactAdapter.query(world, probes(), 0.2, 0.7);
    }

    @Test
    public void computesPerCornerClearanceRateFromValidSamples() throws Exception {
        World world = new World();
        MtsTerrainClearanceTracker tracker = new MtsTerrainClearanceTracker();
        world.hitY = -0.7; // probe Y=-0.5, clearance=0.2m
        MtsTerrainClearanceTracker.Corner first =
                tracker.update(terrain(world), 10.0).getCorner(0);
        assertTrue(first.valid);
        assertFalse(first.rateValid);
        assertEquals(0.2, first.distanceM, 1e-12);

        world.hitY = -0.8; // clearance=0.3m after 0.1s
        MtsTerrainClearanceTracker.Corner second =
                tracker.update(terrain(world), 10.1).getCorner(0);
        assertTrue(second.rateValid);
        assertEquals(0.1, second.sampleDtSeconds, 1e-9);
        assertEquals(1.0, second.rateMps, 1e-9);
    }

    @Test
    public void invalidContactBreaksHistoryAndNextSampleSeeds() throws Exception {
        World world = new World();
        MtsTerrainClearanceTracker tracker = new MtsTerrainClearanceTracker();
        world.hitY = -0.7;
        tracker.update(terrain(world), 1.0);
        MtsTerrainClearanceTracker.Corner invalid =
                tracker.update(null, 1.05).getCorner(0);
        assertFalse(invalid.valid);
        world.hitY = -0.9;
        MtsTerrainClearanceTracker.Corner reseeded =
                tracker.update(terrain(world), 1.1).getCorner(0);
        assertTrue(reseeded.valid);
        assertFalse(reseeded.rateValid);
    }

    @Test
    public void longOrNonMonotonicTimeGapDoesNotProduceRateSpike() throws Exception {
        World world = new World();
        MtsTerrainClearanceTracker tracker = new MtsTerrainClearanceTracker();
        world.hitY = -0.7;
        tracker.update(terrain(world), 2.0);
        world.hitY = -0.9;
        assertFalse(tracker.update(terrain(world), 2.6).getCorner(0).rateValid);
        world.hitY = -1.0;
        assertFalse(tracker.update(terrain(world), 2.5).getCorner(0).rateValid);
    }

    @Test
    public void resetClearsAllCornerHistory() throws Exception {
        World world = new World();
        MtsTerrainClearanceTracker tracker = new MtsTerrainClearanceTracker();
        world.hitY = -0.7;
        tracker.update(terrain(world), 3.0);
        tracker.reset();
        world.hitY = -0.8;
        assertFalse(tracker.update(terrain(world), 3.1).getCorner(0).rateValid);
    }

    @Test
    public void computesIndependentNormalClearanceRate() throws Exception {
        World world = new World();
        MtsTerrainClearanceTracker tracker = new MtsTerrainClearanceTracker();
        world.hitY = -1.0; // top face of block at Y=-2
        MtsTerrainClearanceTracker.Corner first =
                tracker.update(MtsTerrainContactAdapter.query(world, probes()), 4.0)
                        .getCorner(0);
        assertTrue(first.normalDistanceValid);
        assertFalse(first.normalRateValid);
        assertEquals(0.5, first.normalDistanceM, 1e-12);

        MtsTerrainClearanceTracker.Corner second =
                tracker.update(MtsTerrainContactAdapter.query(world, probes(0.1)), 4.1)
                        .getCorner(0);
        assertTrue(second.normalRateValid);
        assertEquals(0.1, second.normalSampleDtSeconds, 1e-9);
        assertEquals(1.0, second.normalRateMps, 1e-9);
    }

    @Test
    public void ambiguousNormalBreaksOnlyNormalHistory() throws Exception {
        World world = new World();
        MtsTerrainClearanceTracker tracker = new MtsTerrainClearanceTracker();
        world.hitY = -1.0;
        tracker.update(terrain(world), 5.0);
        world.hitY = -1.5;
        MtsTerrainClearanceTracker.Corner ambiguous =
                tracker.update(terrain(world), 5.1).getCorner(0);
        assertTrue(ambiguous.valid);
        assertTrue(ambiguous.rateValid);
        assertFalse(ambiguous.normalDistanceValid);
        assertFalse(ambiguous.normalRateValid);
        world.hitY = -1.0;
        MtsTerrainClearanceTracker.Corner reseeded =
                tracker.update(terrain(world), 5.2).getCorner(0);
        assertTrue(reseeded.rateValid);
        assertTrue(reseeded.normalDistanceValid);
        assertFalse(reseeded.normalRateValid);
    }
}
