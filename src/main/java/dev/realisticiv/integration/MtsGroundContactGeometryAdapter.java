package dev.realisticiv.integration;

import dev.realisticiv.physics.VehicleWorldFrame;

/**
 * Converts MTS 24.0.0 vehicle-local ground-box lower probe points to world space.
 * These are transformed box probes, not measured terrain hits or tire patches.
 */
public final class MtsGroundContactGeometryAdapter {
    public static final class Probe {
        public final int cornerIndex;
        public final boolean valid;
        public final double localX, localY, localZ;
        public final double worldX, worldY, worldZ;
        public final boolean grounded, airborne, blockedVertically;
        public final boolean ableToDoGroundOperations, collided;
        public final boolean contactedEntity, usingLiquidBoxes;
        public final boolean tireRoadContactCandidate;
        public final double collisionDepth;

        private Probe(MtsGroundContactReader.CornerContact contact,
                boolean valid, double worldX, double worldY, double worldZ) {
            this.cornerIndex = contact.cornerIndex;
            this.valid = valid;
            this.localX = contact.localX;
            this.localY = contact.localY;
            this.localZ = contact.localZ;
            this.worldX = worldX;
            this.worldY = worldY;
            this.worldZ = worldZ;
            this.grounded = contact.grounded;
            this.airborne = contact.airborne;
            this.blockedVertically = contact.blockedVertically;
            this.ableToDoGroundOperations = contact.ableToDoGroundOperations;
            this.collided = contact.collided;
            this.contactedEntity = contact.contactedEntity;
            this.usingLiquidBoxes = contact.usingLiquidBoxes;
            this.tireRoadContactCandidate = valid && contact.isUsableGroundContact();
            this.collisionDepth = contact.collisionDepth;
        }
    }

    public static final class Snapshot {
        public final double originX, originY, originZ;
        public final Probe[] probes;

        private Snapshot(double originX, double originY, double originZ, Probe[] probes) {
            this.originX = originX;
            this.originY = originY;
            this.originZ = originZ;
            this.probes = probes.clone();
        }

        public Probe getProbe(int cornerIndex) {
            return probes[cornerIndex];
        }
    }

    private MtsGroundContactGeometryAdapter() { }

    public static Snapshot adapt(double originX, double originY, double originZ,
            MtsVehicleKinematicsReader.Snapshot kinematics,
            MtsGroundContactReader.CornerContact[] contacts) {
        if (!finite(originX) || !finite(originY) || !finite(originZ))
            throw new IllegalArgumentException("MTS vehicle origin must be finite");
        if (kinematics == null) throw new IllegalArgumentException("MTS kinematics are required");
        if (contacts == null || contacts.length != 4)
            throw new IllegalArgumentException("Exactly four ground-contact slots are required");

        VehicleWorldFrame frame = VehicleWorldFrame.fromHeadingAndSide(
                kinematics.headingX, kinematics.headingY, kinematics.headingZ,
                kinematics.sideX, kinematics.sideY, kinematics.sideZ);
        Probe[] probes = new Probe[4];
        for (int i = 0; i < probes.length; i++) {
            MtsGroundContactReader.CornerContact contact = contacts[i];
            if (contact == null) throw new IllegalArgumentException("Ground-contact slots cannot be null");
            if (!contact.pointValid || contact.usingLiquidBoxes) {
                probes[i] = new Probe(contact, false, Double.NaN, Double.NaN, Double.NaN);
                continue;
            }
            // MTS local axes are x=side, y=up, z=heading.
            VehicleWorldFrame.Vector world = frame.toWorldPoint(originX, originY, originZ,
                    contact.localZ, contact.localX, contact.localY);
            probes[i] = new Probe(contact, true, world.x, world.y, world.z);
        }
        return new Snapshot(originX, originY, originZ, probes);
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
