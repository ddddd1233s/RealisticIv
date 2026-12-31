package dev.realisticiv.physics;

/**
 * Center differential allocator for AWD vehicles.
 *
 * The nominal front fraction defines the open-differential split. The bias
 * ratio limits how far torque may move toward the axle with more available
 * traction; preload permits a small additional axle-to-axle torque difference.
 * Capacities are absolute usable axle torques in Nm.
 */
public final class CenterDifferential {
    public static final class Result {
        public final double frontTorqueNm;
        public final double rearTorqueNm;
        public final double transmittedTorqueNm;
        public final double unusedRequestedTorqueNm;

        private Result(double front, double rear, double requested) {
            frontTorqueNm = front;
            rearTorqueNm = rear;
            transmittedTorqueNm = Math.abs(front) + Math.abs(rear);
            unusedRequestedTorqueNm = Math.max(0.0, requested - transmittedTorqueNm);
        }
    }

    private CenterDifferential() { }

    public static Result allocate(double requestedTorqueNm,
                                  double frontCapacityNm,
                                  double rearCapacityNm,
                                  double nominalFrontFraction,
                                  double torqueBiasRatio,
                                  double preloadTorqueNm) {
        requireFinite(requestedTorqueNm, "requestedTorqueNm");
        requireFinite(frontCapacityNm, "frontCapacityNm");
        requireFinite(rearCapacityNm, "rearCapacityNm");
        requireFinite(nominalFrontFraction, "nominalFrontFraction");
        requireFinite(torqueBiasRatio, "torqueBiasRatio");
        requireFinite(preloadTorqueNm, "preloadTorqueNm");
        if (frontCapacityNm < 0.0 || rearCapacityNm < 0.0
                || nominalFrontFraction <= 0.0 || nominalFrontFraction >= 1.0
                || torqueBiasRatio < 1.0 || preloadTorqueNm < 0.0) {
            throw new IllegalArgumentException("Invalid center differential parameters");
        }

        double requested = Math.abs(requestedTorqueNm);
        if (requested == 0.0 || frontCapacityNm + rearCapacityNm == 0.0) {
            return new Result(0.0, 0.0, requested);
        }

        boolean frontHasMoreGrip = frontCapacityNm >= rearCapacityNm;
        double lowCapacity = Math.min(frontCapacityNm, rearCapacityNm);
        double highCapacity = Math.max(frontCapacityNm, rearCapacityNm);
        double maximumByBias = checked((torqueBiasRatio + 1.0) * lowCapacity
                + preloadTorqueNm, "bias-limited torque");
        double total = Math.min(requested,
                Math.min(checked(frontCapacityNm + rearCapacityNm, "combined axle capacity"),
                        maximumByBias));

        double frontBase = total * nominalFrontFraction;
        double rearBase = total - frontBase;
        double front;
        double rear;
        if (frontHasMoreGrip) {
            double minimumLow = Math.max(total - highCapacity,
                    Math.max(0.0, (total - preloadTorqueNm) / (torqueBiasRatio + 1.0)));
            rear = Math.min(lowCapacity, Math.max(rearBase, minimumLow));
            front = total - rear;
        } else {
            double minimumLow = Math.max(total - highCapacity,
                    Math.max(0.0, (total - preloadTorqueNm) / (torqueBiasRatio + 1.0)));
            front = Math.min(lowCapacity, Math.max(frontBase, minimumLow));
            rear = total - front;
        }

        // If the nominal split already favours the high-traction axle, retain it;
        // otherwise bias only as much as required by the low axle's capacity.
        front = Math.min(frontCapacityNm, Math.max(0.0, front));
        rear = Math.min(rearCapacityNm, Math.max(0.0, rear));
        double sign = Math.signum(requestedTorqueNm);
        return new Result(checked(front * sign, "front torque"),
                checked(rear * sign, "rear torque"), requested);
    }

    private static void requireFinite(double value, String name) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(name + " must be finite");
    }

    private static double checked(double value, String name) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException("Unrepresentable " + name);
        return value;
    }
}
