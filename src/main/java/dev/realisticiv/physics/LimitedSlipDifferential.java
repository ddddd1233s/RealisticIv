package dev.realisticiv.physics;

/**
 * Traction-aware limited-slip differential torque allocator for one axle.
 *
 * The torque-bias ratio is the maximum torque ratio between the higher- and
 * lower-traction wheel. Preload is the additional torque difference (Nm) a
 * clutch-type LSD can sustain. A ratio of 1 and zero preload behaves as an
 * open differential. Inputs are absolute wheel torque capacities in Nm.
 */
public final class LimitedSlipDifferential {
    public static final class Result {
        public final double leftTorqueNm;
        public final double rightTorqueNm;
        public final double transmittedTorqueNm;
        public final double unusedRequestedTorqueNm;

        private Result(double left, double right, double requested) {
            leftTorqueNm = left;
            rightTorqueNm = right;
            transmittedTorqueNm = Math.abs(left) + Math.abs(right);
            unusedRequestedTorqueNm = Math.max(0.0, requested - transmittedTorqueNm);
        }
    }

    private LimitedSlipDifferential() { }

    /**
     * Allocates requested axle torque without exceeding either wheel's traction
     * capacity or the differential's torque-bias constraint. Reverse torque
     * preserves its sign. A zero-capacity wheel can receive torque only through
     * the configured preload, which is still bounded by its capacity (zero).
     */
    public static Result allocate(double requestedAxleTorqueNm,
                                  double leftCapacityNm,
                                  double rightCapacityNm,
                                  double torqueBiasRatio,
                                  double preloadTorqueNm) {
        requireFinite(requestedAxleTorqueNm, "requestedAxleTorqueNm");
        requireFinite(leftCapacityNm, "leftCapacityNm");
        requireFinite(rightCapacityNm, "rightCapacityNm");
        requireFinite(torqueBiasRatio, "torqueBiasRatio");
        requireFinite(preloadTorqueNm, "preloadTorqueNm");
        if (leftCapacityNm < 0.0 || rightCapacityNm < 0.0
                || torqueBiasRatio < 1.0 || preloadTorqueNm < 0.0) {
            throw new IllegalArgumentException("Invalid differential capacity, bias ratio or preload");
        }

        double requested = Math.abs(requestedAxleTorqueNm);
        if (requested == 0.0 || leftCapacityNm == 0.0 || rightCapacityNm == 0.0) {
            return new Result(0.0, 0.0, requested);
        }

        boolean leftIsLow = leftCapacityNm <= rightCapacityNm;
        double lowCapacity = Math.min(leftCapacityNm, rightCapacityNm);
        double highCapacity = Math.max(leftCapacityNm, rightCapacityNm);

        // Maximum axle torque that can pass while respecting both tire limits
        // and the LSD's high-side <= bias * low-side + preload constraint.
        double biasLimitedTotal = checked((torqueBiasRatio + 1.0) * lowCapacity
                + preloadTorqueNm, "bias-limited axle torque");
        double total = Math.min(requested,
                Math.min(checked(leftCapacityNm + rightCapacityNm, "combined tire capacity"),
                        biasLimitedTotal));

        // For a fixed transmitted total, put as much as possible on the
        // high-traction wheel while respecting the torque-bias constraint.
        double lowTorque = Math.max(total - highCapacity,
                Math.max(0.0, (total - preloadTorqueNm) / (torqueBiasRatio + 1.0)));
        lowTorque = Math.min(lowCapacity, lowTorque);
        double highTorque = total - lowTorque;
        double sign = Math.signum(requestedAxleTorqueNm);
        double left = (leftIsLow ? lowTorque : highTorque) * sign;
        double right = (leftIsLow ? highTorque : lowTorque) * sign;
        return new Result(checked(left, "left differential torque"),
                checked(right, "right differential torque"), requested);
    }

    private static void requireFinite(double value, String name) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(name + " must be finite");
    }

    private static double checked(double value, String name) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException("Unrepresentable " + name);
        return value;
    }
}
