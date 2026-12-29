package dev.realisticiv.physics;

/**
 * Persistent four-corner physical wheel rotation, independent of MTS animation.
 * Corner order is FL, FR, RL, RR. All angles are radians and speeds rad/s.
 */
public final class WheelRotationState {
    private final double[] angularVelocityRadps = new double[4];
    private final double[] angularPositionRad = new double[4];
    private boolean initialized;

    public synchronized void applyTo(FourWheelSolver.WheelInput[] inputs) {
        requireFour(inputs);
        for (int i = 0; i < 4; i++) {
            if (inputs[i] == null) {
                throw new IllegalArgumentException("Wheel input cannot be null");
            }
        }
        for (int i = 0; i < 4; i++) {
            inputs[i].wheelAngularVelocityRadps = angularVelocityRadps[i];
            inputs[i].wheelAngularPositionRad = angularPositionRad[i];
            inputs[i].hasIndependentWheelSpinState = initialized;
        }
    }

    /**
     * Captures a completed solver step atomically. Invalid values never partially
     * replace the previous persistent state.
     */
    public synchronized void captureFrom(FourWheelSolver.WheelInput[] inputs) {
        requireFour(inputs);
        double[] nextVelocity = new double[4];
        double[] nextPosition = new double[4];
        for (int i = 0; i < 4; i++) {
            if (inputs[i] == null
                    || !Double.isFinite(inputs[i].wheelAngularVelocityRadps)
                    || !Double.isFinite(inputs[i].wheelAngularPositionRad)) {
                throw new IllegalArgumentException("Solved wheel rotation must be finite");
            }
            nextVelocity[i] = inputs[i].wheelAngularVelocityRadps;
            nextPosition[i] = inputs[i].wheelAngularPositionRad;
        }
        System.arraycopy(nextVelocity, 0, angularVelocityRadps, 0, 4);
        System.arraycopy(nextPosition, 0, angularPositionRad, 0, 4);
        initialized = true;
    }

    /**
     * Captures a solver result snapshot atomically without requiring mutable
     * WheelInput DTOs to be retained by the MTS integration layer.
     */
    public synchronized void captureFrom(double[] speedsRadps, double[] positionsRad) {
        if (speedsRadps == null || positionsRad == null
                || speedsRadps.length != 4 || positionsRad.length != 4) {
            throw new IllegalArgumentException("Exactly four wheel speeds and positions are required");
        }
        double[] nextVelocity = new double[4];
        double[] nextPosition = new double[4];
        for (int i = 0; i < 4; i++) {
            if (!Double.isFinite(speedsRadps[i]) || !Double.isFinite(positionsRad[i])) {
                throw new IllegalArgumentException("Solved wheel rotation must be finite");
            }
            nextVelocity[i] = speedsRadps[i];
            nextPosition[i] = positionsRad[i];
        }
        System.arraycopy(nextVelocity, 0, angularVelocityRadps, 0, 4);
        System.arraycopy(nextPosition, 0, angularPositionRad, 0, 4);
        initialized = true;
    }

    public synchronized boolean isInitialized() { return initialized; }

    public synchronized double getAngularVelocityRadps(int corner) {
        checkCorner(corner);
        return angularVelocityRadps[corner];
    }

    public synchronized double getAngularPositionRad(int corner) {
        checkCorner(corner);
        return angularPositionRad[corner];
    }

    public synchronized void reset() {
        for (int i = 0; i < 4; i++) {
            angularVelocityRadps[i] = 0.0;
            angularPositionRad[i] = 0.0;
        }
        initialized = false;
    }

    private static void requireFour(FourWheelSolver.WheelInput[] inputs) {
        if (inputs == null || inputs.length != 4) {
            throw new IllegalArgumentException("Exactly four wheel inputs are required");
        }
    }

    private static void checkCorner(int corner) {
        if (corner < 0 || corner >= 4) {
            throw new IllegalArgumentException("Corner index must be in [0, 3]");
        }
    }
}
