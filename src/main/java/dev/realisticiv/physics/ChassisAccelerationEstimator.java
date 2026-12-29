package dev.realisticiv.physics;

/**
 * Per-vehicle finite-difference chassis acceleration in body coordinates.
 * Input velocity is world X/Z in m/s; yaw follows VehicleState's convention.
 */
public final class ChassisAccelerationEstimator {
    public static final class State {
        public final long tick;
        public final boolean valid;
        public final double longitudinalMps2, lateralMps2;
        private State(long tick, boolean valid, double longitudinal, double lateral) {
            this.tick=tick; this.valid=valid;
            this.longitudinalMps2=longitudinal; this.lateralMps2=lateral;
        }
    }

    private long lastTick;
    private double lastVx, lastVz;
    private boolean initialized;

    public synchronized State update(long tick, double worldVxMps, double worldVzMps,
                                     double yawRadians, double fixedStepSeconds) {
        if (!Double.isFinite(worldVxMps) || !Double.isFinite(worldVzMps)
                || !Double.isFinite(yawRadians) || !Double.isFinite(fixedStepSeconds)
                || fixedStepSeconds <= 0.0 || fixedStepSeconds > 0.1
                || (initialized && tick <= lastTick)) {
            throw new IllegalArgumentException("Invalid or non-monotonic chassis acceleration sample");
        }
        double longitudinal=0.0, lateral=0.0;
        boolean valid=false;
        if (initialized) {
            long tickDelta=tick-lastTick;
            double elapsed=fixedStepSeconds*tickDelta;
            if (tickDelta <= 20 && Double.isFinite(elapsed) && elapsed > 0.0) {
                double ax=(worldVxMps-lastVx)/elapsed;
                double az=(worldVzMps-lastVz)/elapsed;
                double sin=Math.sin(yawRadians), cos=Math.cos(yawRadians);
                longitudinal=ax*sin+az*cos;
                lateral=ax*cos-az*sin;
                if (!Double.isFinite(longitudinal) || !Double.isFinite(lateral))
                    throw new IllegalArgumentException("Unrepresentable chassis acceleration");
                valid=true;
            }
        }
        lastTick=tick; lastVx=worldVxMps; lastVz=worldVzMps; initialized=true;
        return new State(tick,valid,longitudinal,lateral);
    }

    public synchronized ChassisAccelerationEstimator copy() {
        ChassisAccelerationEstimator c=new ChassisAccelerationEstimator();
        c.lastTick=lastTick; c.lastVx=lastVx; c.lastVz=lastVz; c.initialized=initialized;
        return c;
    }

    public synchronized void reset() {
        lastTick=0; lastVx=0; lastVz=0; initialized=false;
    }
}
