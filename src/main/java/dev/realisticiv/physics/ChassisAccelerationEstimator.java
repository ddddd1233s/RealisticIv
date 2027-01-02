package dev.realisticiv.physics;

/**
 * Per-vehicle finite-difference chassis acceleration in body coordinates.
 * World X/Z velocity and yaw use VehicleState's coordinate convention.
 *
 * The estimator differentiates body-frame velocity and includes the rotating
 * frame terms (-yawRate * lateralSpeed, +yawRate * longitudinalSpeed). This
 * preserves centripetal acceleration during a steady-speed turn instead of
 * incorrectly reporting zero lateral load transfer.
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
    private double lastVx, lastVz, lastYaw;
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
                double oldSin=Math.sin(lastYaw), oldCos=Math.cos(lastYaw);
                double newSin=Math.sin(yawRadians), newCos=Math.cos(yawRadians);
                double oldLong=lastVx*oldSin+lastVz*oldCos;
                double oldLat=lastVx*oldCos-lastVz*oldSin;
                double newLong=worldVxMps*newSin+worldVzMps*newCos;
                double newLat=worldVxMps*newCos-worldVzMps*newSin;
                double yawDelta=Math.atan2(Math.sin(yawRadians-lastYaw),
                        Math.cos(yawRadians-lastYaw));
                double yawRate=yawDelta/elapsed;
                double meanLong=0.5*(oldLong+newLong);
                double meanLat=0.5*(oldLat+newLat);
                longitudinal=(newLong-oldLong)/elapsed-yawRate*meanLat;
                lateral=(newLat-oldLat)/elapsed+yawRate*meanLong;
                if (!Double.isFinite(longitudinal) || !Double.isFinite(lateral))
                    throw new IllegalArgumentException("Unrepresentable chassis acceleration");
                valid=true;
            }
        }
        lastTick=tick; lastVx=worldVxMps; lastVz=worldVzMps;
        lastYaw=yawRadians; initialized=true;
        return new State(tick,valid,longitudinal,lateral);
    }

    public synchronized ChassisAccelerationEstimator copy() {
        ChassisAccelerationEstimator c=new ChassisAccelerationEstimator();
        c.lastTick=lastTick; c.lastVx=lastVx; c.lastVz=lastVz;
        c.lastYaw=lastYaw; c.initialized=initialized;
        return c;
    }

    public synchronized void reset() {
        lastTick=0; lastVx=0; lastVz=0; lastYaw=0; initialized=false;
    }
}
