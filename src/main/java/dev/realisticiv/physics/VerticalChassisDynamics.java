package dev.realisticiv.physics;

/**
 * Sprung-body vertical/heave dynamics driven by four solved wheel normal reactions.
 * SI units; positive height and velocity are upward. The adapter supplies current
 * wheel contact results every fixed tick. No contact produces ballistic free fall;
 * landing forces come from the per-wheel spring/damper solver.
 */
public final class VerticalChassisDynamics {
    private static final double G = 9.80665;
    public static final class State {
        public final double heightM, verticalVelocityMps, verticalAccelerationMps2, totalSupportForceN;
        public final int contactingWheels;
        public final boolean airborne, justLanded;
        private State(double h,double v,double a,double support,int count,boolean air,boolean landed) {
            heightM=h; verticalVelocityMps=v; verticalAccelerationMps2=a; totalSupportForceN=support;
            contactingWheels=count; airborne=air; justLanded=landed;
        }
    }
    private double height, velocity, acceleration, support;
    private int contactCount;
    private long lastTick = Long.MIN_VALUE;
    private boolean initialized;

    /** Advances once per increasing tick; dt must be in (0, 0.1]. */
    public synchronized State step(long tick,double sprungMassKg,FourWheelSolver.AxleResult wheelForces,double dtSeconds) {
        if(wheelForces==null || !Double.isFinite(sprungMassKg) || sprungMassKg<=0
                || !Double.isFinite(dtSeconds) || dtSeconds<=0 || dtSeconds>0.1
                || (initialized && tick<=lastTick))
            throw new IllegalArgumentException("Invalid vertical chassis sample or non-monotonic tick");
        double nextSupport=0; int nextContacts=0;
        for(FourWheelSolver.WheelResult wheel:wheelForces.wheels) {
            if(wheel==null || !Double.isFinite(wheel.normalLoadN) || wheel.normalLoadN<0)
                throw new IllegalArgumentException("Wheel normal loads must be finite and non-negative");
            nextSupport=checked(nextSupport+wheel.normalLoadN);
            if(wheel.normalLoadN>1.0e-6) nextContacts++;
        }
        double nextAcceleration=checked(nextSupport/sprungMassKg-G);
        double nextVelocity=checked(velocity+nextAcceleration*dtSeconds);
        double nextHeight=checked(height+nextVelocity*dtSeconds);
        boolean landed=initialized && contactCount==0 && nextContacts>0;
        height=nextHeight; velocity=nextVelocity; acceleration=nextAcceleration;
        support=nextSupport; contactCount=nextContacts; lastTick=tick; initialized=true;
        return snapshot(landed);
    }
    public synchronized State snapshot(){return snapshot(false);}
    private State snapshot(boolean landed){return new State(height,velocity,acceleration,support,contactCount,contactCount==0,landed);}
    /** Independent copy for atomic multi-model runtime transactions. */
    public synchronized VerticalChassisDynamics copy(){
        VerticalChassisDynamics c=new VerticalChassisDynamics();
        c.height=height;c.velocity=velocity;c.acceleration=acceleration;c.support=support;
        c.contactCount=contactCount;c.lastTick=lastTick;c.initialized=initialized;return c;
    }
    public synchronized void reset(){height=0;velocity=0;acceleration=0;support=0;contactCount=0;lastTick=Long.MIN_VALUE;initialized=false;}
    private static double checked(double v){if(!Double.isFinite(v))throw new IllegalArgumentException("Unrepresentable vertical chassis state");return v;}
}