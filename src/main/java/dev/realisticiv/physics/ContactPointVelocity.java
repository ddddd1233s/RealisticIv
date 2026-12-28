package dev.realisticiv.physics;

/** World-space rigid-body velocity at a wheel contact point, in SI units. */
public final class ContactPointVelocity {
    public static final class Result {
        public final double worldXMetresPerSecond, worldYMetresPerSecond, worldZMetresPerSecond;
        public final double longitudinalMetresPerSecond, lateralMetresPerSecond;
        private Result(double x,double y,double z,double longitudinal,double lateral) {
            worldXMetresPerSecond=x; worldYMetresPerSecond=y; worldZMetresPerSecond=z;
            longitudinalMetresPerSecond=longitudinal; lateralMetresPerSecond=lateral;
        }
    }
    private ContactPointVelocity() { }

    /**
     * v_contact = v_reference + omega x r.
     * Every vector is world-space: linear velocity m/s, angular velocity rad/s,
     * offset meters, wheel forward/lateral axes (normalized internally).
     */
    public static Result calculate(double vx,double vy,double vz,
            double wx,double wy,double wz, double rx,double ry,double rz,
            double fx,double fy,double fz, double lx,double ly,double lz) {
        double[] values={vx,vy,vz,wx,wy,wz,rx,ry,rz,fx,fy,fz,lx,ly,lz};
        for(double value:values) if(!finite(value))
            throw new IllegalArgumentException("Contact kinematics inputs must be finite");
        double x=vx+wy*rz-wz*ry;
        double y=vy+wz*rx-wx*rz;
        double z=vz+wx*ry-wy*rx;
        double fl=length(fx,fy,fz), ll=length(lx,ly,lz);
        if(fl<=1.0e-9 || ll<=1.0e-9)
            throw new IllegalArgumentException("Wheel axes must be non-zero");
        fx/=fl; fy/=fl; fz/=fl; lx/=ll; ly/=ll; lz/=ll;
        return new Result(x,y,z,x*fx+y*fy+z*fz,x*lx+y*ly+z*lz);
    }
    private static double length(double x,double y,double z) {
        return Math.sqrt(x*x+y*y+z*z);
    }
    private static boolean finite(double x) {
        return !Double.isNaN(x)&&!Double.isInfinite(x);
    }
}
