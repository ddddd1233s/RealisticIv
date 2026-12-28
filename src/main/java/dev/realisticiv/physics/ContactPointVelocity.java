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

        double[] forward=normalize(fx,fy,fz,"Forward");
        double[] lateral=normalize(lx,ly,lz,"Lateral");
        double x=vx+wy*rz-wz*ry;
        double y=vy+wz*rx-wx*rz;
        double z=vz+wx*ry-wy*rx;
        requireFinite(x,"Contact velocity X");
        requireFinite(y,"Contact velocity Y");
        requireFinite(z,"Contact velocity Z");
        double longitudinal=x*forward[0]+y*forward[1]+z*forward[2];
        double lateralSpeed=x*lateral[0]+y*lateral[1]+z*lateral[2];
        requireFinite(longitudinal,"Longitudinal contact speed");
        requireFinite(lateralSpeed,"Lateral contact speed");
        return new Result(x,y,z,longitudinal,lateralSpeed);
    }

    /** Scale before taking the norm so finite, very large axes can be normalized safely. */
    private static double[] normalize(double x,double y,double z,String name) {
        double scale=Math.max(Math.abs(x),Math.max(Math.abs(y),Math.abs(z)));
        if(scale==0.0) throw new IllegalArgumentException(name+" wheel axis must be non-zero");
        double sx=x/scale, sy=y/scale, sz=z/scale;
        double length=Math.sqrt(sx*sx+sy*sy+sz*sz);
        if(!finite(length)||length==0.0)
            throw new IllegalArgumentException(name+" wheel axis cannot be normalized");
        return new double[]{sx/length,sy/length,sz/length};
    }

    private static void requireFinite(double value,String name) {
        if(!finite(value)) throw new IllegalArgumentException(name+" must remain finite");
    }
    private static boolean finite(double x) {
        return !Double.isNaN(x)&&!Double.isInfinite(x);
    }
}
