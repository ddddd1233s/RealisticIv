package dev.realisticiv.physics;

/**
 * Validated right-handed vehicle frame expressed in world coordinates.
 *
 * The frame axes are supplied explicitly: heading, side, and up. Local
 * coordinates passed to this class are coefficients along those axes, not
 * assumed Minecraft X/Y/Z or MTS wheelbasePoint component conventions.
 */
public final class VehicleWorldFrame {
    public static final class Vector {
        public final double x, y, z;
        private Vector(double x,double y,double z) { this.x=x; this.y=y; this.z=z; }
        public double length() { return Math.sqrt(x*x+y*y+z*z); }
    }

    public static final class WheelAxes {
        public final Vector forward;
        public final Vector lateral;
        private WheelAxes(Vector forward,Vector lateral) {
            this.forward=forward; this.lateral=lateral;
        }
    }

    private static final double ORTHOGONAL_TOLERANCE=1.0e-3;
    private final Vector heading, side, up;

    private VehicleWorldFrame(Vector heading,Vector side,Vector up) {
        this.heading=heading; this.side=side; this.up=up;
    }

    /**
     * Builds a frame from world-space heading and side vectors. Inputs must
     * already describe an almost orthogonal MTS/world basis; small drift is
     * corrected with Gram-Schmidt. The handedness convention is up=heading x side.
     */
    public static VehicleWorldFrame fromHeadingAndSide(
            double hx,double hy,double hz,double sx,double sy,double sz) {
        requireFinite(hx,hy,hz,sx,sy,sz);
        Vector h=normalize(hx,hy,hz);
        Vector rawSide=normalize(sx,sy,sz);
        double dot=dot(h,rawSide);
        if(Math.abs(dot)>ORTHOGONAL_TOLERANCE)
            throw new IllegalArgumentException("Heading and side axes are not orthogonal");
        Vector s=normalize(rawSide.x-dot*h.x,rawSide.y-dot*h.y,rawSide.z-dot*h.z);
        Vector u=normalize(cross(h,s));
        // Recompute side to ensure a numerically right-handed orthonormal frame.
        s=normalize(cross(u,h));
        return new VehicleWorldFrame(h,s,u);
    }

    public Vector getHeading() { return heading; }
    public Vector getSide() { return side; }
    public Vector getUp() { return up; }

    /** Converts coefficients along heading/side/up to a world-space vector. */
    public Vector toWorldVector(double alongHeading,double alongSide,double alongUp) {
        requireFinite(alongHeading,alongSide,alongUp);
        return new Vector(
                heading.x*alongHeading+side.x*alongSide+up.x*alongUp,
                heading.y*alongHeading+side.y*alongSide+up.y*alongUp,
                heading.z*alongHeading+side.z*alongSide+up.z*alongUp);
    }

    /** Converts a vehicle-frame offset into a world-space point. */
    public Vector toWorldPoint(double originX,double originY,double originZ,
            double alongHeading,double alongSide,double alongUp) {
        requireFinite(originX,originY,originZ);
        Vector offset=toWorldVector(alongHeading,alongSide,alongUp);
        return new Vector(originX+offset.x,originY+offset.y,originZ+offset.z);
    }

    /**
     * Builds steered wheel axes. Positive steering rotates heading toward side;
     * lateral is kept perpendicular and positive toward side at zero steer.
     */
    public WheelAxes wheelAxes(double steeringAngleRadians) {
        if(!finite(steeringAngleRadians))
            throw new IllegalArgumentException("Steering angle must be finite");
        double c=Math.cos(steeringAngleRadians), s=Math.sin(steeringAngleRadians);
        Vector forward=normalize(
                heading.x*c+side.x*s,
                heading.y*c+side.y*s,
                heading.z*c+side.z*s);
        Vector lateral=normalize(cross(up,forward));
        return new WheelAxes(forward,lateral);
    }

    private static Vector normalize(Vector value) {
        return normalize(value.x,value.y,value.z);
    }

    private static Vector normalize(double x,double y,double z) {
        double n=Math.sqrt(x*x+y*y+z*z);
        if(!finite(n)||n<1.0e-9)
            throw new IllegalArgumentException("Vehicle basis contains a zero or invalid axis");
        return new Vector(x/n,y/n,z/n);
    }
    private static double dot(Vector a,Vector b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
    private static Vector cross(Vector a,Vector b) {
        return new Vector(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);
    }
    private static void requireFinite(double... values) {
        for(double value:values) if(!finite(value))
            throw new IllegalArgumentException("Vehicle frame values must be finite");
    }
    private static boolean finite(double value) {
        return !Double.isNaN(value)&&!Double.isInfinite(value);
    }
}
