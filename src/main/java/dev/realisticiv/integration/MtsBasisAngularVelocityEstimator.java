package dev.realisticiv.integration;

/**
 * Estimates world-space angular velocity from consecutive MTS heading/side
 * basis snapshots. This avoids assigning Euler-angle semantics to MTS
 * rotation. The basis must be a right-handed orthonormal frame:
 * up = heading x side. Samples are timestamped in seconds.
 */
public final class MtsBasisAngularVelocityEstimator {
    public static final class Result {
        public final boolean valid;
        public final double worldXRadPerSecond, worldYRadPerSecond, worldZRadPerSecond;
        public final double sampleDeltaSeconds;
        private Result(boolean valid,double x,double y,double z,double dt) {
            this.valid=valid; worldXRadPerSecond=x; worldYRadPerSecond=y;
            worldZRadPerSecond=z; sampleDeltaSeconds=dt;
        }
        private static Result invalid(double dt) {
            return new Result(false,Double.NaN,Double.NaN,Double.NaN,dt);
        }
    }

    private double[] previous;
    private double previousTimeSeconds;

    /**
     * Feed world-space heading and side axes and a monotonic timestamp.
     * First sample seeds the estimator and returns invalid (no derivative yet).
     */
    public synchronized Result update(double hx,double hy,double hz,
            double sx,double sy,double sz,double timeSeconds) {
        double[] input={hx,hy,hz,sx,sy,sz,timeSeconds};
        for(double v:input) if(!finite(v)) return resetInvalid();
        double[] h=normalize(hx,hy,hz);
        double[] s=normalize(sx,sy,sz);
        if(h==null || s==null) return resetInvalid();
        double dot=dot(h,s);
        if(Math.abs(dot)>1.0e-3) return resetInvalid();
        // Gram-Schmidt removes harmless floating-point drift.
        s=normalize(s[0]-dot*h[0],s[1]-dot*h[1],s[2]-dot*h[2]);
        double[] u=normalize(cross(h,s)[0],cross(h,s)[1],cross(h,s)[2]);
        if(s==null || u==null) return resetInvalid();
        double[] current={h[0],h[1],h[2],s[0],s[1],s[2],u[0],u[1],u[2]};
        if(previous==null) {
            previous=current; previousTimeSeconds=timeSeconds;
            return Result.invalid(Double.NaN);
        }
        double dt=timeSeconds-previousTimeSeconds;
        if(!finite(dt) || dt<0.001 || dt>0.5) {
            previous=current; previousTimeSeconds=timeSeconds;
            return Result.invalid(dt);
        }

        // R_delta = R_current * transpose(R_previous), world-space rotation.
        double[][] delta=new double[3][3];
        for(int row=0;row<3;row++) for(int col=0;col<3;col++) {
            for(int axis=0;axis<3;axis++)
                delta[row][col]+=current[axis*3+row]*previous[axis*3+col];
        }
        double cos=(delta[0][0]+delta[1][1]+delta[2][2]-1.0)*0.5;
        cos=Math.max(-1.0,Math.min(1.0,cos));
        double angle=Math.acos(cos);
        double ax,ay,az;
        if(angle<1.0e-7) {
            ax=(delta[2][1]-delta[1][2])*0.5;
            ay=(delta[0][2]-delta[2][0])*0.5;
            az=(delta[1][0]-delta[0][1])*0.5;
            double scale=1.0/dt;
            previous=current; previousTimeSeconds=timeSeconds;
            return new Result(true,ax*scale,ay*scale,az*scale,dt);
        }
        if(Math.PI-angle<1.0e-5) {
            // Stable diagonal-based axis extraction near 180 degrees.
            ax=Math.sqrt(Math.max(0.0,(delta[0][0]+1.0)*0.5));
            ay=Math.sqrt(Math.max(0.0,(delta[1][1]+1.0)*0.5));
            az=Math.sqrt(Math.max(0.0,(delta[2][2]+1.0)*0.5));
            if(delta[2][1]-delta[1][2]<0) ax=-ax;
            if(delta[0][2]-delta[2][0]<0) ay=-ay;
            if(delta[1][0]-delta[0][1]<0) az=-az;
        } else {
            double scale=1.0/(2.0*Math.sin(angle));
            ax=(delta[2][1]-delta[1][2])*scale;
            ay=(delta[0][2]-delta[2][0])*scale;
            az=(delta[1][0]-delta[0][1])*scale;
        }
        double rate=angle/dt;
        previous=current; previousTimeSeconds=timeSeconds;
        return new Result(true,ax*rate,ay*rate,az*rate,dt);
    }

    public synchronized void reset() { previous=null; previousTimeSeconds=0.0; }
    private Result resetInvalid() { previous=null; return Result.invalid(Double.NaN); }
    private static double[] normalize(double x,double y,double z) {
        double n=Math.sqrt(x*x+y*y+z*z);
        if(!finite(n)||n<1.0e-9) return null;
        return new double[]{x/n,y/n,z/n};
    }
    private static double[] cross(double[] a,double[] b) {
        return new double[]{a[1]*b[2]-a[2]*b[1],
                a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};
    }
    private static double dot(double[] a,double[] b) {
        return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
    }
    private static boolean finite(double x) { return !Double.isNaN(x)&&!Double.isInfinite(x); }
}
