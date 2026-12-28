package dev.realisticiv.integration;

/**
 * Estimates world-space angular velocity from consecutive MTS heading/side
 * basis snapshots. The basis must be a right-handed orthonormal frame:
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

    /** First sample seeds the estimator and returns invalid (no derivative yet). */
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
        if(s==null) return resetInvalid();
        double[] cross=cross(h,s);
        double[] u=normalize(cross[0],cross[1],cross[2]);
        if(u==null) return resetInvalid();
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
            previous=current; previousTimeSeconds=timeSeconds;
            return new Result(true,ax/dt,ay/dt,az/dt,dt);
        }
        if(Math.PI-angle<1.0e-5) {
            // At pi the skew-symmetric terms vanish. Recover signs from
            // symmetric off-diagonal terms using the largest diagonal.
            if(delta[0][0]>=delta[1][1] && delta[0][0]>=delta[2][2]) {
                ax=Math.sqrt(Math.max(0.0,(delta[0][0]+1.0)*0.5));
                if(ax<1.0e-8) return reseedInvalid(current,timeSeconds,dt);
                ay=(delta[0][1]+delta[1][0])/(4.0*ax);
                az=(delta[0][2]+delta[2][0])/(4.0*ax);
            } else if(delta[1][1]>=delta[2][2]) {
                ay=Math.sqrt(Math.max(0.0,(delta[1][1]+1.0)*0.5));
                if(ay<1.0e-8) return reseedInvalid(current,timeSeconds,dt);
                ax=(delta[0][1]+delta[1][0])/(4.0*ay);
                az=(delta[1][2]+delta[2][1])/(4.0*ay);
            } else {
                az=Math.sqrt(Math.max(0.0,(delta[2][2]+1.0)*0.5));
                if(az<1.0e-8) return reseedInvalid(current,timeSeconds,dt);
                ax=(delta[0][2]+delta[2][0])/(4.0*az);
                ay=(delta[1][2]+delta[2][1])/(4.0*az);
            }
            double norm=Math.sqrt(ax*ax+ay*ay+az*az);
            if(!finite(norm)||norm<1.0e-8) return reseedInvalid(current,timeSeconds,dt);
            ax/=norm; ay/=norm; az/=norm;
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

    private Result reseedInvalid(double[] frame,double time,double dt) {
        previous=frame; previousTimeSeconds=time; return Result.invalid(dt);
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
