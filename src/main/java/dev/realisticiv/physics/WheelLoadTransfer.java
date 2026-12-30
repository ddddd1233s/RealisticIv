package dev.realisticiv.physics;

/** Quasi-static FL/FR/RL/RR normal-load transfer. Coordinates x forward, y left, z up; SI units. */
public final class WheelLoadTransfer {
    private static final double G = 9.80665;
    private static final double MIN_GEOMETRY_TOLERANCE_M = 0.02;
    private static final double RELATIVE_GEOMETRY_TOLERANCE = 0.02;
    private WheelLoadTransfer() { }

    public static final class Input {
        public final double cgX, cgY, cgHeight, longitudinalAcceleration, lateralAcceleration;
        public Input(double cgX, double cgY, double cgHeight, double longitudinalAcceleration,
                     double lateralAcceleration) {
            double[] v = {cgX,cgY,cgHeight,longitudinalAcceleration,lateralAcceleration};
            for (double n : v) if (!Double.isFinite(n)) throw new IllegalArgumentException("Load-transfer input must be finite");
            if (!(cgHeight > 0.0)) throw new IllegalArgumentException("CG height must be positive");
            this.cgX=cgX; this.cgY=cgY; this.cgHeight=cgHeight;
            this.longitudinalAcceleration=longitudinalAcceleration; this.lateralAcceleration=lateralAcceleration;
        }
    }

    /**
     * Negative loads are clamped to zero to represent wheel lift; FL, FR, RL, RR.
     * Pack-derived wheel mounts are not always perfectly symmetric. Axle and track
     * dimensions are therefore calculated from opposing-corner averages, while
     * small mount offsets are accepted within a 2 cm / 2% geometry tolerance.
     */
    public static double[] calculate(FourWheelSolver.WheelConfig[] w, double massKg, Input in) {
        if (w==null || w.length!=4 || in==null || !Double.isFinite(massKg) || !(massKg>0))
            throw new IllegalArgumentException("Four wheels, positive mass and input are required");
        for (FourWheelSolver.WheelConfig c:w)
            if(c==null || !Double.isFinite(c.xM) || !Double.isFinite(c.yM))
                throw new IllegalArgumentException("Wheel geometry must be finite");
        double frontX=(w[0].xM+w[1].xM)*.5, rearX=(w[2].xM+w[3].xM)*.5;
        double leftY=(w[0].yM+w[2].yM)*.5, rightY=(w[1].yM+w[3].yM)*.5;
        double wb=frontX-rearX, track=leftY-rightY;
        if(!(wb>.1) || !(track>.1))
            throw new IllegalArgumentException("Wheel geometry must have positive wheelbase and track");
        double xTolerance=Math.max(MIN_GEOMETRY_TOLERANCE_M,wb*RELATIVE_GEOMETRY_TOLERANCE);
        double yTolerance=Math.max(MIN_GEOMETRY_TOLERANCE_M,track*RELATIVE_GEOMETRY_TOLERANCE);
        if(Math.abs(w[0].xM-w[1].xM)>xTolerance
          || Math.abs(w[2].xM-w[3].xM)>xTolerance
          || Math.abs(w[0].yM-w[2].yM)>yTolerance
          || Math.abs(w[1].yM-w[3].yM)>yTolerance)
            throw new IllegalArgumentException("Wheel mounts are too asymmetric for four-corner load transfer");
        double fs=(in.cgX-rearX)/wb, ls=(in.cgY-rightY)/track;
        if(fs<0 || fs>1 || ls<0 || ls>1) throw new IllegalArgumentException("CG must lie inside wheel footprint");
        double weight=checked(massKg*G), front=weight*fs, rear=weight-front;
        double[] n={front*ls,front*(1-ls),rear*ls,rear*(1-ls)};
        double dx=checked(massKg*in.longitudinalAcceleration*in.cgHeight/wb);
        n[0]-=dx*ls; n[1]-=dx*(1-ls); n[2]+=dx*ls; n[3]+=dx*(1-ls);
        double dy=checked(massKg*in.lateralAcceleration*in.cgHeight/track);
        n[0]-=dy*fs; n[2]-=dy*(1-fs); n[1]+=dy*fs; n[3]+=dy*(1-fs);
        for(int i=0;i<4;i++) n[i]=Math.max(0,checked(n[i]));
        return n;
    }
    private static double checked(double v) {
        if(!Double.isFinite(v)) throw new IllegalArgumentException("Unrepresentable wheel load");
        return v;
    }
}
