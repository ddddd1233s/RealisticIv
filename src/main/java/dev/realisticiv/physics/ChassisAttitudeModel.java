package dev.realisticiv.physics;

/**
 * Stateful sprung-body roll/pitch response driven by four-corner suspension
 * reaction moments. Angles are radians; moments/inertias are SI.
 * Corner coordinates and moments use x-forward, y-left, z-up body axes.
 */
public final class ChassisAttitudeModel {
    public static final class Config {
        public double rollInertiaKgM2 = 650.0;
        public double pitchInertiaKgM2 = 1800.0;
        public double rollDampingNms = 1800.0;
        public double pitchDampingNms = 3200.0;
        public double maxRollRad = 0.35;
        public double maxPitchRad = 0.25;
        public Config copy() {
            Config c = new Config();
            c.rollInertiaKgM2=rollInertiaKgM2; c.pitchInertiaKgM2=pitchInertiaKgM2;
            c.rollDampingNms=rollDampingNms; c.pitchDampingNms=pitchDampingNms;
            c.maxRollRad=maxRollRad; c.maxPitchRad=maxPitchRad;
            return c;
        }
        public void validate() {
            if (!positive(rollInertiaKgM2) || !positive(pitchInertiaKgM2)
                    || !nonNegative(rollDampingNms) || !nonNegative(pitchDampingNms)
                    || !positive(maxRollRad) || !positive(maxPitchRad)
                    || maxRollRad > 1.2 || maxPitchRad > 1.2)
                throw new IllegalArgumentException("Invalid chassis attitude calibration");
        }
    }

    public static final class State {
        public final double rollRad, pitchRad, rollRateRadps, pitchRateRadps;
        private State(double roll, double pitch, double rollRate, double pitchRate) {
            rollRad=roll; pitchRad=pitch; rollRateRadps=rollRate; pitchRateRadps=pitchRate;
        }
    }

    private double roll, pitch, rollRate, pitchRate;

    /** Integrates one complete solver result atomically; dt must be in (0, 0.1]. */
    public synchronized State step(FourWheelSolver.AxleResult forces, Config config, double dt) {
        if (forces==null || config==null || !Double.isFinite(dt) || dt<=0 || dt>0.1)
            throw new IllegalArgumentException("Valid attitude forces/config and dt in (0, 0.1] are required");
        config.validate();
        double[] input={forces.rollMomentNm,forces.pitchMomentNm,roll,pitch,rollRate,pitchRate};
        for(double v:input) if(!Double.isFinite(v))
            throw new IllegalArgumentException("Attitude state and moments must be finite");
        double rollAccel=checked((forces.rollMomentNm-config.rollDampingNms*rollRate)
                /config.rollInertiaKgM2);
        double pitchAccel=checked((forces.pitchMomentNm-config.pitchDampingNms*pitchRate)
                /config.pitchInertiaKgM2);
        double nextRollRate=checked(rollRate+rollAccel*dt);
        double nextPitchRate=checked(pitchRate+pitchAccel*dt);
        double nextRoll=roll+nextRollRate*dt;
        double nextPitch=pitch+nextPitchRate*dt;
        if(nextRoll>config.maxRollRad){nextRoll=config.maxRollRad;nextRollRate=Math.min(0,nextRollRate);}
        if(nextRoll< -config.maxRollRad){nextRoll=-config.maxRollRad;nextRollRate=Math.max(0,nextRollRate);}
        if(nextPitch>config.maxPitchRad){nextPitch=config.maxPitchRad;nextPitchRate=Math.min(0,nextPitchRate);}
        if(nextPitch< -config.maxPitchRad){nextPitch=-config.maxPitchRad;nextPitchRate=Math.max(0,nextPitchRate);}
        if(!Double.isFinite(nextRoll)||!Double.isFinite(nextPitch))
            throw new IllegalArgumentException("Unrepresentable chassis attitude");
        roll=nextRoll; pitch=nextPitch; rollRate=nextRollRate; pitchRate=nextPitchRate;
        return snapshot();
    }

    /** Independent copy for atomic runtime publication. */
    public synchronized ChassisAttitudeModel copy(){
        ChassisAttitudeModel c=new ChassisAttitudeModel();
        c.roll=roll;c.pitch=pitch;c.rollRate=rollRate;c.pitchRate=pitchRate;return c;
    }
    public synchronized State snapshot(){return new State(roll,pitch,rollRate,pitchRate);}
    public synchronized void reset(){roll=0;pitch=0;rollRate=0;pitchRate=0;}
    private static boolean positive(double v){return Double.isFinite(v)&&v>0;}
    private static boolean nonNegative(double v){return Double.isFinite(v)&&v>=0;}
    private static double checked(double v){if(!Double.isFinite(v))throw new IllegalArgumentException("Unrepresentable attitude dynamics");return v;}
}
