package dev.realisticiv.integration;

import dev.realisticiv.physics.ContactPointVelocity;
import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.TireSlipKinematics;
import dev.realisticiv.physics.VehicleWorldFrame;

/** Derives tire slip at measured terrain hit points from independent wheel spin. */
public final class MtsTireSlipTelemetry {
    public static final class WheelSlip {
        public final int cornerIndex;
        public final boolean valid;
        public final double slipRatio, slipAngleRad;
        public final double contactLongitudinalSpeedMps, contactLateralSpeedMps, wheelCircumferentialSpeedMps;
        private WheelSlip(int i, boolean v, double r, double a, double x, double y, double t) {
            cornerIndex=i; valid=v; slipRatio=r; slipAngleRad=a;
            contactLongitudinalSpeedMps=x; contactLateralSpeedMps=y; wheelCircumferentialSpeedMps=t;
        }
        private static WheelSlip invalid(int i) {
            return new WheelSlip(i,false,Double.NaN,Double.NaN,Double.NaN,Double.NaN,Double.NaN);
        }
    }
    public static final class Snapshot {
        private final WheelSlip[] wheels;
        private Snapshot(WheelSlip[] values) { wheels=values.clone(); }
        public WheelSlip getWheel(int i) {
            if(i<0||i>=4) throw new IndexOutOfBoundsException("Corner must be FL/FR/RL/RR");
            return wheels[i];
        }
        public boolean isComplete() { for(WheelSlip w:wheels) if(w==null||!w.valid) return false; return true; }
        public void applyTo(FourWheelSolver.WheelInput[] inputs) {
            if(inputs==null||inputs.length!=4) throw new IllegalArgumentException("Four wheel inputs required");
            for(int i=0;i<4;i++) if(inputs[i]==null) throw new IllegalArgumentException("Null wheel input");
            for(int i=0;i<4;i++) {
                WheelSlip w=wheels[i];
                inputs[i].slipRatio=w.valid?w.slipRatio:0.0;
                inputs[i].slipAngleRad=w.valid?w.slipAngleRad:0.0;
                inputs[i].hasMeasuredSlipState=w.valid;
            }
        }
    }
    private MtsTireSlipTelemetry() {}

    public static Snapshot calculate(double ox,double oy,double oz,
            double hx,double hy,double hz,double sx,double sy,double sz,
            double vx,double vy,double vz,double wx,double wy,double wz,
            MtsTerrainContactAdapter.Snapshot terrain,double[] steering,
            double[] wheelOmega,double[] radius) {
        double[] scalars={ox,oy,oz,vx,vy,vz,wx,wy,wz};
        for(double v:scalars) if(!finite(v)) throw new IllegalArgumentException("Non-finite chassis kinematics");
        if(terrain==null||steering==null||steering.length!=4||wheelOmega==null||wheelOmega.length!=4
                ||radius==null||radius.length!=4) throw new IllegalArgumentException("Four wheel telemetry values required");
        VehicleWorldFrame frame=VehicleWorldFrame.fromHeadingAndSide(hx,hy,hz,sx,sy,sz);
        WheelSlip[] result=new WheelSlip[4];
        for(int i=0;i<4;i++) {
            MtsTerrainContactAdapter.Contact c=terrain.getContact(i);
            if(c==null||!c.valid||!c.solid||c.liquid||!finite(c.hitX)||!finite(c.hitY)||!finite(c.hitZ)
                    ||!finite(steering[i])||Math.abs(steering[i])>1.2||!finite(wheelOmega[i])
                    ||!finite(radius[i])||radius[i]<=0) { result[i]=WheelSlip.invalid(i); continue; }
            VehicleWorldFrame.WheelAxes axes=frame.wheelAxes(steering[i]);
            try {
                ContactPointVelocity.Result point=ContactPointVelocity.calculate(vx,vy,vz,wx,wy,wz,
                        c.hitX-ox,c.hitY-oy,c.hitZ-oz,
                        axes.forward.x,axes.forward.y,axes.forward.z,
                        axes.lateral.x,axes.lateral.y,axes.lateral.z);
                TireSlipKinematics.Result slip=TireSlipKinematics.calculate(wheelOmega[i],radius[i],
                        point.longitudinalMetresPerSecond,point.lateralMetresPerSecond);
                result[i]=new WheelSlip(i,true,slip.longitudinalSlipRatio,slip.slipAngleRad,
                        slip.longitudinalContactSpeedMps,slip.lateralContactSpeedMps,slip.wheelCircumferentialSpeedMps);
            } catch(IllegalArgumentException invalid) { result[i]=WheelSlip.invalid(i); }
        }
        return new Snapshot(result);
    }
    private static boolean finite(double x) { return !Double.isNaN(x)&&!Double.isInfinite(x); }
}
