package dev.realisticiv.physics;

/**
 * Converts explicitly supplied SI engine torque curves into per-wheel drive
 * torque. Optional traction capacities enable axle LSD and AWD center-diff
 * allocation; absent setup preserves the legacy equal split.
 */
public final class PowertrainTorqueDistributor {
    public static final class TorquePoint {
        public final double rpm;
        public final double torqueNm;
        public TorquePoint(double rpm, double torqueNm) {
            if (!finite(rpm) || rpm < 0 || !finite(torqueNm) || torqueNm < 0)
                throw new IllegalArgumentException("Torque curve points must be finite and non-negative");
            this.rpm = rpm; this.torqueNm = torqueNm;
        }
    }

    public static final class TorqueCurve {
        private final TorquePoint[] points;
        public TorqueCurve(TorquePoint[] points) {
            if (points == null || points.length < 2) throw new IllegalArgumentException("At least two torque curve points are required");
            this.points = points.clone();
            for (int i=0;i<this.points.length;i++) {
                if (this.points[i] == null) throw new IllegalArgumentException("Torque curve cannot contain null points");
                if (i>0 && !(this.points[i].rpm > this.points[i-1].rpm))
                    throw new IllegalArgumentException("Torque curve RPM values must be strictly increasing");
            }
        }
        public double torqueAt(double rpm) {
            if (!finite(rpm) || rpm < 0) throw new IllegalArgumentException("Engine RPM must be finite and non-negative");
            if (rpm <= points[0].rpm) return points[0].torqueNm;
            int last=points.length-1;
            if (rpm >= points[last].rpm) return points[last].torqueNm;
            for(int i=1;i<points.length;i++) if(rpm<=points[i].rpm) {
                TorquePoint a=points[i-1], b=points[i];
                return checked(a.torqueNm+(b.torqueNm-a.torqueNm)*((rpm-a.rpm)/(b.rpm-a.rpm)),"interpolated engine torque");
            }
            throw new IllegalStateException("Torque curve interpolation failed");
        }
    }

    /** Per-engine traction calibration. Capacities use FL, FR, RL, RR order. */
    public static final class DifferentialSetup {
        public final double[] wheelCapacityNm;
        public final double frontBiasRatio, rearBiasRatio;
        public final double frontPreloadNm, rearPreloadNm;
        public final double nominalFrontFraction, centerBiasRatio, centerPreloadNm;
        public DifferentialSetup(double[] wheelCapacityNm,
                double frontBiasRatio, double frontPreloadNm,
                double rearBiasRatio, double rearPreloadNm,
                double nominalFrontFraction, double centerBiasRatio, double centerPreloadNm) {
            if (wheelCapacityNm == null || wheelCapacityNm.length != 4)
                throw new IllegalArgumentException("Four wheel capacities are required");
            this.wheelCapacityNm=wheelCapacityNm.clone();
            for(double c:this.wheelCapacityNm) if(!finite(c)||c<0)
                throw new IllegalArgumentException("Wheel capacities must be finite and non-negative");
            if(!finite(frontBiasRatio)||frontBiasRatio<1||!finite(rearBiasRatio)||rearBiasRatio<1
                    ||!finite(frontPreloadNm)||frontPreloadNm<0||!finite(rearPreloadNm)||rearPreloadNm<0
                    ||!finite(nominalFrontFraction)||nominalFrontFraction<=0||nominalFrontFraction>=1
                    ||!finite(centerBiasRatio)||centerBiasRatio<1||!finite(centerPreloadNm)||centerPreloadNm<0)
                throw new IllegalArgumentException("Invalid differential calibration");
            this.frontBiasRatio=frontBiasRatio; this.frontPreloadNm=frontPreloadNm;
            this.rearBiasRatio=rearBiasRatio; this.rearPreloadNm=rearPreloadNm;
            this.nominalFrontFraction=nominalFrontFraction;
            this.centerBiasRatio=centerBiasRatio; this.centerPreloadNm=centerPreloadNm;
        }
    }

    public static final class EngineInput {
        public final TorqueCurve torqueCurve;
        public final double rpm, throttle, gearRatio, finalDriveRatio, drivetrainEfficiency;
        /** -1 reverse, 0 neutral/disconnected, +1 forward. */
        public final int gearDirection;
        public final boolean running;
        /** Four solver corners in FL, FR, RL, RR order. */
        public final boolean[] drivenCorners;
        public final DifferentialSetup differentialSetup;

        public EngineInput(TorqueCurve curve,double rpm,double throttle,double gearRatio,
                double finalDriveRatio,double efficiency,int direction,boolean running,boolean[] driven) {
            this(curve,rpm,throttle,gearRatio,finalDriveRatio,efficiency,direction,running,driven,null);
        }
        public EngineInput(TorqueCurve curve,double rpm,double throttle,double gearRatio,
                double finalDriveRatio,double efficiency,int direction,boolean running,
                boolean[] driven,DifferentialSetup differentialSetup) {
            if(curve==null) throw new IllegalArgumentException("Torque curve is required");
            if(!finite(rpm)||rpm<0) throw new IllegalArgumentException("Invalid engine RPM");
            if(!finite(throttle)||throttle<0||throttle>1) throw new IllegalArgumentException("Throttle must be in [0, 1]");
            if(!finite(gearRatio)||gearRatio<0) throw new IllegalArgumentException("Gear ratio magnitude must be finite and non-negative");
            if(!finite(finalDriveRatio)||finalDriveRatio<0) throw new IllegalArgumentException("Final drive ratio must be finite and non-negative");
            if(!finite(efficiency)||efficiency<0||efficiency>1) throw new IllegalArgumentException("Drivetrain efficiency must be in [0, 1]");
            if(direction < -1 || direction > 1) throw new IllegalArgumentException("Gear direction must be -1, 0 or 1");
            if(driven==null||driven.length!=4) throw new IllegalArgumentException("Exactly four driven-corner flags are required");
            this.torqueCurve=curve; this.rpm=rpm; this.throttle=throttle; this.gearRatio=gearRatio;
            this.finalDriveRatio=finalDriveRatio; this.drivetrainEfficiency=efficiency;
            this.gearDirection=direction; this.running=running; this.drivenCorners=driven.clone();
            this.differentialSetup=differentialSetup;
        }
    }

    public static final class Result {
        public final double[] wheelDriveTorqueNm, engineCrankTorqueNm, engineOutputTorqueNm;
        private Result(double[] wheel,double[] crank,double[] output) {
            wheelDriveTorqueNm=wheel.clone(); engineCrankTorqueNm=crank.clone(); engineOutputTorqueNm=output.clone();
        }
        public Result copy(){return new Result(wheelDriveTorqueNm,engineCrankTorqueNm,engineOutputTorqueNm);}
        public void applyTo(FourWheelSolver.WheelConfig[] wheels) {
            if(wheels==null||wheels.length!=4) throw new IllegalArgumentException("Exactly four wheel configs are required");
            for(FourWheelSolver.WheelConfig w:wheels) if(w==null) throw new IllegalArgumentException("Wheel configs cannot contain null");
            for(int i=0;i<4;i++) wheels[i].driveTorqueNm=wheelDriveTorqueNm[i];
        }
    }

    private PowertrainTorqueDistributor(){}

    public static Result calculate(EngineInput[] engines) {
        if(engines==null) throw new IllegalArgumentException("Engine inputs are required");
        double[] wheel=new double[4], crank=new double[engines.length], output=new double[engines.length];
        for(int e=0;e<engines.length;e++) {
            EngineInput in=engines[e];
            if(in==null) throw new IllegalArgumentException("Engine input cannot be null");
            int count=0; for(boolean d:in.drivenCorners) if(d) count++;
            if(!in.running||in.gearDirection==0||in.throttle==0||in.gearRatio==0
                    ||in.finalDriveRatio==0||in.drivetrainEfficiency==0||count==0) continue;
            double c=checked(in.torqueCurve.torqueAt(in.rpm)*in.throttle,"throttle-scaled crank torque");
            double g=checked(c*in.gearRatio,"gearbox torque");
            double f=checked(g*in.finalDriveRatio,"final-drive torque");
            double out=checked(f*in.drivetrainEfficiency*in.gearDirection,"drivetrain output torque");
            crank[e]=c; output[e]=out;
            double[] allocated=in.differentialSetup==null
                    ? equalSplit(out,in.drivenCorners,count)
                    : allocateWithDifferentials(out,in.drivenCorners,in.differentialSetup);
            for(int i=0;i<4;i++) wheel[i]=checked(wheel[i]+allocated[i],"combined wheel drive torque");
        }
        return new Result(wheel,crank,output);
    }

    private static double[] equalSplit(double torque,boolean[] driven,int count) {
        double[] result=new double[4]; double each=checked(torque/count,"per-wheel drive torque");
        for(int i=0;i<4;i++) if(driven[i]) result[i]=each;
        return result;
    }

    private static double[] allocateWithDifferentials(double torque,boolean[] driven,DifferentialSetup d) {
        double[] result=new double[4];
        double frontCap=(driven[0]?d.wheelCapacityNm[0]:0)+(driven[1]?d.wheelCapacityNm[1]:0);
        double rearCap=(driven[2]?d.wheelCapacityNm[2]:0)+(driven[3]?d.wheelCapacityNm[3]:0);
        boolean front=driven[0]||driven[1], rear=driven[2]||driven[3];
        double frontTorque=0,rearTorque=0;
        if(front&&rear) {
            CenterDifferential.Result center=CenterDifferential.allocate(torque,frontCap,rearCap,
                    d.nominalFrontFraction,d.centerBiasRatio,d.centerPreloadNm);
            frontTorque=center.frontTorqueNm; rearTorque=center.rearTorqueNm;
        } else if(front) frontTorque=copySign(Math.min(Math.abs(torque),frontCap),torque);
        else if(rear) rearTorque=copySign(Math.min(Math.abs(torque),rearCap),torque);
        allocateAxle(frontTorque,driven[0],driven[1],d.wheelCapacityNm[0],d.wheelCapacityNm[1],
                d.frontBiasRatio,d.frontPreloadNm,result,0);
        allocateAxle(rearTorque,driven[2],driven[3],d.wheelCapacityNm[2],d.wheelCapacityNm[3],
                d.rearBiasRatio,d.rearPreloadNm,result,2);
        return result;
    }

    private static void allocateAxle(double torque,boolean leftDriven,boolean rightDriven,
            double leftCap,double rightCap,double bias,double preload,double[] out,int offset) {
        if(leftDriven&&rightDriven) {
            LimitedSlipDifferential.Result axle=LimitedSlipDifferential.allocate(torque,leftCap,rightCap,bias,preload);
            out[offset]=axle.leftTorqueNm; out[offset+1]=axle.rightTorqueNm;
        } else if(leftDriven) out[offset]=copySign(Math.min(Math.abs(torque),leftCap),torque);
        else if(rightDriven) out[offset+1]=copySign(Math.min(Math.abs(torque),rightCap),torque);
    }
    private static double copySign(double magnitude,double sign){return Math.copySign(magnitude,sign);}
    private static double checked(double v,String q){if(!finite(v))throw new IllegalArgumentException("Unrepresentable "+q);return v;}
    private static boolean finite(double v){return !Double.isNaN(v)&&!Double.isInfinite(v);}
}
