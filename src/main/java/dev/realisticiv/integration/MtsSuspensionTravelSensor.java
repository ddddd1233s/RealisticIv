package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSuspensionKinematics;
import dev.realisticiv.physics.VehicleWorldFrame;

/**
 * Opt-in, per-vehicle suspension travel estimator. It derives hub-to-chassis
 * distance from explicitly calibrated mounts/axes and solid terrain ray hits.
 * It is a geometry estimate, not an MTS-native spring sensor.
 */
public final class MtsSuspensionTravelSensor {
    private static final int COUNT = 4;
    private static final double MIN_NORMAL_UP = 0.50;

    public static final class Calibration {
        private final double[][] mounts;
        private final double[][] axes;
        private final double[] rest, radius, compression, droop;
        private final double maxLateral;

        public Calibration(double[][] mountsHeadingSideUp, double[][] axesHeadingSideUp,
                double[] restLengthsM, double[] tireRadiiM,
                double[] maxCompressionM, double[] maxDroopM, double maxLateralDeviationM) {
            mounts = copyVectors(mountsHeadingSideUp, "mounts");
            axes = copyVectors(axesHeadingSideUp, "axes");
            rest = copyFour(restLengthsM, "restLengthsM", true);
            radius = copyFour(tireRadiiM, "tireRadiiM", true);
            compression = copyFour(maxCompressionM, "maxCompressionM", false);
            droop = copyFour(maxDroopM, "maxDroopM", false);
            if (!finite(maxLateralDeviationM) || maxLateralDeviationM <= 0.0)
                throw new IllegalArgumentException("maxLateralDeviationM must be positive");
            maxLateral = maxLateralDeviationM;
            for (int i=0;i<COUNT;i++) {
                double n=length(axes[i]);
                if (Math.abs(n-1.0)>1.0e-3 || axes[i][2] >= -0.05)
                    throw new IllegalArgumentException("Suspension axis must be normalized and point downward at corner "+i);
                if (rest[i] <= 0 || radius[i] <= 0 || compression[i] < 0 || droop[i] < 0
                        || compression[i] >= rest[i] || droop[i] >= rest[i])
                    throw new IllegalArgumentException("Invalid suspension calibration at corner "+i);
            }
        }
        private static double[][] copyVectors(double[][] values,String name) {
            if(values==null||values.length!=COUNT) throw new IllegalArgumentException(name+" requires four FL/FR/RL/RR vectors");
            double[][] copy=new double[COUNT][3];
            for(int i=0;i<COUNT;i++) {
                if(values[i]==null||values[i].length!=3) throw new IllegalArgumentException(name+" vector "+i+" must have three components");
                for(int j=0;j<3;j++) { if(!finite(values[i][j])) throw new IllegalArgumentException(name+" contains non-finite value"); copy[i][j]=values[i][j]; }
            }
            return copy;
        }
        private static double[] copyFour(double[] values,String name,boolean positive) {
            if(values==null||values.length!=COUNT) throw new IllegalArgumentException(name+" requires four FL/FR/RL/RR values");
            double[] copy=values.clone();
            for(double v:copy) if(!finite(v)||(positive&&v<=0)||(!positive&&v<0)) throw new IllegalArgumentException("Invalid "+name);
            return copy;
        }
    }

    public static final class Measurement {
        public final boolean valid;
        public final double measuredLengthM, compressionM, lateralDeviationM;
        private Measurement(boolean valid,double length,double compression,double lateral) {
            this.valid=valid; measuredLengthM=length; compressionM=compression; lateralDeviationM=lateral;
        }
    }

    private MtsSuspensionTravelSensor() { }

    public static Measurement[] measure(Calibration calibration,
            MtsVehicleKinematicsReader.Snapshot kinematics,
            double originX,double originY,double originZ,
            MtsGroundContactReader.CornerContact[] ground,
            MtsTerrainContactAdapter.Snapshot terrain) {
        Measurement[] result=new Measurement[COUNT];
        if(calibration==null||kinematics==null||!finite(originX)||!finite(originY)||!finite(originZ)||ground==null||ground.length!=COUNT||terrain==null) return invalidAll();
        VehicleWorldFrame frame=VehicleWorldFrame.fromHeadingAndSide(
                kinematics.headingX,kinematics.headingY,kinematics.headingZ,
                kinematics.sideX,kinematics.sideY,kinematics.sideZ);
        VehicleWorldFrame.Vector up=frame.getUp();
        for(int i=0;i<COUNT;i++) {
            MtsTerrainContactAdapter.Contact hit=terrain.getContact(i);
            MtsGroundContactReader.CornerContact contact=ground[i];
            if(hit==null||!hit.valid||!hit.solid||hit.liquid||!hit.normalValid
                    ||contact==null||!contact.isUsableGroundContact()) { result[i]=invalid(); continue; }
            double normalUp=hit.normalX*up.x+hit.normalY*up.y+hit.normalZ*up.z;
            if(!finite(normalUp)||normalUp<MIN_NORMAL_UP) { result[i]=invalid(); continue; }
            VehicleWorldFrame.Vector mount=frame.toWorldPoint(originX,originY,originZ,
                    calibration.mounts[i][0],calibration.mounts[i][1],calibration.mounts[i][2]);
            VehicleWorldFrame.Vector axis=frame.toWorldVector(
                    calibration.axes[i][0],calibration.axes[i][1],calibration.axes[i][2]);
            double hubX=hit.hitX+hit.normalX*calibration.radius[i];
            double hubY=hit.hitY+hit.normalY*calibration.radius[i];
            double hubZ=hit.hitZ+hit.normalZ*calibration.radius[i];
            double dx=hubX-mount.x,dy=hubY-mount.y,dz=hubZ-mount.z;
            double length=dx*axis.x+dy*axis.y+dz*axis.z;
            double lx=dx-length*axis.x,ly=dy-length*axis.y,lz=dz-length*axis.z;
            double lateral=Math.sqrt(lx*lx+ly*ly+lz*lz);
            double comp=calibration.rest[i]-length;
            boolean valid=finite(length)&&length>0&&finite(lateral)&&lateral<=calibration.maxLateral
                    &&comp<=calibration.compression[i]+1.0e-6&&comp>=-calibration.droop[i]-1.0e-6;
            result[i]=valid?new Measurement(true,length,comp,lateral):invalid();
        }
        return result;
    }

    public static FourWheelSuspensionKinematics.Result update(
            FourWheelSuspensionKinematics tracker,long tick,Calibration calibration,Measurement[] measurements,double dt) {
        if(tracker==null||calibration==null||measurements==null||measurements.length!=COUNT)
            throw new IllegalArgumentException("Complete suspension sensor input is required");
        double[] lengths=new double[COUNT];
        for(int i=0;i<COUNT;i++) {
            if(measurements[i]==null||!measurements[i].valid) { tracker.invalidate(); return null; }
            lengths[i]=measurements[i].measuredLengthM;
        }
        return tracker.update(tick,calibration.rest,lengths,calibration.compression,calibration.droop,dt);
    }

    private static Measurement[] invalidAll(){ Measurement[] a=new Measurement[COUNT]; for(int i=0;i<COUNT;i++)a[i]=invalid(); return a; }
    private static Measurement invalid(){ return new Measurement(false,Double.NaN,Double.NaN,Double.NaN); }
    private static double length(double[] v){return Math.sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);}
    private static boolean finite(double v){return !Double.isNaN(v)&&!Double.isInfinite(v);}
}
