package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsSuspensionTravelSensorTest {
    private double[][] mounts() { return new double[][] {{0,-1,.8},{0,1,.8},{-2,-1,.8},{-2,1,.8}}; }
    private double[][] axes() { return new double[][] {{0,0,-1},{0,0,-1},{0,0,-1},{0,0,-1}}; }
    private double[] four(double v) { return new double[] {v,v,v,v}; }
    private MtsSuspensionTravelSensor.Calibration calibration() {
        return new MtsSuspensionTravelSensor.Calibration(mounts(),axes(),
                four(.5),four(.3),four(.2),four(.1),.2);
    }
    private MtsVehicleKinematicsReader.Snapshot kinematics() {
        return new MtsVehicleKinematicsReader.Snapshot(1000,1000,0,0,
                0,0,1, 1,0,0, 0,0,0, 0,0,0, 0,0,0);
    }
    private MtsGroundContactReader.CornerContact[] ground() {
        MtsGroundContactReader.CornerContact[] c=new MtsGroundContactReader.CornerContact[4];
        for(int i=0;i<4;i++) c[i]=MtsGroundContactReader.fromValues(i, i<2?(i==0?-1:1):(i==2?-1:1),-.2,i<2?0:-2,
                true,false,false,true,false,false,false,Double.NaN);
        return c;
    }
    private MtsTerrainContactAdapter.Snapshot terrain(boolean goodNormal) {
        MtsTerrainContactAdapter.Contact[] c=new MtsTerrainContactAdapter.Contact[4];
        double[] x={-1,1,-1,1}, z={0,0,-2,-2};
        for(int i=0;i<4;i++) c[i]=new MtsTerrainContactAdapter.Contact(i,true,
                Math.floor(x[i]),-1,Math.floor(z[i]), x[i],0,z[i],
                .2,true,.2,"Y",true,0,goodNormal?1:0,0,true,false,.6);
        return new MtsTerrainContactAdapter.Snapshot(c);
    }
    private MtsVehicleGeometryAdapter.Snapshot geometry(MtsGroundContactReader.CornerContact[] c) {
        return MtsGroundContactGeometryAdapter.adapt(0,0,0,kinematics(),c)==null?null:
                MtsVehicleGeometryAdapter.testSnapshot(0,0,0);
    }

    @Test public void rejectsMalformedAndNonDownwardCalibration() {
        try {
            new MtsSuspensionTravelSensor.Calibration(mounts(),
                    new double[][] {{0,0,1},{0,0,-1},{0,0,-1},{0,0,-1}},
                    four(.5),four(.3),four(.2),four(.1),.2);
            fail("upward axis must be rejected");
        } catch(IllegalArgumentException expected) { }
    }

    @Test public void measuresFourCalibratedCornersFromSolidTerrainHits() {
        MtsGroundContactReader.CornerContact[] ground=ground();
        MtsSuspensionTravelSensor.Measurement[] m=MtsSuspensionTravelSensor.measure(
                calibration(),kinematics(),0,0,0,ground,terrain(true));
        for(int i=0;i<4;i++) {
            assertTrue("corner "+i,m[i].valid);
            assertEquals(.5,m[i].measuredLengthM,1.0e-6);
            assertEquals(0,m[i].compressionM,1.0e-6);
        }
    }

    @Test public void rejectsSidewaysAndInvalidGroundNormals() {
        MtsGroundContactReader.CornerContact[] ground=ground();
        MtsSuspensionTravelSensor.Measurement[] m=MtsSuspensionTravelSensor.measure(
                calibration(),kinematics(),0,0,0,ground,terrain(false));
        for(int i=0;i<4;i++) assertFalse(m[i].valid);
    }
}
