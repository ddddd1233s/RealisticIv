package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsTireSlipTelemetryTest {
    private MtsTerrainContactAdapter.Snapshot terrain() {
        MtsTerrainContactAdapter.Contact[] c=new MtsTerrainContactAdapter.Contact[4];
        for(int i=0;i<4;i++) c[i]=new MtsTerrainContactAdapter.Contact(i,true,0,0,0,
                i<2?-1:1,0,i%2==0?1:-1,0,true,0,"Y",true,0,1,0,true,false,0.6);
        return new MtsTerrainContactAdapter.Snapshot(c);
    }
    private MtsTireSlipTelemetry.Snapshot calculate(double[] spin,double[] steer) {
        return MtsTireSlipTelemetry.calculate(0,0,0,0,0,1,1,0,0,
                0,0,10,0,0,0,terrain(),steer,spin,new double[]{.5,.5,.5,.5});
    }
    @Test public void matchingTreadAndRoadSpeedsProduceZeroSlip() {
        MtsTireSlipTelemetry.Snapshot r=calculate(new double[]{20,20,20,20},new double[4]);
        assertTrue(r.isComplete());
        for(int i=0;i<4;i++) { assertEquals(0,r.getWheel(i).slipRatio,1e-12); assertEquals(0,r.getWheel(i).slipAngleRad,1e-12); }
    }
    @Test public void detectsWheelspinAndSteeringSlipAngle() {
        assertEquals(1.0/3.0,calculate(new double[]{30,20,20,20},new double[4]).getWheel(0).slipRatio,1e-12);
        assertTrue(Math.abs(calculate(new double[]{20,20,20,20},new double[]{.2,0,0,0}).getWheel(0).slipAngleRad)>.01);
    }
    @Test public void invalidTerrainClearsOnlyItsSlipProvenance() {
        MtsTerrainContactAdapter.Contact[] c=terrain().contacts.clone();
        c[2]=new MtsTerrainContactAdapter.Contact(2,false,0,0,0,Double.NaN,Double.NaN,Double.NaN,Double.NaN,
                false,Double.NaN,null,false,Double.NaN,Double.NaN,Double.NaN,false,false,Double.NaN);
        MtsTireSlipTelemetry.Snapshot r=MtsTireSlipTelemetry.calculate(0,0,0,0,0,1,1,0,0,
                0,0,10,0,0,0,new MtsTerrainContactAdapter.Snapshot(c),new double[4],
                new double[]{20,20,20,20},new double[]{.5,.5,.5,.5});
        assertFalse(r.isComplete());
        FourWheelSolver.WheelInput[] in=new FourWheelSolver.WheelInput[4];
        for(int i=0;i<4;i++){in[i]=new FourWheelSolver.WheelInput();in[i].hasMeasuredSlipState=true;}
        r.applyTo(in); assertFalse(in[2].hasMeasuredSlipState); assertTrue(in[0].hasMeasuredSlipState);
    }
}
