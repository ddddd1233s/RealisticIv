package dev.realisticiv.physics;
import org.junit.Test;
import static org.junit.Assert.*;
public class VerticalChassisDynamicsTest {
    private FourWheelSolver.AxleResult forces(double each){FourWheelSolver.AxleResult r=new FourWheelSolver.AxleResult();for(FourWheelSolver.WheelResult w:r.wheels)w.normalLoadN=each;return r;}
    @Test public void unsupportedVehicleFallsBallistically(){
        VerticalChassisDynamics d=new VerticalChassisDynamics();
        VerticalChassisDynamics.State s=d.step(1,1200,forces(0),1.0/60);
        assertTrue(s.airborne);assertEquals(0,s.totalSupportForceN,0);assertEquals(-9.80665,s.verticalAccelerationMps2,1e-9);assertTrue(s.verticalVelocityMps<=1.0e-9);assertTrue(s.heightM<0);
    }
    @Test public void staticFourWheelSupportBalancesGravity(){
        VerticalChassisDynamics d=new VerticalChassisDynamics();
        VerticalChassisDynamics.State s=d.step(1,1200,forces(1200*9.80665/4),1.0/60);
        assertFalse(s.airborne);assertEquals(0,s.verticalAccelerationMps2,1e-9);assertEquals(0,s.verticalVelocityMps,0);assertEquals(0,s.heightM,0);
    }
    @Test public void touchdownIsDetectedAndSuspensionForceArrestsFall(){
        VerticalChassisDynamics d=new VerticalChassisDynamics();d.step(1,1200,forces(0),1.0/60);
        VerticalChassisDynamics.State s=d.step(2,1200,forces(1200*9.80665/2),1.0/60);
        assertTrue(s.justLanded);assertFalse(s.airborne);assertTrue(s.verticalAccelerationMps2>0);assertTrue(s.verticalVelocityMps<=1.0e-9);
    }
    @Test public void invalidSamplesAndDuplicateTicksAreAtomic(){
        VerticalChassisDynamics d=new VerticalChassisDynamics();d.step(4,1200,forces(0),1.0/60);
        try{d.step(4,1200,forces(100),1.0/60);fail();}catch(IllegalArgumentException expected){}
        assertEquals(-9.80665,d.snapshot().verticalAccelerationMps2,1e-9);
        FourWheelSolver.AxleResult bad=forces(0);bad.wheels[2].normalLoadN=Double.NaN;
        try{d.step(5,1200,bad,1.0/60);fail();}catch(IllegalArgumentException expected){}
        assertTrue(d.snapshot().airborne);
    }
    @Test public void resetClearsVerticalVelocityAndTickHistory(){
        VerticalChassisDynamics d=new VerticalChassisDynamics();d.step(10,1200,forces(0),1.0/60);d.reset();
        VerticalChassisDynamics.State s=d.step(1,1200,forces(1200*9.80665/4),1.0/60);assertEquals(0,s.verticalVelocityMps,0);assertEquals(0,s.heightM,0);
    }
}