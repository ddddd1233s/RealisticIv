package dev.realisticiv.physics;
import org.junit.Test;
import static org.junit.Assert.*;

public class ChassisAttitudeModelTest {
    private FourWheelSolver.WheelConfig[] configs(){
        FourWheelSolver.WheelConfig[] c=new FourWheelSolver.WheelConfig[4];
        for(int i=0;i<4;i++){c[i]=new FourWheelSolver.WheelConfig();c[i].xM=i<2?1.2:-1.2;c[i].yM=(i%2==0)?.75:-.75;}
        return c;
    }
    private FourWheelSolver.WheelInput[] inputs(){
        FourWheelSolver.WheelInput[] in=new FourWheelSolver.WheelInput[4];
        for(int i=0;i<4;i++)in[i]=new FourWheelSolver.WheelInput();
        return in;
    }
    @Test public void symmetricSuspensionCreatesNoBodyAttitudeMoment(){
        FourWheelSolver.AxleResult r=FourWheelSolver.solve(configs(),inputs(),1200,1.0/60);
        assertEquals(0,r.rollMomentNm,1e-9);assertEquals(0,r.pitchMomentNm,1e-9);
        ChassisAttitudeModel.State s=new ChassisAttitudeModel().step(r,new ChassisAttitudeModel.Config(),1.0/60);
        assertEquals(0,s.rollRad,0);assertEquals(0,s.pitchRad,0);
    }
    @Test public void leftRightAndFrontRearSuspensionDifferencesCreateRollAndPitch(){
        FourWheelSolver.WheelInput[] in=inputs();
        in[0].compressionM=.12;in[2].compressionM=.12;
        FourWheelSolver.AxleResult roll=FourWheelSolver.solve(configs(),in,1200,1.0/60);
        assertTrue(roll.rollMomentNm>0);
        in=inputs();in[0].compressionM=.12;in[1].compressionM=.12;
        FourWheelSolver.AxleResult pitch=FourWheelSolver.solve(configs(),in,1200,1.0/60);
        assertTrue(pitch.pitchMomentNm<0);
    }
    @Test public void bodyAttitudeIntegratesAndRespectsCalibratedLimits(){
        ChassisAttitudeModel model=new ChassisAttitudeModel();
        ChassisAttitudeModel.Config c=new ChassisAttitudeModel.Config();c.rollDampingNms=0;c.maxRollRad=.02;
        FourWheelSolver.AxleResult r=new FourWheelSolver.AxleResult();r.rollMomentNm=6000;
        ChassisAttitudeModel.State s=model.step(r,c,.05);
        assertTrue(s.rollRad>0);assertEquals(.02,s.rollRad,0);
        assertTrue(s.rollRateRadps<=0);
    }
    @Test public void dampingReducesAngularVelocityWhenMomentIsRemoved(){
        ChassisAttitudeModel model=new ChassisAttitudeModel();
        ChassisAttitudeModel.Config c=new ChassisAttitudeModel.Config();
        FourWheelSolver.AxleResult r=new FourWheelSolver.AxleResult();r.rollMomentNm=500;
        model.step(r,c,.02);double rate=model.snapshot().rollRateRadps;
        r.rollMomentNm=0;ChassisAttitudeModel.State after=model.step(r,c,.02);
        assertTrue(Math.abs(after.rollRateRadps)<Math.abs(rate));
    }
    @Test public void invalidStepDoesNotCorruptAttitudeState(){
        ChassisAttitudeModel model=new ChassisAttitudeModel();ChassisAttitudeModel.State before=model.snapshot();
        try{model.step(new FourWheelSolver.AxleResult(),new ChassisAttitudeModel.Config(),Double.NaN);fail();}
        catch(IllegalArgumentException expected){}
        assertEquals(before.rollRad,model.snapshot().rollRad,0);
    }
}
