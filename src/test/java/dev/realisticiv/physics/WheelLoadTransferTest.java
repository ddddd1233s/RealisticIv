package dev.realisticiv.physics;
import org.junit.Test;
import static org.junit.Assert.*;

public class WheelLoadTransferTest {
    private FourWheelSolver.WheelConfig[] wheels() {
        FourWheelSolver.WheelConfig[] w=new FourWheelSolver.WheelConfig[4];
        for(int i=0;i<4;i++){w[i]=new FourWheelSolver.WheelConfig();w[i].xM=i<2?1.2:-1.2;w[i].yM=(i==0||i==2)?.75:-.75;}
        return w;
    }
    @Test public void accelerationAndBrakingTransferLoadBetweenAxles() {
        double[] base=WheelLoadTransfer.calculate(wheels(),1200,new WheelLoadTransfer.Input(0,0,.55,0,0));
        double[] accel=WheelLoadTransfer.calculate(wheels(),1200,new WheelLoadTransfer.Input(0,0,.55,4,0));
        double[] brake=WheelLoadTransfer.calculate(wheels(),1200,new WheelLoadTransfer.Input(0,0,.55,-5,0));
        assertEquals(1200*9.80665,sum(base),1e-7);
        assertTrue(accel[2]+accel[3]>base[2]+base[3]);
        assertTrue(brake[0]+brake[1]>base[0]+base[1]);
    }
    @Test public void corneringTransfersLoadToOutsideWheels() {
        double[] base=WheelLoadTransfer.calculate(wheels(),1200,new WheelLoadTransfer.Input(0,0,.55,0,0));
        double[] turn=WheelLoadTransfer.calculate(wheels(),1200,new WheelLoadTransfer.Input(0,0,.55,0,5));
        assertTrue(turn[1]+turn[3]>base[1]+base[3]);
        assertEquals(1200*9.80665,sum(turn),1e-7);
    }
    @Test public void solverUsesTransferredLoadsForTireGrip() {
        FourWheelSolver.WheelConfig[] w=wheels(); FourWheelSolver.WheelInput[] in=new FourWheelSolver.WheelInput[4];
        for(int i=0;i<4;i++){in[i]=new FourWheelSolver.WheelInput();in[i].slipRatio=.1;}
        FourWheelSolver.AxleResult r=FourWheelSolver.solve(w,in,1200,1.0/60,
                new WheelLoadTransfer.Input(0,0,.55,4,0));
        assertTrue(r.wheels[2].normalLoadN>r.wheels[0].normalLoadN);
        assertTrue(r.wheels[2].longitudinalForceN>r.wheels[0].longitudinalForceN);
    }
    @Test public void highLateralAccelerationCanLiftInsideWheelWithoutNegativeLoad() {
        double[] n=WheelLoadTransfer.calculate(wheels(),1200,new WheelLoadTransfer.Input(0,0,.55,0,18));
        for(double v:n) assertTrue(v>=0);
        assertEquals(0,n[0],0);
    }
    private static double sum(double[] n){double s=0;for(double v:n)s+=v;return s;}
}
