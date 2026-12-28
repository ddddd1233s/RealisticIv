package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class VehicleWorldFrameTest {
    @Test
    public void transformsVehicleCoordinatesThroughRotatedWorldBasis() {
        // heading points world +Z, side points world -X, up remains world +Y.
        VehicleWorldFrame frame=VehicleWorldFrame.fromHeadingAndSide(
                0,0,1, -1,0,0);
        VehicleWorldFrame.Vector v=frame.toWorldVector(3,2,1);
        assertEquals(-2.0,v.x,1.0e-12);
        assertEquals(1.0,v.y,1.0e-12);
        assertEquals(3.0,v.z,1.0e-12);
    }

    @Test
    public void transformsLocalOffsetRelativeToWorldOrigin() {
        VehicleWorldFrame frame=VehicleWorldFrame.fromHeadingAndSide(
                1,0,0, 0,1,0);
        VehicleWorldFrame.Vector p=frame.toWorldPoint(10,20,30, 2,-3,4);
        assertEquals(12.0,p.x,1.0e-12);
        assertEquals(17.0,p.y,1.0e-12);
        assertEquals(34.0,p.z,1.0e-12);
    }

    @Test
    public void zeroSteeringMatchesVehicleHeadingAndSide() {
        VehicleWorldFrame frame=VehicleWorldFrame.fromHeadingAndSide(
                1,0,0, 0,1,0);
        VehicleWorldFrame.WheelAxes axes=frame.wheelAxes(0.0);
        assertEquals(1.0,axes.forward.x,1.0e-12);
        assertEquals(0.0,axes.forward.y,1.0e-12);
        assertEquals(0.0,axes.lateral.x,1.0e-12);
        assertEquals(1.0,axes.lateral.y,1.0e-12);
    }

    @Test
    public void steeringRotatesForwardAxisTowardVehicleSide() {
        VehicleWorldFrame frame=VehicleWorldFrame.fromHeadingAndSide(
                1,0,0, 0,1,0);
        VehicleWorldFrame.WheelAxes axes=frame.wheelAxes(Math.PI/2.0);
        assertEquals(0.0,axes.forward.x,1.0e-12);
        assertEquals(1.0,axes.forward.y,1.0e-12);
        assertEquals(-1.0,axes.lateral.x,1.0e-12);
        assertEquals(0.0,axes.lateral.y,1.0e-12);
        assertEquals(1.0,axes.forward.length(),1.0e-12);
        assertEquals(1.0,axes.lateral.length(),1.0e-12);
    }

    @Test
    public void correctsSmallBasisDrift() {
        VehicleWorldFrame frame=VehicleWorldFrame.fromHeadingAndSide(
                1,0,0, 0.0002,1,0);
        assertEquals(0.0,frame.getHeading().x*frame.getSide().x
                +frame.getHeading().y*frame.getSide().y
                +frame.getHeading().z*frame.getSide().z,1.0e-12);
    }

    @Test(expected=IllegalArgumentException.class)
    public void rejectsClearlyNonOrthogonalBasis() {
        VehicleWorldFrame.fromHeadingAndSide(1,0,0, 1,1,0);
    }

    @Test(expected=IllegalArgumentException.class)
    public void rejectsZeroHeading() {
        VehicleWorldFrame.fromHeadingAndSide(0,0,0, 0,1,0);
    }

    @Test(expected=IllegalArgumentException.class)
    public void rejectsNonFiniteSteeringAngle() {
        VehicleWorldFrame frame=VehicleWorldFrame.fromHeadingAndSide(
                1,0,0, 0,1,0);
        frame.wheelAxes(Double.NaN);
    }
}
