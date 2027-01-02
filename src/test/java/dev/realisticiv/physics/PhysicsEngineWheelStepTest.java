package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class PhysicsEngineWheelStepTest {
    private FourWheelSolver.WheelConfig[] configs() {
        FourWheelSolver.WheelConfig[] result = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelConfig();
            result[i].xM = i < 2 ? 1.2 : -1.2;
            result[i].yM = i % 2 == 0 ? 0.75 : -0.75;
        }
        return result;
    }

    private FourWheelSolver.WheelInput[] contacts() {
        FourWheelSolver.WheelInput[] result = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            result[i] = new FourWheelSolver.WheelInput();
            result[i].surfaceGrip = 1.0;
        }
        return result;
    }

    @Test
    public void forwardTireForceAcceleratesAlongWorldPositiveZAtZeroYaw() {
        VehicleState state = new VehicleState();
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].slipRatio = 0.10;

        new PhysicsEngine().stepWithWheels(state, config, input);

        assertTrue("forward speed should increase", state.vz > 0.0);
        assertEquals("no lateral force should be generated", 0.0, state.vx, 1.0e-12);
        assertTrue(Double.isFinite(state.x));
        assertTrue(Double.isFinite(state.z));
    }

    @Test
    public void offCenterLongitudinalForceProducesExpectedYawDirection() {
        VehicleState state = new VehicleState();
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        // Only the left-front tire generates forward force.
        for (int i = 1; i < 4; i++) input[i].inContact = false;
        input[0].slipRatio = 0.10;

        new PhysicsEngine().stepWithWheels(state, config, input);

        // Solver convention: yaw moment = x * Fy - y * Fx.
        // A positive forward force at positive lateral offset gives negative yaw.
        assertTrue("left-side forward force should create negative yaw", state.yawRate < 0.0);
        assertTrue(Double.isFinite(state.yaw));
        assertTrue(Double.isFinite(state.yawRate));
    }

    @Test
    public void noContactDoesNotCreateTireAccelerationOrYaw() {
        VehicleState state = new VehicleState();
        state.vx = 2.0;
        state.vz = 4.0;
        state.yawRate = 0.25;
        FourWheelSolver.WheelInput[] input = contacts();
        for (FourWheelSolver.WheelInput wheel : input) wheel.inContact = false;

        new PhysicsEngine().stepWithWheels(state, configs(), input);

        assertEquals(2.0, state.vx, 1.0e-12);
        assertTrue("aero and rolling resistance must slow an unpowered moving vehicle",
                state.vz < 4.0);
        assertEquals(0.25, state.yawRate, 0.0);
        assertEquals(state.vx * PhysicsEngine.fixedStepSeconds(), state.x, 1.0e-12);
        assertEquals(state.vz * PhysicsEngine.fixedStepSeconds(), state.z, 1.0e-12);
    }

    @Test
    public void wheelSpinAndRotationArePersistedAcrossPhysicsSteps() {
        VehicleState state = new VehicleState();
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].inContact = false;
        input[0].wheelAngularVelocityRadps = 3.0;
        input[0].wheelAngularPositionRad = 1.0;
        config[0].driveTorqueNm = 12.0;
        config[0].wheelInertiaKgM2 = 2.0;

        PhysicsEngine engine = new PhysicsEngine();
        engine.stepWithWheels(state, config, input);

        double expectedSpeed = 3.0 + 6.0 * PhysicsEngine.fixedStepSeconds();
        double expectedPosition = 1.0
                + (3.0 + expectedSpeed) * 0.5 * PhysicsEngine.fixedStepSeconds();
        assertEquals(expectedSpeed, input[0].wheelAngularVelocityRadps, 1.0e-12);
        assertEquals(expectedPosition, input[0].wheelAngularPositionRad, 1.0e-12);

        engine.stepWithWheels(state, config, input);
        assertTrue("wheel angle must accumulate over successive ticks",
                input[0].wheelAngularPositionRad > expectedPosition);
    }

    @Test
    public void wheelStateIsNotCommittedWhenChassisStepFails() {
        VehicleState state = new VehicleState();
        state.vx = Double.MAX_VALUE;
        state.vz = Double.MAX_VALUE;
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].inContact = false;
        input[0].wheelAngularVelocityRadps = 7.0;
        input[0].wheelAngularPositionRad = 2.0;
        config[0].driveTorqueNm = 100.0;

        try {
            new PhysicsEngine().stepWithWheels(state, config, input);
            fail("Expected chassis integration overflow");
        } catch (IllegalArgumentException expected) {
            assertEquals(7.0, input[0].wheelAngularVelocityRadps, 0.0);
            assertEquals(2.0, input[0].wheelAngularPositionRad, 0.0);
        }
    }

    @Test
    public void unrepresentableAccumulatedWheelAngleRejectsWholeStep() {
        VehicleState state = new VehicleState();
        FourWheelSolver.WheelConfig[] config = configs();
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].inContact = false;
        input[0].wheelAngularPositionRad = Double.MAX_VALUE;
        input[0].wheelAngularVelocityRadps = 10.0;
        config[0].driveTorqueNm = 100.0;

        try {
            new PhysicsEngine().stepWithWheels(state, config, input);
            fail("Expected accumulated wheel angle overflow");
        } catch (IllegalArgumentException expected) {
            assertEquals(0.0, state.x, 0.0);
            assertEquals(10.0, input[0].wheelAngularVelocityRadps, 0.0);
            assertEquals(Double.MAX_VALUE, input[0].wheelAngularPositionRad, 0.0);
        }
    }

    @Test
    public void invalidStateIsSanitizedBeforeWheelForceIntegration() {
        VehicleState state = new VehicleState();
        state.vx = Double.NaN;
        state.vz = Double.POSITIVE_INFINITY;
        state.yaw = Double.NaN;
        state.yawRate = Double.NEGATIVE_INFINITY;
        FourWheelSolver.WheelInput[] input = contacts();
        input[0].slipRatio = Double.NaN;
        input[1].slipAngleRad = Double.POSITIVE_INFINITY;

        new PhysicsEngine().stepWithWheels(state, configs(), input);

        assertTrue(Double.isFinite(state.vx));
        assertTrue(Double.isFinite(state.vz));
        assertTrue(Double.isFinite(state.x));
        assertTrue(Double.isFinite(state.z));
        assertTrue(Double.isFinite(state.yaw));
        assertTrue(Double.isFinite(state.yawRate));
    }
}
