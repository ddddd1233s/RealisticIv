package dev.realisticiv.physics;

import org.junit.Test;
import static org.junit.Assert.*;

public class CollisionImpulseTest {
    @Test
    public void validNormalReflectsClosingVelocityUsingRestitution() {
        VehicleState state = new VehicleState();
        state.vx = 3.0;
        state.vz = -4.0;

        PhysicsEngine.resolveNormalImpulse(state, 0.0, 2.0, 0.5);

        assertEquals(3.0, state.vx, 1.0e-12);
        assertEquals(2.0, state.vz, 1.0e-12);
    }

    @Test
    public void invalidNormalDoesNotContaminateVehicleState() {
        VehicleState state = new VehicleState();
        state.vx = 3.0;
        state.vz = -4.0;

        PhysicsEngine.resolveNormalImpulse(state, Double.NaN, 1.0, 0.5);
        PhysicsEngine.resolveNormalImpulse(state, 1.0, Double.POSITIVE_INFINITY, 0.5);

        assertEquals(3.0, state.vx, 0.0);
        assertEquals(-4.0, state.vz, 0.0);
        assertTrue(Double.isFinite(state.vx));
        assertTrue(Double.isFinite(state.vz));
    }

    @Test
    public void zeroLengthNormalDoesNotApplyImpulse() {
        VehicleState state = new VehicleState();
        state.vx = -2.0;
        state.vz = 1.0;

        PhysicsEngine.resolveNormalImpulse(state, 0.0, 0.0, 1.0);

        assertEquals(-2.0, state.vx, 0.0);
        assertEquals(1.0, state.vz, 0.0);
    }

    @Test
    public void nonFiniteRestitutionUsesInelasticFallback() {
        VehicleState state = new VehicleState();
        state.vz = -5.0;

        PhysicsEngine.resolveNormalImpulse(state, 0.0, 1.0, Double.NaN);

        assertEquals(0.0, state.vz, 1.0e-12);
    }


    @Test
    public void veryLargeFiniteNormalIsNormalizedWithoutOverflow() {
        VehicleState state = new VehicleState();
        state.vx = -3.0;
        state.vz = -4.0;
        PhysicsEngine.resolveNormalImpulse(state,
                Double.MAX_VALUE, Double.MAX_VALUE, 0.0);
        assertEquals(0.5, state.vx, 1.0e-12);
        assertEquals(-0.5, state.vz, 1.0e-12);
    }

    @Test
    public void unrepresentableImpulseResponseLeavesVelocityUnchanged() {
        VehicleState state = new VehicleState();
        state.vx = -Double.MAX_VALUE;
        state.vz = 0.0;
        PhysicsEngine.resolveNormalImpulse(state, 1.0, 0.0, 1.0);
        assertEquals(-Double.MAX_VALUE, state.vx, 0.0);
        assertEquals(0.0, state.vz, 0.0);
        assertTrue(Double.isFinite(state.vx));
        assertTrue(Double.isFinite(state.vz));
    }

    @Test
    public void largeFiniteVelocityWithObliqueNormalRejectsOverflowAtomically() {
        VehicleState state = new VehicleState();
        state.vx = -Double.MAX_VALUE;
        state.vz = -Double.MAX_VALUE;
        PhysicsEngine.resolveNormalImpulse(state, 1.0, 1.0, 1.0);
        assertEquals(-Double.MAX_VALUE, state.vx, 0.0);
        assertEquals(-Double.MAX_VALUE, state.vz, 0.0);
    }

    @Test
    public void corruptedVehicleStateIsSanitizedBeforeImpulseResolution() {
        VehicleState state = new VehicleState();
        state.vx = Double.NaN;
        state.vz = Double.NEGATIVE_INFINITY;
        state.massKg = Double.NaN;

        PhysicsEngine.resolveNormalImpulse(state, 0.0, 1.0, 0.5);

        assertTrue(Double.isFinite(state.vx));
        assertTrue(Double.isFinite(state.vz));
        assertTrue(Double.isFinite(state.massKg));
        assertEquals(0.0, state.vx, 0.0);
        assertEquals(0.0, state.vz, 0.0);
    }
}
