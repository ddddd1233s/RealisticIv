package dev.realisticiv.physics;
/**
 * Deterministic single-body baseline in SI units. This is a foundation for an
 * MTS adapter, not yet a full per-wheel suspension/contact solver.
 */
public final class PhysicsEngine {
    private static final double DT = 1.0 / 60.0;
    private static final double AIR_DENSITY = 1.225;

    public void step(VehicleState s) {
        s.clampInputs();
        double sin = Math.sin(s.yaw), cos = Math.cos(s.yaw);
        double forward = s.vx * sin + s.vz * cos;
        double lateral = s.vx * cos - s.vz * sin;

        double drive = s.engineTorqueNm * s.gearRatio * s.finalDrive
                / s.wheelRadius * s.throttle;
        double brake = s.brake * s.maxBrakeForceN;
        double rolling = s.rollingResistance * s.massKg * 9.80665;
        double aero = 0.5 * AIR_DENSITY * s.dragCoefficient * s.frontalArea
                * forward * Math.abs(forward);
        double maxGrip = s.surface.grip * s.massKg * 9.80665;
        double longitudinal = VehicleState.clamp(drive
                - Math.signum(forward) * (brake + rolling) - aero, -maxGrip, maxGrip);

        double steer = s.steering * s.maxSteerRadians;
        double desiredYawRate = Math.abs(forward) < 0.05 ? 0
                : Math.signum(forward) * Math.abs(forward) / s.wheelBase * Math.tan(steer);
        double yawAccel = VehicleState.clamp((desiredYawRate - s.yawRate) * 4.0,
                -maxGrip * s.wheelBase / (2 * s.yawInertia),
                 maxGrip * s.wheelBase / (2 * s.yawInertia));
        double lateralAccel = VehicleState.clamp(-lateral * 5.0,
                -maxGrip / s.massKg, maxGrip / s.massKg);

        s.vx += (longitudinal * sin + lateralAccel * cos) / s.massKg * DT;
        s.vz += (longitudinal * cos - lateralAccel * sin) / s.massKg * DT;
        s.x += s.vx * DT;
        s.z += s.vz * DT;
        s.yawRate += yawAccel * DT;
        s.yaw += s.yawRate * DT;
    }


    /**
     * Advances the planar chassis using forces from four independently solved
     * tire contact patches. The caller must refresh wheel contact/slip inputs
     * from the game world every tick. Suspension normal loads are solved by
     * FourWheelSolver; vertical chassis motion remains the responsibility of
     * the game adapter.
     */
    public void stepWithWheels(VehicleState s, FourWheelSolver.WheelConfig[] wheels,
                               FourWheelSolver.WheelInput[] contacts) {
        s.clampInputs();
        FourWheelSolver.AxleResult tireForces =
                FourWheelSolver.solve(wheels, contacts, s.massKg, DT);

        double sin = Math.sin(s.yaw);
        double cos = Math.cos(s.yaw);
        double forwardSpeed = s.vx * sin + s.vz * cos;
        double lateralSpeed = s.vx * cos - s.vz * sin;

        // Apply the tire forces in chassis coordinates, then rotate into world space.
        double lateralForce = tireForces.forceYNewtons;
        double longitudinalForce = tireForces.forceXNewtons;
        double lateralDamping = VehicleState.clamp(-lateralSpeed * s.massKg * 1.8,
                -tireForces.totalNormalLoadN * 0.15,
                 tireForces.totalNormalLoadN * 0.15);
        lateralForce += lateralDamping;

        double worldFx = longitudinalForce * sin + lateralForce * cos;
        double worldFz = longitudinalForce * cos - lateralForce * sin;
        s.vx += worldFx / s.massKg * DT;
        s.vz += worldFz / s.massKg * DT;
        s.x += s.vx * DT;
        s.z += s.vz * DT;

        double yawAcceleration = tireForces.yawMomentNm / s.yawInertia;
        s.yawRate += yawAcceleration * DT;
        s.yaw += s.yawRate * DT;
    }

    public static double fixedStepSeconds() { return DT; }

    public static void resolveNormalImpulse(VehicleState s, double nx, double nz,
                                             double restitution) {
        if (s == null) throw new IllegalArgumentException("Vehicle state is required");
        s.clampInputs();
        if (!Double.isFinite(nx) || !Double.isFinite(nz)) return;
        double len = Math.sqrt(nx * nx + nz * nz);
        if (!Double.isFinite(len) || len < 1.0e-9) return;
        nx /= len;
        nz /= len;
        double vn = s.vx * nx + s.vz * nz;
        if (!Double.isFinite(vn) || vn >= 0.0) return;
        double e = Double.isFinite(restitution)
                ? VehicleState.clamp(restitution, 0.0, 1.0) : 0.0;
        double impulse = -(1.0 + e) * vn * s.massKg;
        s.vx += impulse * nx / s.massKg;
        s.vz += impulse * nz / s.massKg;
    }
}
