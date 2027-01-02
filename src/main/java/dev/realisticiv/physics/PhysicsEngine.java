package dev.realisticiv.physics;
/**
 * Deterministic single-body baseline in SI units. This is a foundation for an
 * MTS adapter, not yet a full per-wheel suspension/contact solver.
 */
public final class PhysicsEngine {
    private static final double DT = 1.0 / 60.0;
    private static final double AIR_DENSITY = 1.225;

    /**
     * Advances a sanitized working copy and publishes it only after the whole
     * step has produced finite state. A failed step leaves the caller's state
     * (including its unsanitized inputs) untouched.
     */
    public void step(VehicleState state) {
        requireState(state);
        VehicleState next = copyOf(state);
        next.clampInputs();

        double sin = checked(Math.sin(next.yaw), "yaw sine");
        double cos = checked(Math.cos(next.yaw), "yaw cosine");
        double forward = checked(next.vx * sin + next.vz * cos, "forward speed");
        double lateral = checked(next.vx * cos - next.vz * sin, "lateral speed");

        double drive = checked(next.engineTorqueNm * next.gearRatio, "geared engine torque");
        drive = checked(drive * next.finalDrive, "final drive torque");
        drive = checked(drive / next.wheelRadius, "drive force");
        drive = checked(drive * next.throttle, "throttle force");
        double brake = checked(next.brake * next.maxBrakeForceN, "brake force");
        double rolling = checked(next.rollingResistance * next.massKg, "rolling resistance");
        rolling = checked(rolling * 9.80665, "rolling resistance force");
        double aero = checked(0.5 * AIR_DENSITY * next.dragCoefficient,
                "aerodynamic coefficient");
        aero = checked(aero * next.frontalArea, "aerodynamic area");
        aero = checked(aero * forward, "aerodynamic speed");
        aero = checked(aero * Math.abs(forward), "aerodynamic force");
        double maxGrip = checked(next.surface.grip * next.massKg, "maximum grip");
        maxGrip = checked(maxGrip * 9.80665, "maximum grip force");
        double longitudinal = checked(drive
                - Math.signum(forward) * (brake + rolling) - aero, "longitudinal force");
        longitudinal = VehicleState.clamp(longitudinal, -maxGrip, maxGrip);

        double steer = checked(next.steering * next.maxSteerRadians, "steering angle");
        double desiredYawRate = Math.abs(forward) < 0.05 ? 0
                : checked(Math.signum(forward) * Math.abs(forward) / next.wheelBase
                * Math.tan(steer), "desired yaw rate");
        double yawLimit = checked(maxGrip * next.wheelBase, "yaw acceleration limit");
        yawLimit = checked(yawLimit / (2 * next.yawInertia), "yaw acceleration limit");
        double yawAccel = checked((desiredYawRate - next.yawRate) * 4.0,
                "yaw acceleration");
        yawAccel = VehicleState.clamp(yawAccel, -yawLimit, yawLimit);
        double lateralAccel = checked(-lateral * 5.0, "lateral acceleration");
        lateralAccel = VehicleState.clamp(lateralAccel, -maxGrip / next.massKg,
                maxGrip / next.massKg);

        double dvx = checked((longitudinal * sin + lateralAccel * cos)
                / next.massKg * DT, "world X velocity delta");
        double dvz = checked((longitudinal * cos - lateralAccel * sin)
                / next.massKg * DT, "world Z velocity delta");
        next.vx = checked(next.vx + dvx, "world X velocity");
        next.vz = checked(next.vz + dvz, "world Z velocity");
        next.x = checked(next.x + checked(next.vx * DT, "world X displacement"),
                "world X position");
        next.z = checked(next.z + checked(next.vz * DT, "world Z displacement"),
                "world Z position");
        next.yawRate = checked(next.yawRate + checked(yawAccel * DT,
                "yaw-rate delta"), "yaw rate");
        next.yaw = checked(next.yaw + checked(next.yawRate * DT, "yaw delta"), "yaw");
        commit(state, next);
    }

    /**
     * Advances the planar chassis using forces from four independently solved
     * tire contact patches. The caller must refresh wheel contact/slip inputs
     * from the game world every tick. Suspension normal loads are solved by
     * FourWheelSolver; vertical chassis motion remains the responsibility of
     * the game adapter.
     */
    public void stepWithWheels(VehicleState state, FourWheelSolver.WheelConfig[] wheels,
                               FourWheelSolver.WheelInput[] contacts) {
        stepWithWheelsAndReturn(state, wheels, contacts, null);
    }

    /**
     * Wheel solver transaction with optional calibrated CG load transfer.
     * Returns the exact axle result used to advance the chassis, avoiding a
     * second solve with potentially different loads or contact inputs.
     */
    public FourWheelSolver.AxleResult stepWithWheelsAndReturn(
            VehicleState state, FourWheelSolver.WheelConfig[] wheels,
            FourWheelSolver.WheelInput[] contacts, WheelLoadTransfer.Input loadTransfer) {
        requireState(state);
        VehicleState next = copyOf(state);
        next.clampInputs();
        FourWheelSolver.AxleResult tireForces =
                FourWheelSolver.solve(wheels, contacts, next.massKg, DT, loadTransfer);
        // Prepare persistent wheel state before committing either chassis or wheels.
        double[] nextWheelPositions = new double[4];
        for (int i = 0; i < 4; i++) {
            double currentPosition = contacts[i].wheelAngularPositionRad;
            if (!Double.isFinite(currentPosition)) {
                throw new IllegalArgumentException("Non-finite wheel angular position");
            }
            double wheelDisplacement = tireForces.wheels[i].wheelAngularDisplacementRad;
            nextWheelPositions[i] = checked(currentPosition + wheelDisplacement,
                    "wheel angular position");
            // Do not silently discard a non-zero physical rotation when the
            // accumulated angle is so large that double precision cannot represent it.
            if (wheelDisplacement != 0.0 && nextWheelPositions[i] == currentPosition) {
                throw new IllegalArgumentException("Wheel angular displacement is below representable precision");
            }
        }

        double sin = checked(Math.sin(next.yaw), "yaw sine");
        double cos = checked(Math.cos(next.yaw), "yaw cosine");
        double forwardSpeed = checked(next.vx * sin + next.vz * cos, "forward speed");
        double lateralSpeed = checked(next.vx * cos - next.vz * sin, "lateral speed");

        double lateralForce = checked(tireForces.forceYNewtons, "tire lateral force");
        double longitudinalForce = checked(tireForces.forceXNewtons, "tire longitudinal force");
        double resistance = checked(LongitudinalResistanceModel.opposingForceNewtons(
                forwardSpeed, next.massKg, next.dragCoefficient, next.frontalArea,
                next.rollingResistance), "longitudinal resistance");
        longitudinalForce = checked(longitudinalForce - resistance,
                "tire and resistance longitudinal force");
        double lateralDamping = checked(-lateralSpeed * next.massKg * 1.8,
                "lateral damping");
        double dampingLimit = checked(tireForces.totalNormalLoadN * 0.15,
                "lateral damping limit");
        lateralDamping = VehicleState.clamp(lateralDamping, -dampingLimit, dampingLimit);
        lateralForce = checked(lateralForce + lateralDamping, "combined lateral force");

        double worldFx = checked(longitudinalForce * sin + lateralForce * cos,
                "world X force");
        double worldFz = checked(longitudinalForce * cos - lateralForce * sin,
                "world Z force");
        double dvx = checked(worldFx / next.massKg * DT, "world X velocity delta");
        double dvz = checked(worldFz / next.massKg * DT, "world Z velocity delta");
        next.vx = checked(next.vx + dvx, "world X velocity");
        next.vz = checked(next.vz + dvz, "world Z velocity");
        next.x = checked(next.x + checked(next.vx * DT, "world X displacement"),
                "world X position");
        next.z = checked(next.z + checked(next.vz * DT, "world Z displacement"),
                "world Z position");

        double yawAcceleration = checked(tireForces.yawMomentNm / next.yawInertia,
                "yaw acceleration");
        next.yawRate = checked(next.yawRate + checked(yawAcceleration * DT,
                "yaw-rate delta"), "yaw rate");
        next.yaw = checked(next.yaw + checked(next.yawRate * DT, "yaw delta"), "yaw");
        // forwardSpeed is intentionally evaluated and checked above as part
        // of the same pre-step kinematics validation boundary.
        if (!Double.isFinite(forwardSpeed)) throw new IllegalArgumentException("Invalid forward speed");
        commit(state, next);
        // No operation below can fail: publish all four wheel states only after
        // the complete chassis step has passed validation and committed.
        for (int i = 0; i < 4; i++) {
            contacts[i].wheelAngularVelocityRadps =
                    tireForces.wheels[i].wheelAngularVelocityRadps;
            contacts[i].wheelAngularPositionRad = nextWheelPositions[i];
        }
        return tireForces;
    }

    private static void requireState(VehicleState state) {
        if (state == null) throw new IllegalArgumentException("Vehicle state is required");
    }

    private static double checked(double value, String quantity) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException("Non-finite " + quantity + " during physics step");
        }
        return value;
    }

    private static VehicleState copyOf(VehicleState source) {
        VehicleState copy = new VehicleState();
        copy.x = source.x; copy.z = source.z; copy.vx = source.vx; copy.vz = source.vz;
        copy.yaw = source.yaw; copy.yawRate = source.yawRate;
        copy.throttle = source.throttle; copy.brake = source.brake; copy.steering = source.steering;
        copy.massKg = source.massKg; copy.yawInertia = source.yawInertia;
        copy.engineTorqueNm = source.engineTorqueNm; copy.gearRatio = source.gearRatio;
        copy.finalDrive = source.finalDrive; copy.wheelRadius = source.wheelRadius;
        copy.dragCoefficient = source.dragCoefficient; copy.frontalArea = source.frontalArea;
        copy.rollingResistance = source.rollingResistance; copy.maxSteerRadians = source.maxSteerRadians;
        copy.wheelBase = source.wheelBase; copy.maxBrakeForceN = source.maxBrakeForceN;
        copy.surface = source.surface;
        return copy;
    }

    private static void commit(VehicleState target, VehicleState source) {
        target.x = source.x; target.z = source.z; target.vx = source.vx; target.vz = source.vz;
        target.yaw = source.yaw; target.yawRate = source.yawRate;
        target.throttle = source.throttle; target.brake = source.brake; target.steering = source.steering;
        target.massKg = source.massKg; target.yawInertia = source.yawInertia;
        target.engineTorqueNm = source.engineTorqueNm; target.gearRatio = source.gearRatio;
        target.finalDrive = source.finalDrive; target.wheelRadius = source.wheelRadius;
        target.dragCoefficient = source.dragCoefficient; target.frontalArea = source.frontalArea;
        target.rollingResistance = source.rollingResistance; target.maxSteerRadians = source.maxSteerRadians;
        target.wheelBase = source.wheelBase; target.maxBrakeForceN = source.maxBrakeForceN;
        target.surface = source.surface;
    }

    public static double fixedStepSeconds() { return DT; }

    public static void resolveNormalImpulse(VehicleState s, double nx, double nz,
                                             double restitution) {
        if (s == null) throw new IllegalArgumentException("Vehicle state is required");
        s.clampInputs();
        if (!Double.isFinite(nx) || !Double.isFinite(nz)) return;
        // Scale first so large finite normals can be normalized without
        // overflowing their squared magnitude.
        double normalScale = Math.max(Math.abs(nx), Math.abs(nz));
        if (normalScale == 0.0) return;
        double scaledX = nx / normalScale;
        double scaledZ = nz / normalScale;
        double scaledLength = Math.hypot(scaledX, scaledZ);
        if (!Double.isFinite(scaledLength) || scaledLength == 0.0) return;
        nx = scaledX / scaledLength;
        nz = scaledZ / scaledLength;

        double normalVelocity = s.vx * nx + s.vz * nz;
        if (!Double.isFinite(normalVelocity) || normalVelocity >= 0.0) return;
        double e = Double.isFinite(restitution)
                ? VehicleState.clamp(restitution, 0.0, 1.0) : 0.0;

        // Mass cancels from impulse / mass. Computing the velocity change
        // directly avoids an unnecessary impulse-magnitude overflow.
        double velocityChange = -(1.0 + e) * normalVelocity;
        double nextVx = s.vx + velocityChange * nx;
        double nextVz = s.vz + velocityChange * nz;
        // Treat an unrepresentable response as a rejected collision sample;
        // never partially write a corrupted velocity into the vehicle state.
        if (!Double.isFinite(velocityChange)
                || !Double.isFinite(nextVx) || !Double.isFinite(nextVz)) return;
        s.vx = nextVx;
        s.vz = nextVz;
    }
}
