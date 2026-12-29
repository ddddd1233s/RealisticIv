package dev.realisticiv.integration;

import java.util.Collections;
import java.util.Map;
import java.util.WeakHashMap;

import dev.realisticiv.physics.FourWheelSolver;
import dev.realisticiv.physics.ChassisAccelerationEstimator;
import dev.realisticiv.physics.FourWheelVehicleProfile;
import dev.realisticiv.physics.PhysicsEngine;
import dev.realisticiv.physics.PowertrainTorqueDistributor;
import dev.realisticiv.physics.VehicleState;
import dev.realisticiv.physics.VerticalChassisDynamics;
import dev.realisticiv.physics.ChassisAttitudeModel;
import dev.realisticiv.physics.WheelLoadTransfer;

/**
 * Per-vehicle shadow execution of the four-wheel solver at the live MTS update
 * boundary. Inputs must be supplied as complete, calibrated SI samples for the
 * exact world tick. Results are diagnostic only and never mutate the MTS entity.
 */
public final class MtsFourWheelSolverRuntime {
    public static final class Result {
        public final long tick;
        public final VehicleState predictedState;
        public final FourWheelSolver.AxleResult axle;
        public final double[] wheelAngularVelocityRadps;
        public final double[] wheelAngularPositionRad;
        public final VerticalChassisDynamics.State vertical;
        public final ChassisAttitudeModel.State attitude;
        public final ChassisAccelerationEstimator.State acceleration;
        public final boolean groundReplacementReady;

        private Result(long tick, VehicleState state, FourWheelSolver.AxleResult axle,
                       FourWheelSolver.WheelInput[] inputs,
                       VerticalChassisDynamics.State vertical,
                       ChassisAttitudeModel.State attitude,
                       ChassisAccelerationEstimator.State acceleration,
                       boolean groundReplacementReady) {
            this.tick = tick;
            this.predictedState = copyState(state);
            this.axle = copyAxle(axle);
            this.vertical = vertical;
            this.attitude = attitude;
            this.acceleration = acceleration;
            this.groundReplacementReady = groundReplacementReady;
            this.wheelAngularVelocityRadps = new double[4];
            this.wheelAngularPositionRad = new double[4];
            for (int i = 0; i < 4; i++) {
                this.wheelAngularVelocityRadps[i] = inputs[i].wheelAngularVelocityRadps;
                this.wheelAngularPositionRad[i] = inputs[i].wheelAngularPositionRad;
            }
        }

        private Result copy() {
            FourWheelSolver.WheelInput[] inputs = new FourWheelSolver.WheelInput[4];
            for (int i = 0; i < 4; i++) {
                inputs[i] = new FourWheelSolver.WheelInput();
                inputs[i].wheelAngularVelocityRadps = wheelAngularVelocityRadps[i];
                inputs[i].wheelAngularPositionRad = wheelAngularPositionRad[i];
            }
            return new Result(tick, predictedState, axle, inputs, vertical, attitude,
                    acceleration, groundReplacementReady);
        }
    }

    private static final class Sample {
        final long tick;
        final VehicleState state;
        final FourWheelSolver.WheelConfig[] configs;
        final FourWheelSolver.WheelInput[] inputs;
        final ChassisAttitudeModel.Config attitudeConfig;
        final boolean loadTransferCalibrated;
        final double cgX, cgY, cgHeight;
        final boolean groundReplacementReady;

        Sample(long tick, VehicleState state, FourWheelSolver.WheelConfig[] configs,
               FourWheelSolver.WheelInput[] inputs,
               ChassisAttitudeModel.Config attitudeConfig,
               boolean loadTransferCalibrated, double cgX, double cgY, double cgHeight,
               boolean groundReplacementReady) {
            this.tick = tick;
            this.state = state;
            this.configs = configs;
            this.inputs = inputs;
            this.attitudeConfig = attitudeConfig.copy();
            this.loadTransferCalibrated = loadTransferCalibrated;
            this.cgX = cgX; this.cgY = cgY; this.cgHeight = cgHeight;
            this.groundReplacementReady = groundReplacementReady;
        }
    }

    private static final class Entry {
        Sample sample;
        Result result;
        VerticalChassisDynamics vertical = new VerticalChassisDynamics();
        ChassisAttitudeModel attitude = new ChassisAttitudeModel();
        ChassisAccelerationEstimator acceleration = new ChassisAccelerationEstimator();
    }

    private static final Map<Object, Entry> VEHICLES =
            Collections.synchronizedMap(new WeakHashMap<Object, Entry>());

    private MtsFourWheelSolverRuntime() { }

    /**
     * Publishes a complete SI sample for one exact MTS world tick.
     * Arrays and mutable DTOs are copied before the sample becomes visible.
     */
    public static void submitSample(Object vehicle, long tick, VehicleState state,
                                    FourWheelSolver.WheelConfig[] configs,
                                    FourWheelSolver.WheelInput[] inputs) {
        submitSample(vehicle, tick, state, configs, inputs, null);
    }

    /**
     * Publishes a validated four-corner contact sample. Travel is checked against
     * the matching wheel calibration before any runtime state is replaced.
     */
    public static void submitSample(Object vehicle, long tick, VehicleState state,
                                    FourWheelSolver.WheelConfig[] configs,
                                    dev.realisticiv.physics.FourWheelContactSample contactSample,
                                    FourWheelVehicleProfile profile) {
        if (contactSample == null) throw new IllegalArgumentException("A four-wheel contact sample is required");
        FourWheelSolver.WheelInput[] inputs = contactSample.toSolverInputs(configs);
        submitSample(vehicle, tick, state, configs, inputs, profile);
    }

    /** Applies an optional immutable vehicle profile to detached sample copies. */
    public static void submitSample(Object vehicle, long tick, VehicleState state,
                                    FourWheelSolver.WheelConfig[] configs,
                                    FourWheelSolver.WheelInput[] inputs,
                                    FourWheelVehicleProfile profile) {
        if (vehicle == null || state == null || configs == null || inputs == null
                || configs.length != 4 || inputs.length != 4) {
            throw new IllegalArgumentException("Vehicle, state and exactly four wheel DTOs are required");
        }
        VehicleState stateCopy = copyState(state);
        FourWheelSolver.WheelConfig[] configCopies = copyConfigs(configs);
        FourWheelSolver.WheelInput[] inputCopies = copyInputs(inputs);
        if (profile != null) profile.applyTo(stateCopy, configCopies);
        synchronized (VEHICLES) {
            Entry entry = VEHICLES.get(vehicle);
            if (entry == null) {
                entry = new Entry();
                VEHICLES.put(vehicle, entry);
            }
            ChassisAttitudeModel.Config attitudeConfig = profile == null
                    ? new ChassisAttitudeModel.Config() : profile.copyAttitudeConfig();
            entry.sample = new Sample(tick, stateCopy, configCopies, inputCopies, attitudeConfig,
                    profile != null && profile.hasLoadTransferCalibration(),
                    profile == null ? 0.0 : profile.getCgXMetres(),
                    profile == null ? 0.0 : profile.getCgYMetres(),
                    profile == null ? 0.0 : profile.getCgHeightMetres(),
                    isGroundReplacementReady(stateCopy, configCopies, inputCopies, profile));
            entry.result = null;
        }
    }

    /**
     * Executes at most once for the supplied tick. A stale or absent sample
     * clears the prior result. A failed physics transaction publishes nothing.
     */
    public static boolean step(Object vehicle, long tick,
                               PowertrainTorqueDistributor.Result powertrain) {
        if (vehicle == null) return false;
        synchronized (VEHICLES) {
            Entry entry = VEHICLES.get(vehicle);
            if (entry != null && entry.result != null && entry.result.tick == tick) return true;
            if (entry == null || entry.sample == null || entry.sample.tick != tick) {
                if (entry != null) {
                    entry.sample = null;
                    entry.result = null;
                }
                return false;
            }

            Sample sample = entry.sample;
            VehicleState workingState = copyState(sample.state);
            FourWheelSolver.WheelConfig[] workingConfigs = copyConfigs(sample.configs);
            FourWheelSolver.WheelInput[] workingInputs = copyInputs(sample.inputs);
            try {
                if (powertrain != null) powertrain.applyTo(workingConfigs);
                ChassisAccelerationEstimator nextAcceleration = entry.acceleration.copy();
                ChassisAccelerationEstimator.State accelerationState = null;
                WheelLoadTransfer.Input loadTransfer = null;
                if (sample.loadTransferCalibrated) {
                    accelerationState = nextAcceleration.update(tick, sample.state.vx,
                            sample.state.vz, sample.state.yaw, PhysicsEngine.fixedStepSeconds());
                    loadTransfer = new WheelLoadTransfer.Input(sample.cgX, sample.cgY,
                            sample.cgHeight, accelerationState.longitudinalMps2,
                            accelerationState.lateralMps2);
                }
                PhysicsEngine engine = new PhysicsEngine();
                FourWheelSolver.AxleResult axle = engine.stepWithWheelsAndReturn(
                        workingState, workingConfigs, workingInputs, loadTransfer);
                VerticalChassisDynamics nextVertical = entry.vertical.copy();
                ChassisAttitudeModel nextAttitude = entry.attitude.copy();
                VerticalChassisDynamics.State verticalState = nextVertical.step(tick,
                        workingState.massKg, axle, PhysicsEngine.fixedStepSeconds());
                ChassisAttitudeModel.State attitudeState = nextAttitude.step(axle,
                        sample.attitudeConfig, PhysicsEngine.fixedStepSeconds());
                Result result = new Result(tick, workingState, axle, workingInputs,
                        verticalState, attitudeState, accelerationState,
                        sample.groundReplacementReady);
                entry.vertical = nextVertical;
                entry.attitude = nextAttitude;
                if (sample.loadTransferCalibrated) entry.acceleration = nextAcceleration;
                entry.result = result;
                entry.sample = null;
                return true;
            } catch (RuntimeException invalidSample) {
                entry.result = null;
                entry.sample = null;
                return false;
            }
        }
    }

    /** Returns an independent result snapshot, or null if no valid step ran. */
    public static Result getLatest(Object vehicle) {
        synchronized (VEHICLES) {
            Entry entry = vehicle == null ? null : VEHICLES.get(vehicle);
            return entry == null || entry.result == null ? null : entry.result.copy();
        }
    }

    /** Removes pending input and output while leaving unrelated vehicle state alone. */
    public static void clear(Object vehicle) {
        synchronized (VEHICLES) {
            if (vehicle != null) VEHICLES.remove(vehicle);
        }
    }

    private static boolean isGroundReplacementReady(VehicleState state, FourWheelSolver.WheelConfig[] configs, FourWheelSolver.WheelInput[] inputs, FourWheelVehicleProfile profile) {
        if (profile == null || state == null || configs == null || inputs == null || configs.length != 4 || inputs.length != 4 || !finitePositive(state.massKg) || !finitePositive(state.yawInertia) || !Double.isFinite(state.throttle) || !Double.isFinite(state.brake) || !Double.isFinite(state.steering)) return false;
        int contacts = 0;
        for (int i = 0; i < 4; i++) {
            FourWheelSolver.WheelConfig c = configs[i]; FourWheelSolver.WheelInput in = inputs[i];
            if (c == null || in == null || !finitePositive(c.wheelRadiusM) || !finitePositive(c.wheelInertiaKgM2) || !finitePositive(c.longitudinalStiffnessN) || !finitePositive(c.corneringStiffnessN) || !finitePositive(in.surfaceGrip) || !in.hasCalibratedSurfaceGrip
                    || !in.hasMeasuredSlipState || !in.hasMeasuredSuspensionState
                    || !in.hasIndependentWheelSpinState || !Double.isFinite(in.slipRatio) || !Double.isFinite(in.slipAngleRad) || !Double.isFinite(in.compressionM) || !Double.isFinite(in.compressionVelocityMps) || !Double.isFinite(in.wheelAngularVelocityRadps) || !Double.isFinite(in.wheelAngularPositionRad)) return false;
            if (in.inContact) contacts++;
        }
        return contacts >= 2;
    }
    private static boolean finitePositive(double value) { return Double.isFinite(value) && value > 0.0; }

    private static VehicleState copyState(VehicleState source) {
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

    private static FourWheelSolver.WheelConfig[] copyConfigs(FourWheelSolver.WheelConfig[] source) {
        if (source == null || source.length != 4) {
            throw new IllegalArgumentException("Exactly four wheel configs are required");
        }
        FourWheelSolver.WheelConfig[] copy = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) {
            FourWheelSolver.WheelConfig from = source[i];
            if (from == null) throw new IllegalArgumentException("Wheel configs cannot contain null");
            FourWheelSolver.WheelConfig to = new FourWheelSolver.WheelConfig();
            to.springRateNpm = from.springRateNpm; to.damperRateNspm = from.damperRateNspm;
            to.maxCompressionM = from.maxCompressionM; to.maxDroopM = from.maxDroopM;
            to.longitudinalStiffnessN = from.longitudinalStiffnessN;
            to.corneringStiffnessN = from.corneringStiffnessN;
            to.wheelRadiusM = from.wheelRadiusM; to.wheelInertiaKgM2 = from.wheelInertiaKgM2;
            to.xM = from.xM; to.yM = from.yM; to.steerAngleRad = from.steerAngleRad;
            to.driveTorqueNm = from.driveTorqueNm; to.brakeTorqueNm = from.brakeTorqueNm;
            copy[i] = to;
        }
        return copy;
    }

    private static FourWheelSolver.WheelInput[] copyInputs(FourWheelSolver.WheelInput[] source) {
        if (source == null || source.length != 4) {
            throw new IllegalArgumentException("Exactly four wheel inputs are required");
        }
        FourWheelSolver.WheelInput[] copy = new FourWheelSolver.WheelInput[4];
        for (int i = 0; i < 4; i++) {
            FourWheelSolver.WheelInput from = source[i];
            if (from == null) throw new IllegalArgumentException("Wheel inputs cannot contain null");
            FourWheelSolver.WheelInput to = new FourWheelSolver.WheelInput();
            to.compressionM = from.compressionM;
            to.compressionVelocityMps = from.compressionVelocityMps;
            to.slipRatio = from.slipRatio;
            to.wheelAngularVelocityRadps = from.wheelAngularVelocityRadps;
            to.wheelAngularPositionRad = from.wheelAngularPositionRad;
            to.slipAngleRad = from.slipAngleRad;
            to.surfaceGrip = from.surfaceGrip;
            to.inContact = from.inContact;
            to.hasMeasuredSuspensionState = from.hasMeasuredSuspensionState;
            to.hasMeasuredSlipState = from.hasMeasuredSlipState;
            to.hasCalibratedSurfaceGrip = from.hasCalibratedSurfaceGrip;
            to.hasIndependentWheelSpinState = from.hasIndependentWheelSpinState;
            copy[i] = to;
        }
        return copy;
    }

    private static FourWheelSolver.AxleResult copyAxle(FourWheelSolver.AxleResult source) {
        FourWheelSolver.AxleResult copy = new FourWheelSolver.AxleResult();
        copy.forceXNewtons = source.forceXNewtons;
        copy.forceYNewtons = source.forceYNewtons;
        copy.yawMomentNm = source.yawMomentNm;
        copy.totalNormalLoadN = source.totalNormalLoadN;
        copy.rollMomentNm = source.rollMomentNm;
        copy.pitchMomentNm = source.pitchMomentNm;
        for (int i = 0; i < 4; i++) {
            FourWheelSolver.WheelResult from = source.wheels[i];
            FourWheelSolver.WheelResult to = copy.wheels[i];
            to.normalLoadN = from.normalLoadN;
            to.longitudinalForceN = from.longitudinalForceN;
            to.lateralForceN = from.lateralForceN;
            to.suspensionForceN = from.suspensionForceN;
            to.wheelAngularAccelerationRadps2 = from.wheelAngularAccelerationRadps2;
            to.wheelAngularVelocityRadps = from.wheelAngularVelocityRadps;
            to.wheelAngularDisplacementRad = from.wheelAngularDisplacementRad;
        }
        return copy;
    }
}
