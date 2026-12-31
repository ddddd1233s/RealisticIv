package dev.realisticiv.physics;

/**
 * Explicit, immutable SI calibration for one four-wheel vehicle model.
 *
 * Values are never inferred from MTS animation/friction fields. Register a
 * profile only when its dimensions and tire/suspension measurements are known.
 * Corner order is FL, FR, RL, RR; x is forward and y is left.
 */
public final class FourWheelVehicleProfile {
    private final double sprungMassKg;
    private final double yawInertiaKgM2;
    private final FourWheelSolver.WheelConfig[] wheels;
    private final ChassisAttitudeModel.Config attitude;
    private final boolean loadTransferCalibrated;
    private final double cgX, cgY, cgHeight;

    public FourWheelVehicleProfile(double sprungMassKg, double yawInertiaKgM2,
                                   FourWheelSolver.WheelConfig[] wheelConfigs) {
        this(sprungMassKg, yawInertiaKgM2, wheelConfigs, new ChassisAttitudeModel.Config());
    }

    /** Creates a profile with roll/pitch calibration; CG load transfer remains disabled. */
    public FourWheelVehicleProfile(double sprungMassKg, double yawInertiaKgM2,
                                   FourWheelSolver.WheelConfig[] wheelConfigs,
                                   ChassisAttitudeModel.Config attitudeConfig) {
        this(sprungMassKg, yawInertiaKgM2, wheelConfigs, attitudeConfig,
                Double.NaN, Double.NaN, Double.NaN);
    }

    /** Enables dynamic axle/side load transfer using measured SI CG coordinates. */
    public FourWheelVehicleProfile(double sprungMassKg, double yawInertiaKgM2,
                                   FourWheelSolver.WheelConfig[] wheelConfigs,
                                   ChassisAttitudeModel.Config attitudeConfig,
                                   double cgXMetres, double cgYMetres, double cgHeightMetres) {
        boolean cgProvided = Double.isFinite(cgXMetres) && Double.isFinite(cgYMetres)
                && finitePositive(cgHeightMetres);
        boolean cgOmitted = Double.isNaN(cgXMetres) && Double.isNaN(cgYMetres)
                && Double.isNaN(cgHeightMetres);
        if (!finitePositive(sprungMassKg) || !finitePositive(yawInertiaKgM2)
                || wheelConfigs == null || wheelConfigs.length != 4 || attitudeConfig == null
                || (!cgProvided && !cgOmitted)) {
            throw new IllegalArgumentException("Profile requires positive SI mass/inertia and four wheel configs");
        }
        this.sprungMassKg = sprungMassKg;
        this.yawInertiaKgM2 = yawInertiaKgM2;
        attitudeConfig.validate();
        this.attitude = attitudeConfig.copy();
        this.loadTransferCalibrated = cgProvided;
        this.cgX = cgProvided ? cgXMetres : 0.0;
        this.cgY = cgProvided ? cgYMetres : 0.0;
        this.cgHeight = cgProvided ? cgHeightMetres : 0.0;
        this.wheels = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) this.wheels[i] = validatedCopy(wheelConfigs[i]);
    }

    public double getSprungMassKg() { return sprungMassKg; }
    public double getYawInertiaKgM2() { return yawInertiaKgM2; }
    /** Returns a detached, validated sprung-body roll/pitch calibration. */
    public ChassisAttitudeModel.Config copyAttitudeConfig() { return attitude.copy(); }
    public boolean hasLoadTransferCalibration() { return loadTransferCalibrated; }
    public double getCgXMetres() { return cgX; }
    public double getCgYMetres() { return cgY; }
    public double getCgHeightMetres() { return cgHeight; }

    /** Returns detached wheel calibration DTOs in FL, FR, RL, RR order. */
    public FourWheelSolver.WheelConfig[] copyWheelConfigs() {
        FourWheelSolver.WheelConfig[] copy = new FourWheelSolver.WheelConfig[4];
        for (int i = 0; i < 4; i++) copy[i] = copy(wheels[i]);
        return copy;
    }

    /**
     * Applies only calibrated chassis mass/inertia and wheel physical constants.
     * Dynamic steering and drivetrain/brake torques remain owned by live adapters.
     */
    public void applyTo(VehicleState state, FourWheelSolver.WheelConfig[] target) {
        if (state == null) throw new IllegalArgumentException("Vehicle state is required");
        validateTargets(target);
        state.massKg = sprungMassKg;
        state.yawInertia = yawInertiaKgM2;
        copyWheelCalibration(target);
    }

    /** Applies wheel constants without touching chassis state or live dynamic inputs. */
    public void applyWheelCalibrationTo(FourWheelSolver.WheelConfig[] target) {
        validateTargets(target);
        copyWheelCalibration(target);
    }

    private static void validateTargets(FourWheelSolver.WheelConfig[] target) {
        if (target == null || target.length != 4) {
            throw new IllegalArgumentException("Exactly four target wheel configs are required");
        }
        for (int i = 0; i < 4; i++) {
            if (target[i] == null) throw new IllegalArgumentException("Target wheel config cannot be null");
        }
    }

    private void copyWheelCalibration(FourWheelSolver.WheelConfig[] target) {
        for (int i = 0; i < 4; i++) {
            FourWheelSolver.WheelConfig from = wheels[i];
            FourWheelSolver.WheelConfig to = target[i];
            to.springRateNpm = from.springRateNpm;
            to.damperRateNspm = from.damperRateNspm;
            to.reboundDamperRateNspm = from.reboundDamperRateNspm;
            to.springProgressionNpm2 = from.springProgressionNpm2;
            to.staticRideCompressionM = from.staticRideCompressionM;
            to.antiRollBarRateNpm = from.antiRollBarRateNpm;
            to.bumpStopStartM = from.bumpStopStartM;
            to.bumpStopRateNpm = from.bumpStopRateNpm;
            to.bumpStopProgressionNpm2 = from.bumpStopProgressionNpm2;
            to.maxCompressionM = from.maxCompressionM;
            to.maxDroopM = from.maxDroopM;
            to.longitudinalStiffnessN = from.longitudinalStiffnessN;
            to.corneringStiffnessN = from.corneringStiffnessN;
            to.tireReferenceLoadN = from.tireReferenceLoadN;
            to.tireLoadSensitivityExponent = from.tireLoadSensitivityExponent;
            to.wheelRadiusM = from.wheelRadiusM;
            to.wheelInertiaKgM2 = from.wheelInertiaKgM2;
            to.xM = from.xM;
            to.yM = from.yM;
        }
    }

    private static FourWheelSolver.WheelConfig validatedCopy(FourWheelSolver.WheelConfig source) {
        if (source == null || !finiteNonNegative(source.springRateNpm)
                || !finiteNonNegative(source.damperRateNspm)
                || !finiteNonNegative(source.reboundDamperRateNspm)
                || !finiteNonNegative(source.springProgressionNpm2)
                || !finiteNonNegative(source.antiRollBarRateNpm)
                || !finiteNonNegative(source.staticRideCompressionM)
                || source.staticRideCompressionM > source.maxCompressionM
                || !finiteNonNegative(source.bumpStopStartM)
                || !finiteNonNegative(source.bumpStopRateNpm)
                || !finiteNonNegative(source.bumpStopProgressionNpm2)
                || !finitePositive(source.maxCompressionM)
                || !finiteNonNegative(source.maxDroopM)
                || !finiteNonNegative(source.longitudinalStiffnessN)
                || !finiteNonNegative(source.corneringStiffnessN)
                || !finitePositive(source.tireReferenceLoadN)
                || !finiteNonNegative(source.tireLoadSensitivityExponent)
                || source.tireLoadSensitivityExponent > 0.5
                || !finitePositive(source.wheelRadiusM)
                || source.wheelRadiusM > 2.0
                || !finitePositive(source.wheelInertiaKgM2)
                || !Double.isFinite(source.xM) || !Double.isFinite(source.yM)) {
            throw new IllegalArgumentException("Wheel profile contains invalid SI values");
        }
        FourWheelSolver.WheelConfig copy = copy(source);
        // Torque and steering are live inputs, not persistent calibration.
        copy.steerAngleRad = 0.0;
        copy.driveTorqueNm = 0.0;
        copy.brakeTorqueNm = 0.0;
        return copy;
    }

    private static FourWheelSolver.WheelConfig copy(FourWheelSolver.WheelConfig source) {
        FourWheelSolver.WheelConfig copy = new FourWheelSolver.WheelConfig();
        copy.springRateNpm = source.springRateNpm;
        copy.damperRateNspm = source.damperRateNspm;
        copy.reboundDamperRateNspm = source.reboundDamperRateNspm;
        copy.springProgressionNpm2 = source.springProgressionNpm2;
        copy.staticRideCompressionM = source.staticRideCompressionM;
        copy.antiRollBarRateNpm = source.antiRollBarRateNpm;
        copy.bumpStopStartM = source.bumpStopStartM;
        copy.bumpStopRateNpm = source.bumpStopRateNpm;
        copy.bumpStopProgressionNpm2 = source.bumpStopProgressionNpm2;
        copy.maxCompressionM = source.maxCompressionM;
        copy.maxDroopM = source.maxDroopM;
        copy.longitudinalStiffnessN = source.longitudinalStiffnessN;
        copy.corneringStiffnessN = source.corneringStiffnessN;
        copy.tireReferenceLoadN = source.tireReferenceLoadN;
        copy.tireLoadSensitivityExponent = source.tireLoadSensitivityExponent;
        copy.wheelRadiusM = source.wheelRadiusM;
        copy.wheelInertiaKgM2 = source.wheelInertiaKgM2;
        copy.xM = source.xM;
        copy.yM = source.yM;
        copy.steerAngleRad = source.steerAngleRad;
        copy.driveTorqueNm = source.driveTorqueNm;
        copy.brakeTorqueNm = source.brakeTorqueNm;
        return copy;
    }

    private static boolean finitePositive(double value) {
        return Double.isFinite(value) && value > 0.0;
    }

    private static boolean finiteNonNegative(double value) {
        return Double.isFinite(value) && value >= 0.0;
    }
}
