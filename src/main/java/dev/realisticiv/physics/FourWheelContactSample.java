package dev.realisticiv.physics;

/**
 * Immutable, validated-by-conversion FL/FR/RL/RR contact measurements for the
 * four-wheel solver. All fields are SI values; surfaceGrip is an explicitly
 * calibrated tire/surface friction coefficient, not MTS slipperiness.
 */
public final class FourWheelContactSample {
    public static final int WHEEL_COUNT = 4;
    private static final double MAX_ABS_SLIP_RATIO = 10.0;
    private static final double MAX_ABS_COMPRESSION_VELOCITY_MPS = 100.0;
    private static final double MAX_ABS_WHEEL_SPEED_RADPS = 10000.0;
    private static final double MAX_SURFACE_GRIP = 5.0;
    private static final double MAX_ABS_SLIP_ANGLE_RAD = 1.40;

    public static final class WheelContact {
        public final double compressionM;
        public final double compressionVelocityMps;
        public final double slipRatio;
        public final double slipAngleRad;
        public final double surfaceGrip;
        public final double wheelAngularVelocityRadps;
        public final double wheelAngularPositionRad;
        public final boolean inContact;

        public WheelContact(double compressionM, double compressionVelocityMps,
                            double slipRatio, double slipAngleRad, double surfaceGrip,
                            double wheelAngularVelocityRadps,
                            double wheelAngularPositionRad, boolean inContact) {
            this.compressionM = compressionM;
            this.compressionVelocityMps = compressionVelocityMps;
            this.slipRatio = slipRatio;
            this.slipAngleRad = slipAngleRad;
            this.surfaceGrip = surfaceGrip;
            this.wheelAngularVelocityRadps = wheelAngularVelocityRadps;
            this.wheelAngularPositionRad = wheelAngularPositionRad;
            this.inContact = inContact;
            validateFinite(compressionM, "compressionM");
            validateFinite(compressionVelocityMps, "compressionVelocityMps");
            validateFinite(slipRatio, "slipRatio");
            validateFinite(slipAngleRad, "slipAngleRad");
            validateFinite(surfaceGrip, "surfaceGrip");
            validateFinite(wheelAngularVelocityRadps, "wheelAngularVelocityRadps");
            validateFinite(wheelAngularPositionRad, "wheelAngularPositionRad");
            if (Math.abs(compressionVelocityMps) > MAX_ABS_COMPRESSION_VELOCITY_MPS)
                throw new IllegalArgumentException("Suspension velocity is outside the supported SI range");
            if (Math.abs(slipRatio) > MAX_ABS_SLIP_RATIO)
                throw new IllegalArgumentException("Tire slip ratio is outside the supported range");
            if (Math.abs(slipAngleRad) > MAX_ABS_SLIP_ANGLE_RAD)
                throw new IllegalArgumentException("Tire slip angle is outside the supported range");
            if (surfaceGrip < 0.0 || surfaceGrip > MAX_SURFACE_GRIP)
                throw new IllegalArgumentException("Calibrated surface grip must be between 0 and 5");
            if (Math.abs(wheelAngularVelocityRadps) > MAX_ABS_WHEEL_SPEED_RADPS)
                throw new IllegalArgumentException("Wheel angular velocity is outside the supported range");
        }
    }

    private final WheelContact[] corners;

    public FourWheelContactSample(WheelContact[] corners) {
        if (corners == null || corners.length != WHEEL_COUNT)
            throw new IllegalArgumentException("Exactly four FL/FR/RL/RR contact measurements are required");
        this.corners = new WheelContact[WHEEL_COUNT];
        for (int i = 0; i < WHEEL_COUNT; i++) {
            if (corners[i] == null) throw new IllegalArgumentException("Contact corner " + i + " is missing");
            WheelContact c = corners[i];
            this.corners[i] = new WheelContact(c.compressionM, c.compressionVelocityMps,
                    c.slipRatio, c.slipAngleRad, c.surfaceGrip,
                    c.wheelAngularVelocityRadps, c.wheelAngularPositionRad, c.inContact);
        }
    }

    /** Returns a new sample with suspension channels supplied by the geometry tracker. */
    public FourWheelContactSample withSuspension(FourWheelSuspensionKinematics.Result suspension) {
        if (suspension == null) throw new IllegalArgumentException("Suspension result is required");
        WheelContact[] updated = new WheelContact[WHEEL_COUNT];
        for (int i = 0; i < WHEEL_COUNT; i++) {
            WheelContact c = corners[i];
            updated[i] = new WheelContact(suspension.getCompressionM(i),
                    suspension.getCompressionVelocityMps(i), c.slipRatio, c.slipAngleRad,
                    c.surfaceGrip, c.wheelAngularVelocityRadps,
                    c.wheelAngularPositionRad, c.inContact);
        }
        return new FourWheelContactSample(updated);
    }

    /** Converts only after validating each compression against its calibrated travel. */
    public FourWheelSolver.WheelInput[] toSolverInputs(FourWheelSolver.WheelConfig[] configs) {
        if (configs == null || configs.length != WHEEL_COUNT)
            throw new IllegalArgumentException("Exactly four wheel configs are required");
        FourWheelSolver.WheelInput[] inputs = new FourWheelSolver.WheelInput[WHEEL_COUNT];
        for (int i = 0; i < WHEEL_COUNT; i++) {
            FourWheelSolver.WheelConfig config = configs[i];
            if (config == null || !finite(config.maxCompressionM) || !finite(config.maxDroopM)
                    || config.maxCompressionM < 0.0 || config.maxDroopM < 0.0)
                throw new IllegalArgumentException("Wheel " + i + " has invalid calibrated suspension travel");
            WheelContact c = corners[i];
            if (c.compressionM > config.maxCompressionM + 1.0e-6
                    || c.compressionM < -config.maxDroopM - 1.0e-6)
                throw new IllegalArgumentException("Wheel " + i + " suspension measurement exceeds calibrated travel");
            WheelInputBuilder builder = new WheelInputBuilder(c);
            inputs[i] = builder.build();
        }
        return inputs;
    }

    private static final class WheelInputBuilder {
        private final WheelContact contact;
        WheelInputBuilder(WheelContact contact) { this.contact = contact; }
        FourWheelSolver.WheelInput build() {
            FourWheelSolver.WheelInput input = new FourWheelSolver.WheelInput();
            input.compressionM = contact.compressionM;
            input.compressionVelocityMps = contact.compressionVelocityMps;
            input.slipRatio = contact.slipRatio;
            input.slipAngleRad = contact.slipAngleRad;
            input.surfaceGrip = contact.surfaceGrip;
            input.wheelAngularVelocityRadps = contact.wheelAngularVelocityRadps;
            input.wheelAngularPositionRad = contact.wheelAngularPositionRad;
            input.inContact = contact.inContact;
            input.hasMeasuredSuspensionState = true;
            input.hasMeasuredSlipState = true;
            input.hasCalibratedSurfaceGrip = contact.surfaceGrip > 0.0;
            input.hasIndependentWheelSpinState = true;
            return input;
        }
    }

    private static void validateFinite(double value, String name) {
        if (!finite(value)) throw new IllegalArgumentException(name + " must be finite");
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
