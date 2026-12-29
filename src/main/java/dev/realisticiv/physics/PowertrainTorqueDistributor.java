package dev.realisticiv.physics;

import java.util.Arrays;

/**
 * Converts explicitly supplied SI engine torque curves into per-wheel drive
 * torque. This class has no MTS dependency: callers must provide a validated
 * torque curve, gear ratio, final-drive ratio, efficiency and driven-wheel map.
 */
public final class PowertrainTorqueDistributor {
    public static final class TorquePoint {
        public final double rpm;
        public final double torqueNm;

        public TorquePoint(double rpm, double torqueNm) {
            if (!finite(rpm) || rpm < 0.0 || !finite(torqueNm) || torqueNm < 0.0) {
                throw new IllegalArgumentException("Torque curve points must be finite and non-negative");
            }
            this.rpm = rpm;
            this.torqueNm = torqueNm;
        }
    }

    public static final class TorqueCurve {
        private final TorquePoint[] points;

        public TorqueCurve(TorquePoint[] points) {
            if (points == null || points.length < 2) {
                throw new IllegalArgumentException("At least two torque curve points are required");
            }
            this.points = points.clone();
            for (int i = 0; i < this.points.length; i++) {
                if (this.points[i] == null) {
                    throw new IllegalArgumentException("Torque curve cannot contain null points");
                }
                if (i > 0 && !(this.points[i].rpm > this.points[i - 1].rpm)) {
                    throw new IllegalArgumentException("Torque curve RPM values must be strictly increasing");
                }
            }
        }

        /** Linear interpolation; values outside the curve use the nearest endpoint. */
        public double torqueAt(double rpm) {
            if (!finite(rpm) || rpm < 0.0) {
                throw new IllegalArgumentException("Engine RPM must be finite and non-negative");
            }
            if (rpm <= points[0].rpm) return points[0].torqueNm;
            int last = points.length - 1;
            if (rpm >= points[last].rpm) return points[last].torqueNm;
            for (int i = 1; i < points.length; i++) {
                TorquePoint right = points[i];
                if (rpm <= right.rpm) {
                    TorquePoint left = points[i - 1];
                    double fraction = (rpm - left.rpm) / (right.rpm - left.rpm);
                    double delta = right.torqueNm - left.torqueNm;
                    return checked(left.torqueNm + delta * fraction, "interpolated engine torque");
                }
            }
            throw new IllegalStateException("Torque curve interpolation failed");
        }
    }

    public static final class EngineInput {
        public final TorqueCurve torqueCurve;
        public final double rpm;
        public final double throttle;
        public final double gearRatio;
        public final double finalDriveRatio;
        public final double drivetrainEfficiency;
        /** -1 reverse, 0 neutral/disconnected, +1 forward. */
        public final int gearDirection;
        public final boolean running;
        /** Four solver corners in FL, FR, RL, RR order. */
        public final boolean[] drivenCorners;

        public EngineInput(TorqueCurve torqueCurve, double rpm, double throttle,
                           double gearRatio, double finalDriveRatio,
                           double drivetrainEfficiency, int gearDirection,
                           boolean running, boolean[] drivenCorners) {
            if (torqueCurve == null) throw new IllegalArgumentException("Torque curve is required");
            if (!finite(rpm) || rpm < 0.0) throw new IllegalArgumentException("Invalid engine RPM");
            if (!finite(throttle) || throttle < 0.0 || throttle > 1.0)
                throw new IllegalArgumentException("Throttle must be in [0, 1]");
            if (!finite(gearRatio) || gearRatio < 0.0)
                throw new IllegalArgumentException("Gear ratio magnitude must be finite and non-negative");
            if (!finite(finalDriveRatio) || finalDriveRatio < 0.0)
                throw new IllegalArgumentException("Final drive ratio must be finite and non-negative");
            if (!finite(drivetrainEfficiency) || drivetrainEfficiency < 0.0
                    || drivetrainEfficiency > 1.0)
                throw new IllegalArgumentException("Drivetrain efficiency must be in [0, 1]");
            if (gearDirection < -1 || gearDirection > 1)
                throw new IllegalArgumentException("Gear direction must be -1, 0 or 1");
            if (drivenCorners == null || drivenCorners.length != 4)
                throw new IllegalArgumentException("Exactly four driven-corner flags are required");
            this.torqueCurve = torqueCurve;
            this.rpm = rpm;
            this.throttle = throttle;
            this.gearRatio = gearRatio;
            this.finalDriveRatio = finalDriveRatio;
            this.drivetrainEfficiency = drivetrainEfficiency;
            this.gearDirection = gearDirection;
            this.running = running;
            this.drivenCorners = drivenCorners.clone();
        }
    }

    public static final class Result {
        public final double[] wheelDriveTorqueNm;
        public final double[] engineCrankTorqueNm;
        public final double[] engineOutputTorqueNm;

        private Result(double[] wheelTorque, double[] crankTorque, double[] outputTorque) {
            this.wheelDriveTorqueNm = wheelTorque.clone();
            this.engineCrankTorqueNm = crankTorque.clone();
            this.engineOutputTorqueNm = outputTorque.clone();
        }

        /** Returns a defensive copy of the wheel and engine torque arrays. */
        public Result copy() {
            return new Result(wheelDriveTorqueNm, engineCrankTorqueNm, engineOutputTorqueNm);
        }

        /** Applies all four outputs only after the complete result has been validated. */
        public void applyTo(FourWheelSolver.WheelConfig[] wheels) {
            if (wheels == null || wheels.length != 4) {
                throw new IllegalArgumentException("Exactly four wheel configs are required");
            }
            for (FourWheelSolver.WheelConfig wheel : wheels) {
                if (wheel == null) throw new IllegalArgumentException("Wheel configs cannot contain null");
            }
            for (int i = 0; i < 4; i++) wheels[i].driveTorqueNm = wheelDriveTorqueNm[i];
        }
    }

    private PowertrainTorqueDistributor() { }

    public static Result calculate(EngineInput[] engines) {
        if (engines == null) throw new IllegalArgumentException("Engine inputs are required");
        double[] wheelTorque = new double[4];
        double[] crankTorque = new double[engines.length];
        double[] outputTorque = new double[engines.length];

        for (int engineIndex = 0; engineIndex < engines.length; engineIndex++) {
            EngineInput engine = engines[engineIndex];
            if (engine == null) throw new IllegalArgumentException("Engine input cannot be null");
            int drivenCount = 0;
            for (boolean driven : engine.drivenCorners) if (driven) drivenCount++;
            if (!engine.running || engine.gearDirection == 0 || engine.throttle == 0.0
                    || engine.gearRatio == 0.0 || engine.finalDriveRatio == 0.0
                    || engine.drivetrainEfficiency == 0.0 || drivenCount == 0) {
                continue;
            }

            double crank = checked(engine.torqueCurve.torqueAt(engine.rpm) * engine.throttle,
                    "throttle-scaled crank torque");
            double gearbox = checked(crank * engine.gearRatio, "gearbox torque");
            double finalDrive = checked(gearbox * engine.finalDriveRatio, "final-drive torque");
            double output = checked(finalDrive * engine.drivetrainEfficiency * engine.gearDirection,
                    "drivetrain output torque");
            double perWheel = checked(output / drivenCount, "per-wheel drive torque");
            crankTorque[engineIndex] = crank;
            outputTorque[engineIndex] = output;
            for (int wheel = 0; wheel < 4; wheel++) {
                if (engine.drivenCorners[wheel]) {
                    wheelTorque[wheel] = checked(wheelTorque[wheel] + perWheel,
                            "combined wheel drive torque");
                }
            }
        }
        return new Result(wheelTorque, crankTorque, outputTorque);
    }

    private static double checked(double value, String quantity) {
        if (!finite(value)) throw new IllegalArgumentException("Unrepresentable " + quantity);
        return value;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
