package dev.realisticiv.integration;

import dev.realisticiv.physics.FourWheelSolver;

/**
 * Explicit, per-vehicle calibration from MTS block slipperiness to tire-road
 * friction coefficient. Slipperiness is never interpreted as mu without a rule.
 */
public final class MtsSurfaceGripCalibration {
    private final double[] slipperiness;
    private final double[] grip;
    private final double tolerance;

    public MtsSurfaceGripCalibration(double[] slipperiness, double[] grip, double tolerance) {
        if (slipperiness == null || grip == null || slipperiness.length == 0
                || slipperiness.length != grip.length || !finite(tolerance) || tolerance < 0.0) {
            throw new IllegalArgumentException("Matching non-empty calibration arrays and non-negative tolerance are required");
        }
        this.slipperiness = slipperiness.clone();
        this.grip = grip.clone();
        this.tolerance = tolerance;
        for (int i = 0; i < this.slipperiness.length; i++) {
            if (!finite(this.slipperiness[i]) || this.slipperiness[i] < 0.0
                    || !finite(this.grip[i]) || this.grip[i] <= 0.0 || this.grip[i] > 5.0) {
                throw new IllegalArgumentException("Calibration values must be finite; grip must be in (0, 5]");
            }
            for (int j = 0; j < i; j++) {
                if (Math.abs(this.slipperiness[i] - this.slipperiness[j]) <= tolerance) {
                    throw new IllegalArgumentException("Slipperiness calibration bands must not overlap");
                }
            }
        }
    }

    public MtsSurfaceGripCalibration copy() {
        return new MtsSurfaceGripCalibration(slipperiness, grip, tolerance);
    }

    /** Returns NaN unless both MTS contact and terrain evidence are valid. */
    public double resolve(MtsTerrainContactAdapter.Contact terrain,
                          MtsGroundContactReader.CornerContact ground) {
        if (terrain == null || !terrain.valid || !terrain.solid || terrain.liquid
                || ground == null || !ground.isUsableGroundContact()
                || !finite(terrain.slipperiness)) return Double.NaN;
        for (int i = 0; i < slipperiness.length; i++) {
            if (Math.abs(terrain.slipperiness - slipperiness[i]) <= tolerance) return grip[i];
        }
        return Double.NaN;
    }

    /**
     * Applies only explicitly calibrated values to the matching solver corners.
     * Returns the number of corners receiving a calibrated grip value.
     */
    public int applyToInputs(MtsTerrainContactAdapter.Snapshot terrain,
            MtsGroundContactReader.CornerContact[] ground,
            FourWheelSolver.WheelInput[] inputs) {
        if (terrain == null || ground == null || ground.length != 4
                || inputs == null || inputs.length != 4) {
            throw new IllegalArgumentException("Four terrain, ground, and solver corner slots are required");
        }
        int applied = 0;
        for (int i = 0; i < 4; i++) {
            if (ground[i] == null || inputs[i] == null) {
                throw new IllegalArgumentException("Corner slots cannot be null");
            }
            double value = resolve(terrain.getContact(i), ground[i]);
            if (finite(value) && value > 0.0) {
                inputs[i].surfaceGrip = value;
                inputs[i].hasCalibratedSurfaceGrip = true;
                applied++;
            } else {
                inputs[i].surfaceGrip = 0.0;
                inputs[i].hasCalibratedSurfaceGrip = false;
            }
        }
        return applied;
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
