package dev.realisticiv.integration;

import java.util.Collections;
import java.util.Map;
import java.util.WeakHashMap;
import dev.realisticiv.physics.PowertrainTorqueDistributor;

/** Per-vehicle runtime bridge from live MTS telemetry to SI wheel torque. */
public final class MtsPowertrainRuntime {
    private static final Map<Object, MtsPowertrainAdapter.EngineProfile[]> PROFILES =
            Collections.synchronizedMap(new WeakHashMap<Object, MtsPowertrainAdapter.EngineProfile[]>());
    private static final Map<Object, PowertrainTorqueDistributor.Result> RESULTS =
            Collections.synchronizedMap(new WeakHashMap<Object, PowertrainTorqueDistributor.Result>());

    private MtsPowertrainRuntime() { }

    public static void register(Object vehicle, MtsPowertrainAdapter.EngineProfile[] profiles) {
        if (vehicle == null) throw new IllegalArgumentException("Vehicle is required");
        if (profiles == null || profiles.length == 0)
            throw new IllegalArgumentException("At least one engine profile is required");
        MtsPowertrainAdapter.EngineProfile[] copy = profiles.clone();
        for (MtsPowertrainAdapter.EngineProfile profile : copy) {
            if (profile == null) throw new IllegalArgumentException("Engine profiles cannot contain null");
        }
        synchronized (PROFILES) { PROFILES.put(vehicle, copy); }
        RESULTS.remove(vehicle);
    }

    public static void unregister(Object vehicle) {
        if (vehicle == null) return;
        PROFILES.remove(vehicle);
        RESULTS.remove(vehicle);
    }

    public static void clearSample(Object vehicle) {
        if (vehicle != null) RESULTS.remove(vehicle);
    }

    /** Recalculates from current MTS values; null means profile/sample unavailable. */
    public static PowertrainTorqueDistributor.Result update(Object vehicle) {
        if (vehicle == null) return null;
        MtsPowertrainAdapter.EngineProfile[] profiles;
        synchronized (PROFILES) {
            MtsPowertrainAdapter.EngineProfile[] registered = PROFILES.get(vehicle);
            profiles = registered == null ? null : registered.clone();
        }
        if (profiles == null) {
            RESULTS.remove(vehicle);
            return null;
        }
        PowertrainTorqueDistributor.Result result;
        try {
            result = MtsPowertrainAdapter.adapt(vehicle, profiles);
        } catch (RuntimeException unavailable) {
            result = null;
        }
        if (result == null) {
            RESULTS.remove(vehicle);
            return null;
        }
        RESULTS.put(vehicle, result);
        return result.copy();
    }

    /**
     * Copies this vehicle's latest validated SI wheel torque into its four
     * solver configs. Missing/invalid samples clear all four outputs.
     */
    public static boolean applyLatestTorqueTo(Object vehicle,
            dev.realisticiv.physics.FourWheelSolver.WheelConfig[] wheels) {
        if (wheels == null || wheels.length != 4) {
            throw new IllegalArgumentException("Exactly four wheel configs are required");
        }
        for (dev.realisticiv.physics.FourWheelSolver.WheelConfig wheel : wheels) {
            if (wheel == null) throw new IllegalArgumentException("Wheel configs cannot contain null");
        }
        PowertrainTorqueDistributor.Result result = vehicle == null ? null : getLatest(vehicle);
        if (result == null) {
            for (dev.realisticiv.physics.FourWheelSolver.WheelConfig wheel : wheels) {
                wheel.driveTorqueNm = 0.0;
            }
            return false;
        }
        for (double torque : result.wheelDriveTorqueNm) {
            if (!Double.isFinite(torque)) {
                for (dev.realisticiv.physics.FourWheelSolver.WheelConfig wheel : wheels) {
                    wheel.driveTorqueNm = 0.0;
                }
                return false;
            }
        }
        result.applyTo(wheels);
        return true;
    }

    /**
     * Refreshes each engine's differential traction limits from a completed solver
     * result for the same world tick. The refreshed profiles are consumed on the
     * next MTS force callback, avoiding a same-tick feedback loop.
     *
     * The neutral calibration deliberately uses open-differential bias (1:1),
     * zero preload and a 50:50 center baseline; no unverified pack LSD settings
     * are invented. Incomplete wheel grip or drivetrain mapping leaves profiles
     * unchanged and the caller safely retains its previous configuration.
     */
    public static boolean refreshDifferentialSetups(Object vehicle,
            MtsFourWheelSolverRuntime.Result solverResult,
            MtsDrivetrainLayoutReader.Snapshot layout, long tick) {
        if (vehicle == null || solverResult == null || solverResult.tick != tick
                || layout == null || !layout.mappingComplete()) return false;
        synchronized (PROFILES) {
            MtsPowertrainAdapter.EngineProfile[] current = PROFILES.get(vehicle);
            if (current == null || current.length != layout.engines.length) return false;
            MtsPowertrainAdapter.EngineProfile[] refreshed = current.clone();
            for (int i = 0; i < refreshed.length; i++) {
                PowertrainTorqueDistributor.DifferentialSetup setup;
                try {
                    setup = solverResult.createDifferentialSetup(layout.engines[i],
                            1.0, 0.0, 1.0, 0.0, 0.5, 1.0, 0.0);
                } catch (RuntimeException unavailable) {
                    return false;
                }
                if (setup == null) return false;
                refreshed[i] = current[i].withDifferentialSetup(setup);
            }
            PROFILES.put(vehicle, refreshed);
            RESULTS.remove(vehicle);
            return true;
        }
    }

    /** Returns a detached result; callers cannot mutate the runtime cache. */
    public static PowertrainTorqueDistributor.Result getLatest(Object vehicle) {
        if (vehicle == null) return null;
        PowertrainTorqueDistributor.Result result = RESULTS.get(vehicle);
        return result == null ? null : result.copy();
    }
}
