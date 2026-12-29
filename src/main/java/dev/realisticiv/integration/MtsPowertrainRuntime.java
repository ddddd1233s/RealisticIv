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

    /** Returns a detached result; callers cannot mutate the runtime cache. */
    public static PowertrainTorqueDistributor.Result getLatest(Object vehicle) {
        if (vehicle == null) return null;
        PowertrainTorqueDistributor.Result result = RESULTS.get(vehicle);
        return result == null ? null : result.copy();
    }
}
