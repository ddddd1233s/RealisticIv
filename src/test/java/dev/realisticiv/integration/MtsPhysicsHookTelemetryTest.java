package dev.realisticiv.integration;

import java.util.HashMap;
import java.util.Map;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsPhysicsHookTelemetryTest {
    @Test
    public void nullSnapshotClearsPreviousBoundarySample() {
        Map<String, String> snapshots = new HashMap<String, String>();
        snapshots.put("vehicle", "previous tick");

        MtsPhysicsHook.publishOrClear(snapshots, "vehicle", null);

        assertFalse(snapshots.containsKey("vehicle"));
    }

    @Test
    public void validSnapshotReplacesPreviousBoundarySample() {
        Map<String, String> snapshots = new HashMap<String, String>();
        snapshots.put("vehicle", "previous tick");

        MtsPhysicsHook.publishOrClear(snapshots, "vehicle", "current tick");

        assertEquals("current tick", snapshots.get("vehicle"));
    }

    @Test
    public void nullSnapshotDoesNotAffectOtherVehicles() {
        Map<String, String> snapshots = new HashMap<String, String>();
        snapshots.put("vehicle-a", "old");
        snapshots.put("vehicle-b", "current");

        MtsPhysicsHook.publishOrClear(snapshots, "vehicle-a", null);

        assertFalse(snapshots.containsKey("vehicle-a"));
        assertEquals("current", snapshots.get("vehicle-b"));
    }
}
