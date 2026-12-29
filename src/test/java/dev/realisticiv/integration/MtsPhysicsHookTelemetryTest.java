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
    @Test
    public void suspensionInvalidationClearsSnapshotAndResetsVelocityHistory() {
        Map<String, String> snapshots = new HashMap<String, String>();
        Map<String, dev.realisticiv.physics.FourWheelSuspensionKinematics> trackers =
                new HashMap<String, dev.realisticiv.physics.FourWheelSuspensionKinematics>();
        dev.realisticiv.physics.FourWheelSuspensionKinematics tracker =
                new dev.realisticiv.physics.FourWheelSuspensionKinematics();
        double[] rest = {1.0, 1.0, 1.0, 1.0};
        double[] measured = {0.8, 0.8, 0.8, 0.8};
        double[] compression = {0.4, 0.4, 0.4, 0.4};
        double[] droop = {0.2, 0.2, 0.2, 0.2};
        tracker.update(17L, rest, measured, compression, droop, 0.05);
        snapshots.put("vehicle", "stale measurement");
        trackers.put("vehicle", tracker);

        MtsPhysicsHook.clearSuspensionTelemetry(snapshots, trackers, "vehicle");

        assertFalse(snapshots.containsKey("vehicle"));
        // A repeated tick is accepted only because the old derivative history was invalidated.
        dev.realisticiv.physics.FourWheelSuspensionKinematics.Result reseeded =
                tracker.update(17L, rest, measured, compression, droop, 0.05);
        assertEquals(0.0, reseeded.getCompressionVelocityMps(0), 0.0);
    }

    @Test
    public void beginningNewUpdateClearsEveryPreviousPostStepBoundary() {
        Map<String, String> forceOutput = new HashMap<String, String>();
        Map<String, String> postForce = new HashMap<String, String>();
        Map<String, String> postGround = new HashMap<String, String>();
        forceOutput.put("vehicle-a", "previous force");
        postForce.put("vehicle-a", "previous post-force");
        postGround.put("vehicle-a", "previous post-ground");
        forceOutput.put("vehicle-b", "other vehicle");
        postForce.put("vehicle-b", "other vehicle");
        postGround.put("vehicle-b", "other vehicle");

        MtsPhysicsHook.clearPostStepTelemetry(
                forceOutput, postForce, postGround, "vehicle-a");

        assertFalse(forceOutput.containsKey("vehicle-a"));
        assertFalse(postForce.containsKey("vehicle-a"));
        assertFalse(postGround.containsKey("vehicle-a"));
        assertEquals("other vehicle", forceOutput.get("vehicle-b"));
        assertEquals("other vehicle", postForce.get("vehicle-b"));
        assertEquals("other vehicle", postGround.get("vehicle-b"));
    }

}
