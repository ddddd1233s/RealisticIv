package dev.realisticiv.integration;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.Test;
import static org.junit.Assert.*;

public class MtsDrivetrainLayoutReaderTest {
    private static final class Wheel { }
    private static final class Box {
        private final List<Object> devices;
        Box(Object... devices) { this.devices = Arrays.<Object>asList(devices); }
        public List<Object> getGroundDevices() { return devices; }
    }
    private static final class Collective {
        public Box frontLeftGDB, frontRightGDB, rearLeftGDB, rearRightGDB;
        Collective(Object fl, Object fr, Object rl, Object rr) {
            frontLeftGDB = new Box(fl);
            frontRightGDB = new Box(fr);
            rearLeftGDB = new Box(rl);
            rearRightGDB = new Box(rr);
        }
    }
    private static final class Engine {
        private final List<Object> drivenWheels;
        Engine(Object... wheels) { drivenWheels = Arrays.<Object>asList(wheels); }
    }
    private static final class Vehicle {
        public List<Object> engines = new ArrayList<Object>();
        public Collective groundDeviceCollective;
        Vehicle(Object fl, Object fr, Object rl, Object rr) {
            groundDeviceCollective = new Collective(fl, fr, rl, rr);
        }
    }

    @Test
    public void identifiesFrontWheelDriveByObjectIdentity() throws Exception {
        Wheel fl = new Wheel(), fr = new Wheel(), rl = new Wheel(), rr = new Wheel();
        Vehicle vehicle = new Vehicle(fl, fr, rl, rr);
        vehicle.engines.add(new Engine(fl, fr));

        MtsDrivetrainLayoutReader.Snapshot layout =
                MtsDrivetrainLayoutReader.read(vehicle);

        assertNotNull(layout);
        assertTrue(layout.mappingComplete());
        assertTrue(layout.isFrontWheelDrive());
        assertFalse(layout.isRearWheelDrive());
        assertArrayEquals(new boolean[] {true, true, false, false}, layout.drivenCorners);
        assertEquals(1, layout.enginesPerCorner[0]);
        assertEquals(1, layout.enginesPerCorner[1]);
    }

    @Test
    public void identifiesRearWheelDriveAndAllWheelDrive() throws Exception {
        Wheel fl = new Wheel(), fr = new Wheel(), rl = new Wheel(), rr = new Wheel();
        Vehicle rwd = new Vehicle(fl, fr, rl, rr);
        rwd.engines.add(new Engine(rl, rr));
        MtsDrivetrainLayoutReader.Snapshot rear =
                MtsDrivetrainLayoutReader.read(rwd);
        assertTrue(rear.isRearWheelDrive());
        assertFalse(rear.isFrontWheelDrive());

        Vehicle awd = new Vehicle(fl, fr, rl, rr);
        awd.engines.add(new Engine(fl, fr, rl, rr));
        MtsDrivetrainLayoutReader.Snapshot all =
                MtsDrivetrainLayoutReader.read(awd);
        assertTrue(all.isAllWheelDrive());
        assertArrayEquals(new boolean[] {true, true, true, true}, all.drivenCorners);
    }

    @Test
    public void preservesMultipleEngineMappingsAndCountsPerCorner() throws Exception {
        Wheel fl = new Wheel(), fr = new Wheel(), rl = new Wheel(), rr = new Wheel();
        Vehicle vehicle = new Vehicle(fl, fr, rl, rr);
        vehicle.engines.add(new Engine(fl, fr));
        vehicle.engines.add(new Engine(rl, rr));

        MtsDrivetrainLayoutReader.Snapshot layout =
                MtsDrivetrainLayoutReader.read(vehicle);

        assertEquals(2, layout.engines.length);
        assertArrayEquals(new boolean[] {true, true, false, false},
                layout.engines[0].drivenCorners);
        assertArrayEquals(new boolean[] {false, false, true, true},
                layout.engines[1].drivenCorners);
        assertArrayEquals(new int[] {1, 1, 1, 1}, layout.enginesPerCorner);
        assertTrue(layout.mappingComplete());
    }

    @Test
    public void reportsDrivenWheelsOutsideTheFourSolverCornerGroups() throws Exception {
        Wheel fl = new Wheel(), fr = new Wheel(), rl = new Wheel(), rr = new Wheel();
        Wheel extra = new Wheel();
        Vehicle vehicle = new Vehicle(fl, fr, rl, rr);
        vehicle.engines.add(new Engine(fl, extra));

        MtsDrivetrainLayoutReader.Snapshot layout =
                MtsDrivetrainLayoutReader.read(vehicle);

        assertNotNull(layout);
        assertFalse(layout.mappingComplete());
        assertEquals(1, layout.unmappedDrivenWheelCount);
        assertArrayEquals(new boolean[] {true, false, false, false},
                layout.drivenCorners);
    }

    @Test
    public void missingRequiredMtsStructuresReturnNull() throws Exception {
        assertNull(MtsDrivetrainLayoutReader.read(null));
        assertNull(MtsDrivetrainLayoutReader.read(new Object()));
        Vehicle vehicle = new Vehicle(new Wheel(), new Wheel(), new Wheel(), new Wheel());
        vehicle.groundDeviceCollective = null;
        assertNull(MtsDrivetrainLayoutReader.read(vehicle));
    }
}
