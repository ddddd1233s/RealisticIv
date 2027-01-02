package dev.realisticiv.integration;

import org.junit.Test;
import static org.junit.Assert.*;

public class MtsFinalDriveRatioReaderTest {
    private static final class Variable {
        public double currentValue;
        Variable(double value) { currentValue = value; }
    }
    private static class BaseVehicle {
        private Variable axleRatioVar;
        BaseVehicle(double ratio) { axleRatioVar = new Variable(ratio); }
    }
    private static final class Vehicle extends BaseVehicle {
        Vehicle(double ratio) { super(ratio); }
    }

    @Test
    public void readsEvaluatedPackAxleRatioThroughSuperclassFields() {
        assertEquals(3.42, MtsFinalDriveRatioReader.read(new Vehicle(3.42)), 0.0);
    }

    @Test
    public void rejectsMissingZeroNegativeAndNonFiniteRatios() {
        assertTrue(Double.isNaN(MtsFinalDriveRatioReader.read(null)));
        assertTrue(Double.isNaN(MtsFinalDriveRatioReader.read(new Vehicle(0.0))));
        assertTrue(Double.isNaN(MtsFinalDriveRatioReader.read(new Vehicle(-2.0))));
        assertTrue(Double.isNaN(MtsFinalDriveRatioReader.read(new Vehicle(Double.NaN))));
        assertTrue(Double.isNaN(MtsFinalDriveRatioReader.read(new Object())));
    }
}
