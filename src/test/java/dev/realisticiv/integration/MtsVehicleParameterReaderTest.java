package dev.realisticiv.integration;

import static org.junit.Assert.*;

import org.junit.Test;

public class MtsVehicleParameterReaderTest {
    private static final class FakeVariable {
        private final double currentValue;
        FakeVariable(double value) { this.currentValue = value; }
    }

    private static class FakeVehicle {
        private final FakeVariable dragCoefficientVar;
        private final FakeVariable axleRatioVar;
        private final double mass;
        FakeVehicle(double mass, double drag, double axle) {
            this.mass = mass;
            this.dragCoefficientVar = new FakeVariable(drag);
            this.axleRatioVar = new FakeVariable(axle);
        }
        public double getMass() { return mass; }
    }

    private static final class MissingPackFields {
        public double getMass() { return 900.0; }
    }

    @Test
    public void readsPackBackedMassDragAndAxleRatioWithoutUnitGuessing() {
        MtsVehicleParameterReader.Snapshot snapshot =
                MtsVehicleParameterReader.read(new FakeVehicle(1240.0, 0.31, 3.7), null);

        assertNotNull(snapshot);
        assertTrue(snapshot.massValid);
        assertTrue(snapshot.dragCoefficientValid);
        assertTrue(snapshot.axleRatioValid);
        assertTrue(snapshot.hasPackBackedVehicleParameters());
        assertEquals(1240.0, snapshot.massNative, 0.0);
        assertEquals(0.31, snapshot.dragCoefficientNative, 0.0);
        assertEquals(3.7, snapshot.axleRatioNative, 0.0);
        assertFalse(snapshot.drivetrainLayoutKnown);
    }

    @Test
    public void missingPackFieldsStayInvalidInsteadOfUsingGuessedDefaults() {
        MtsVehicleParameterReader.Snapshot snapshot =
                MtsVehicleParameterReader.read(new MissingPackFields(), null);

        assertNotNull(snapshot);
        assertTrue(snapshot.massValid);
        assertFalse(snapshot.dragCoefficientValid);
        assertFalse(snapshot.axleRatioValid);
        assertFalse(snapshot.hasPackBackedVehicleParameters());
    }

    @Test
    public void rejectsInvalidMassAndNegativeDrag() {
        MtsVehicleParameterReader.Snapshot snapshot =
                MtsVehicleParameterReader.read(new FakeVehicle(0.0, -0.1, 3.5), null);

        assertNotNull(snapshot);
        assertFalse(snapshot.massValid);
        assertFalse(snapshot.dragCoefficientValid);
        assertTrue(snapshot.axleRatioValid);
    }

    @Test
    public void nullVehicleReturnsNull() {
        assertNull(MtsVehicleParameterReader.read(null, null));
    }
}
