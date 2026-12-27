package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.jni.GTSAMLocalizerJNI;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.FrameReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.util.MathUtil;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The localizer through JNI.
 */
class GTSAMLocalizerTest {
    /** The noise allowed between two binaries' results: far below anything that matters, far above the last bits. */
    private static final double ROUNDING_TOLERANCE = 1e-9;

    private static void assertSameToRounding(GTSAMLocalizerResult expected, GTSAMLocalizerResult actual, String batchName) {
        assertEquals(expected.cycleID(), actual.cycleID(), batchName);
        assertEquals(expected.hasPose(), actual.hasPose(), batchName);
        assertEquals(expected.health(), actual.health(), batchName);
        assertEquals(expected.isFaulted(), actual.isFaulted(), batchName);
        assertEquals(expected.reinitCount(), actual.reinitCount(), batchName);
        assertEquals(expected.inputProblemCounts(), actual.inputProblemCounts(), batchName);
        assertEquals(expected.variableCount(), actual.variableCount(), batchName);
        assertEquals(expected.factorCount(), actual.factorCount(), batchName);
        assertEquals(expected.frameReports().stream().map(FrameReport::decision).toList(),
                actual.frameReports().stream().map(FrameReport::decision).toList(), batchName);
        assertEquals(expected.poseTimeSeconds(), actual.poseTimeSeconds(), batchName);
        assertEquals(0, expected.fieldToRobot().getTranslation().getDistance(actual.fieldToRobot().getTranslation()), ROUNDING_TOLERANCE, batchName);
        assertEquals(0, expected.fieldToRobot().getRotation().relativeTo(actual.fieldToRobot().getRotation()).getAngle(), ROUNDING_TOLERANCE, batchName);
        for (int i = 0; i < expected.covariance().size(); i++)
            assertEquals(expected.covariance().get(i), actual.covariance().get(i), ROUNDING_TOLERANCE * Math.abs(expected.covariance().get(i)) + 1e-15,
                    batchName);
        assertEquals(expected.estimationReport().isPresent(), actual.estimationReport().isPresent(), batchName);
    }

    /**
     * The native simulator tests write a run with live tag learning as a batch file, with the core's result for each batch. Through JNI,
     * the same batches must give the same results, so nothing in between changes what the core computes: the same decisions and counts,
     * and the same numbers to rounding. Not bit for bit: each binary keeps its own compiled copy of an inline function, and with MSVC the
     * copies can differ in the last bits. Each binary on its own is deterministic, which the next test checks.
     */
    @Test
    void resultsThroughJNIMatchTheCore() {
        final List<byte[]> messages = TestFiles.readBatchFileMessages(TestFiles.getTestOutputPath("simulator-run.batches"));
        final List<byte[]> expectedResults = TestFiles.readBatchFileMessages(TestFiles.getTestOutputPath("simulator-run.results"));
        assertEquals(messages.size() - 2, expectedResults.size());

        try (GTSAMLocalizer localizer = new GTSAMLocalizer(messages.get(0), messages.get(1))) {
            for (int i = 2; i < messages.size(); i++)
                assertSameToRounding(WireFormat.decodeResult(expectedResults.get(i - 2)),
                        WireFormat.decodeResult(localizer.processMessage(messages.get(i))), "batch " + (i - 2));
            assertTrue(localizer.exportMap().startsWith("GTSAMLocalizer map"));
            assertTrue(localizer.exportLayoutJson().contains("\"field-tags\""));
            assertFalse(localizer.exportCalibrationJson().isEmpty());
            final EstimationReport report = localizer.createEstimationReport();
            assertFalse(report.quantities().isEmpty());
        }
    }

    /**
     * Replaying the same batches through JNI again gives the same bytes, so a replay in the JVM is deterministic.
     */
    @Test
    void replayThroughJNIIsBitForBitRepeatable() {
        final List<byte[]> messages = TestFiles.readBatchFileMessages(TestFiles.getTestOutputPath("simulator-run.batches"));
        final List<byte[]> firstResults = new ArrayList<>(), secondResults = new ArrayList<>();
        for (List<byte[]> results : List.of(firstResults, secondResults)) {
            try (GTSAMLocalizer localizer = new GTSAMLocalizer(messages.get(0), messages.get(1))) {
                for (int i = 2; i < messages.size(); i++)
                    results.add(localizer.processMessage(messages.get(i)));
            }
        }

        for (int i = 0; i < firstResults.size(); i++)
            assertArrayEquals(firstResults.get(i), secondResults.get(i), "batch " + i);
    }

    /**
     * WPILib reads a file's poses relative to the field's center, whichever origin the robot's poses use.
     */
    @Test
    void wpilibLoadsTheExportedLayout(@TempDir Path folder) throws IOException {
        for (Field.OriginPosition origin : Field.OriginPosition.values()) {
            final Field field = Field.loadField(Fields.DEFAULT_FIELD);
            field.setOrigin(origin);
            final Path file = folder.resolve(origin + ".json");
            try (GTSAMLocalizer localizer = new GTSAMLocalizer(GTSAMLocalizerConfig.createFromLayout(field), "")) {
                Files.writeString(file, localizer.exportLayoutJson());
            }

            final Field exported = Field.loadFromFile(file);
            exported.setOrigin(origin);

            assertEquals(field.length, exported.length);
            assertEquals(field.width, exported.width);
            assertEquals(field.getTags().size(), exported.getTags().size());
            for (FieldTag tag : field.getTags()) {
                final Pose3d expected = field.getTagPose(tag.getID()).orElseThrow(), actual = exported.getTagPose(tag.getID()).orElseThrow();
                assertEquals(0, expected.getTranslation().getDistance(actual.getTranslation()), 1e-9, origin + ", tag " + tag.getID());
                assertEquals(0, MathUtil.angleModulus(expected.getRotation().relativeTo(actual.getRotation()).getAngle()), 1e-6, origin + ", tag " + tag.getID());
            }
        }
    }

    @Test
    void drivingRobotIsTracked() {
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "")) {
            GTSAMLocalizerResult result = null;
            for (long cycle = 1; cycle <= 50; cycle++)
                result = localizer.process(TestBatches.createDrivingBatch(cycle, 1));

            assertTrue(result.hasPose());
            assertFalse(result.isFaulted());
            assertEquals(Health.OK, result.health());
            assertEquals(50, result.cycleID());
            assertEquals(TestBatches.START_X_METERS + 1.0, result.fieldToRobot().getX(), 1e-3);
            assertEquals(TestBatches.START_Y_METERS, result.fieldToRobot().getY(), 1e-3);
        }
    }

    @Test
    void nativeFailureGivesAFaultResult() {
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "")) {
            localizer.process(TestBatches.createDrivingBatch(1, 1));
            localizer.injectNativeFault();

            final GTSAMLocalizerResult result = localizer.process(TestBatches.createDrivingBatch(2, 1));

            assertTrue(result.isFaulted());
            assertTrue(result.faultMessage().contains("injected"), result.faultMessage());
        }
    }

    @Test
    void invalidConfigGivesFaultResults() {
        final GTSAMLocalizerConfig config = new GTSAMLocalizerConfig();
        config.poseKeyRateHertz = -1;
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(config, "")) {
            assertTrue(localizer.process(TestBatches.createDrivingBatch(1, 1)).isFaulted());
        }
    }

    /**
     * A map that cannot be read falls back to the config's layout with a warning, not a fault.
     */
    @Test
    void unreadableMapGivesAWarningAndTheLayout() {
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "not a map")) {
            assertEquals(1, localizer.getWarnings().size());
            assertTrue(localizer.getWarnings().get(0).contains("could not be read"), localizer.getWarnings().get(0));
            assertFalse(localizer.process(TestBatches.createDrivingBatch(1, 1)).isFaulted());
        }
    }

    @Test
    void unreadableBatchGivesAFaultResult() {
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "")) {
            final GTSAMLocalizerResult result = WireFormat.decodeResult(localizer.processMessage(new byte[]{1, 2, 3}));

            assertTrue(result.isFaulted());
        }
    }

    @Test
    void closedLocalizerRefusesCalls() {
        final GTSAMLocalizer localizer = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "");
        localizer.close();
        localizer.close();

        assertThrows(GTSAMLocalizerException.class, () -> localizer.process(TestBatches.createDrivingBatch(1, 1)));
    }

    @Test
    void mapHashIdentifiesTheMap() {
        final String hash = GTSAMLocalizer.calculateMapHash("GTSAMLocalizer map\nversion 1\n");

        assertEquals(64, hash.length());
        assertEquals(hash, GTSAMLocalizer.calculateMapHash("GTSAMLocalizer map\nversion 1\n"));
        assertFalse(hash.equals(GTSAMLocalizer.calculateMapHash("GTSAMLocalizer map\nversion 2\n")));
    }

    @Test
    void unreadableConfigIsRefused() {
        assertThrows(GTSAMLocalizerException.class, () -> new GTSAMLocalizer(new byte[]{9, 9, 9}, WireFormat.encodeMap("")));
    }

    @Test
    void injectedNativeFaultLatchesAcrossSubsequentCalls() {
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "")) {
            localizer.process(TestBatches.createDrivingBatch(1, 1));
            localizer.injectNativeFault();

            final GTSAMLocalizerResult firstFault = localizer.process(TestBatches.createDrivingBatch(2, 1));
            final GTSAMLocalizerResult secondResult = localizer.process(TestBatches.createDrivingBatch(3, 1));

            assertTrue(firstFault.isFaulted());
            assertTrue(secondResult.isFaulted());
            assertEquals("", localizer.exportMap());
            assertEquals("", localizer.exportLayoutJson());
            assertEquals("", localizer.exportCalibrationJson());
        }
    }

    @Test
    void staleAndForgedJniHandlesAreSafelyRejected() {
        // Ensure native library is loaded, then call JNI functions with forged/invalid handles.
        try (GTSAMLocalizer ignored = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "")) {
            GTSAMLocalizerJNI.destroy(0x12345678L);
            GTSAMLocalizerJNI.destroy(-1L);
            final byte[] faultBytes = GTSAMLocalizerJNI.process(0x12345678L, WireFormat.encodeBatch(TestBatches.createDrivingBatch(1, 1)));
            assertTrue(WireFormat.decodeResult(faultBytes).isFaulted());
            assertEquals(0, GTSAMLocalizerJNI.exportMap(0x12345678L).length);
        }
    }
}
