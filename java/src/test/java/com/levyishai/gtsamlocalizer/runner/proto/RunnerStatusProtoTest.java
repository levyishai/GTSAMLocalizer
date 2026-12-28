/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner.proto;

import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.ResultBits;
import com.levyishai.gtsamlocalizer.TestBatches;
import com.levyishai.gtsamlocalizer.TestFiles;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufGTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.proto.GTSAMLocalizerMessages.ProtobufRunnerStatus;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.FrameDecision;
import com.levyishai.gtsamlocalizer.result.FrameReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.InputProblemCounts;
import com.levyishai.gtsamlocalizer.result.QuantityEstimate;
import com.levyishai.gtsamlocalizer.result.QuantityKind;
import com.levyishai.gtsamlocalizer.result.ReinitEvent;
import com.levyishai.gtsamlocalizer.result.TagObservationStatistics;
import com.levyishai.gtsamlocalizer.runner.FaultCode;
import com.levyishai.gtsamlocalizer.runner.GTSAMInlineRunner;
import com.levyishai.gtsamlocalizer.runner.RunnerStatus;
import com.levyishai.gtsamlocalizer.wireformat.DistinctValues;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.util.protobuf.ProtobufBuffer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import java.util.TreeMap;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The status and the result as WPILib protobuf types: what is packed is what is unpacked. Every round trip goes through bytes, in WPILib's
 * own buffer, which reuses one message as loggers do.
 */
class RunnerStatusProtoTest {
    private static final int UNKNOWN_ENUM_NUMBER = 99;
    private static final InputProblemCounts NO_PROBLEMS = new InputProblemCounts(0, 0, 0, 0, 0, 0, 0);

    private final ProtobufBuffer<RunnerStatus, ProtobufRunnerStatus> statusBuffer = ProtobufBuffer.create(RunnerStatus.proto);
    private final ProtobufBuffer<GTSAMLocalizerResult, ProtobufGTSAMLocalizerResult> resultBuffer =
            ProtobufBuffer.create(GTSAMLocalizerResult.proto);

    private static byte[] toBytes(ByteBuffer buffer) {
        final byte[] bytes = new byte[buffer.position()];
        buffer.position(0);
        buffer.get(bytes);
        return bytes;
    }

    /**
     * A status whose every field differs from {@link RunnerStatus#EMPTY}'s.
     */
    private static RunnerStatus createDistinctStatus(GTSAMLocalizerResult result) {
        return new RunnerStatus(result, true, true, 7, 0.011, 0.022, 0.033, 5_000_000_001L, 6_000_000_002L, FaultCode.NATIVE_CALL_FAILED,
                "A fault, with UTF-8: é", "The batch file cannot be written", true, true);
    }

    /**
     * A result without a pose, a covariance, lists or a report, as the localizer's first results are.
     */
    private static GTSAMLocalizerResult createBareResult(Health health, List<FrameReport> frameReports, Optional<EstimationReport> report) {
        return new GTSAMLocalizerResult(3, false, 0, Pose3d.kZero, false, Collections.nCopies(36, 0.0), 0, 0, 0, 0, health, 0, false, "",
                frameReports, List.of(), 0, report, NO_PROBLEMS, 0, 0);
    }

    /**
     * The distinct result with every boolean the other way, so that both values of each one are packed.
     */
    private static GTSAMLocalizerResult createResultWithOppositeFlags(GTSAMLocalizerResult result) {
        final List<ReinitEvent> events = result.reinitEvents().stream().map(event -> new ReinitEvent(event.timeSeconds(), !event.wasRequested(),
                !event.hadPreviousPose(), event.previousPose(), event.newPose(), event.distanceMeters(), event.distanceStandardDeviations(),
                event.agreeingCandidates(), event.agreeingCameras(), event.candidates(), !event.isHeadingCorrected(),
                event.acceptedFramesSincePreviousReinit(), event.rejectedFramesSincePreviousReinit())).toList();
        return new GTSAMLocalizerResult(result.cycleID(), !result.hasPose(), result.poseTimeSeconds(), result.fieldToRobot(),
                !result.hasCovariance(), result.covariance(), result.covarianceAgeSeconds(), result.fieldXStandardDeviationMeters(),
                result.fieldYStandardDeviationMeters(), result.headingStandardDeviationRadians(), result.health(),
                result.secondsSinceLastAcceptedFrame(), !result.isFaulted(), result.faultMessage(), result.frameReports(), events,
                result.reinitCount(), result.estimationReport(), result.inputProblemCounts(), result.variableCount(), result.factorCount());
    }

    private static List<FrameReport> createFrameReports(int reportCount, int tagCount) {
        final List<FrameReport> reports = new ArrayList<>();
        for (int report = 0; report < reportCount; report++) {
            final List<Integer> tagIDs = new ArrayList<>();
            for (int tag = 0; tag < tagCount; tag++)
                tagIDs.add(report + tag);
            reports.add(new FrameReport(report % 4, report * 0.02, FrameDecision.values()[report % FrameDecision.values().length], report + 0.5,
                    report + 1.5, report + 2.5, tagIDs));
        }
        return reports;
    }

    private RunnerStatus roundTrip(RunnerStatus status) throws IOException {
        return statusBuffer.read(toBytes(statusBuffer.write(status)));
    }

    private GTSAMLocalizerResult roundTrip(GTSAMLocalizerResult result) throws IOException {
        return resultBuffer.read(toBytes(resultBuffer.write(result)));
    }

    /**
     * The result of the binary format's golden file has a distinct value in every field, nested ones included, so a field that was not
     * packed, or was packed into another's place, shows.
     */
    @Test
    void everyFieldOfAResultRoundTrips() throws IOException {
        final GTSAMLocalizerResult result = DistinctValues.createDistinctResult();
        final GTSAMLocalizerResult oppositeFlags = createResultWithOppositeFlags(result);

        assertEquals(result, roundTrip(result));
        assertEquals(oppositeFlags, roundTrip(oppositeFlags));
        assertNotEquals(result, roundTrip(oppositeFlags));
    }

    @Test
    void everyFieldOfAStatusRoundTrips() throws IOException {
        final RunnerStatus status = createDistinctStatus(DistinctValues.createDistinctResult());

        final RunnerStatus unpacked = roundTrip(status);

        assertEquals(status, unpacked);
        assertEquals(status.hashCode(), unpacked.hashCode());
        assertEquals(status.toString(), unpacked.toString());
        assertEquals(status.latestResult(), unpacked.latestResult());
    }

    /**
     * Statuses that differ from the empty one in one field each: every one is another status than the empty one and than the others, so
     * each field counts in a comparison, and every one round trips, so each field is packed on its own.
     */
    @Test
    void eachFieldOfAStatusIsComparedAndPackedOnItsOwn() throws IOException {
        final GTSAMLocalizerResult result = createBareResult(Health.OK, List.of(), Optional.empty());
        final List<RunnerStatus> statuses = List.of(
                new RunnerStatus(result, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, true, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, false, true, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, false, false, 1, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, false, false, 0, 1, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, false, false, 0, 0, 1, 0, 0, 0, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, false, false, 0, 0, 0, 1, 0, 0, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, false, false, 0, 0, 0, 0, 1, 0, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 1, FaultCode.NONE, "", "", false, false),
                new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, FaultCode.CREATE_FAILED, "", "", false, false),
                new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "a fault", "", false, false),
                new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "an error", false, false),
                new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", true, false),
                new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, true));

        for (int i = 0; i < statuses.size(); i++) {
            assertNotEquals(RunnerStatus.EMPTY, statuses.get(i), "status " + i);
            assertEquals(statuses.get(i), roundTrip(statuses.get(i)), "status " + i);
            for (int other = 0; other < i; other++)
                assertNotEquals(statuses.get(other), statuses.get(i), "statuses " + other + " and " + i);
        }
        assertEquals(RunnerStatus.EMPTY, new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false));
    }

    @Test
    void everyFaultCodeAndHealthAndDecisionAndKindRoundTrips() throws IOException {
        for (FaultCode faultCode : FaultCode.values()) {
            final RunnerStatus status = new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, faultCode, "", "", false, false);
            assertEquals(status, roundTrip(status));
        }
        for (Health health : Health.values())
            assertEquals(health, roundTrip(createBareResult(health, List.of(), Optional.empty())).health());
        final GTSAMLocalizerResult everyDecision = createBareResult(Health.OK, createFrameReports(FrameDecision.values().length, 1),
                Optional.empty());
        assertEquals(everyDecision, roundTrip(everyDecision));
        final List<QuantityEstimate> quantities = new ArrayList<>();
        for (QuantityKind kind : QuantityKind.values())
            quantities.add(new QuantityEstimate(kind, kind.code, List.of(1.0), List.of(2.0), List.of(3.0), List.of(4.0), false));
        final GTSAMLocalizerResult everyKind = createBareResult(Health.OK, List.of(),
                Optional.of(new EstimationReport(1, quantities, new TreeMap<>())));
        assertEquals(everyKind, roundTrip(everyKind));
    }

    /**
     * Before the first result the status has none, and neither has its message, which is then a few bytes.
     */
    @Test
    void aStatusWithoutAResultRoundTrips() throws IOException {
        final byte[] bytes = toBytes(statusBuffer.write(RunnerStatus.EMPTY));
        final ProtobufRunnerStatus message = ProtobufRunnerStatus.parseFrom(bytes);

        assertFalse(message.hasLatestResult());
        assertEquals(RunnerStatus.EMPTY, statusBuffer.read(bytes));
        assertNull(statusBuffer.read(bytes).latestResult());
        assertTrue(bytes.length < 100, bytes.length + " bytes");
    }

    /**
     * A buffer's message is reused, so a status without a result must not unpack with the result of the status before it, and a short
     * list must not keep the end of a longer one.
     */
    @Test
    void nothingIsLeftFromTheStatusBefore() throws IOException {
        final GTSAMLocalizerResult longResult = createBareResult(Health.OK, createFrameReports(30, 8), Optional.empty());
        final GTSAMLocalizerResult shortResult = createBareResult(Health.DEGRADED, createFrameReports(2, 1), Optional.empty());

        assertEquals(createDistinctStatus(longResult), roundTrip(createDistinctStatus(longResult)));
        assertEquals(createDistinctStatus(shortResult), roundTrip(createDistinctStatus(shortResult)));
        assertEquals(createDistinctStatus(DistinctValues.createDistinctResult()),
                roundTrip(createDistinctStatus(DistinctValues.createDistinctResult())));
        assertEquals(createDistinctStatus(shortResult), roundTrip(createDistinctStatus(shortResult)));
        assertEquals(RunnerStatus.EMPTY, roundTrip(RunnerStatus.EMPTY));
    }

    @Test
    void emptyListsAndAMissingReportRoundTrip() throws IOException {
        final GTSAMLocalizerResult withoutReport = createBareResult(Health.LOST, List.of(), Optional.empty());
        final GTSAMLocalizerResult withEmptyReport = createBareResult(Health.LOST, List.of(),
                Optional.of(new EstimationReport(4.5, List.of(), new TreeMap<>())));
        final QuantityEstimate quantityWithoutValues = new QuantityEstimate(QuantityKind.TAG_POSE, 3, List.of(), List.of(), List.of(), List.of(), true);
        final GTSAMLocalizerResult withEmptyValues = createBareResult(Health.LOST,
                List.of(new FrameReport(1, 2, FrameDecision.ACCEPTED, 0, 0, 0, List.of())),
                Optional.of(new EstimationReport(4.5, List.of(quantityWithoutValues), new TreeMap<>())));

        assertEquals(withoutReport, roundTrip(withoutReport));
        assertTrue(roundTrip(withoutReport).estimationReport().isEmpty());
        assertEquals(withEmptyReport, roundTrip(withEmptyReport));
        assertTrue(roundTrip(withEmptyReport).estimationReport().isPresent());
        assertEquals(withEmptyValues, roundTrip(withEmptyValues));
    }

    /**
     * NaN, the infinities and negative zero pass through unchanged, in single values and in lists. Poses are left out: WPILib compares
     * poses with a tolerance, under which a NaN equals nothing.
     */
    @Test
    void nanAndInfiniteValuesRoundTrip() throws IOException {
        final double nan = Double.NaN, positive = Double.POSITIVE_INFINITY, negative = Double.NEGATIVE_INFINITY;
        final List<Double> values = List.of(nan, positive, negative, -0.0, Double.MAX_VALUE, Double.MIN_VALUE);
        final List<Double> covariance = new ArrayList<>(Collections.nCopies(36, nan));
        covariance.set(1, positive);
        covariance.set(2, negative);
        final TreeMap<Integer, TagObservationStatistics> tagStatistics = new TreeMap<>();
        tagStatistics.put(5, new TagObservationStatistics(1, nan, positive, negative, -0.0, nan));
        final EstimationReport report = new EstimationReport(nan,
                List.of(new QuantityEstimate(QuantityKind.CAMERA_MOUNT, 1, values, values, values, values, false)), tagStatistics);
        final ReinitEvent event = new ReinitEvent(nan, false, true, Pose3d.kZero, Pose3d.kZero, positive, negative, 1, 1,
                List.of(new PoseCandidate(0, nan, Pose3d.kZero, positive, 1)), false, 0, 0);
        final GTSAMLocalizerResult result = new GTSAMLocalizerResult(1, true, nan, Pose3d.kZero, true, covariance, positive, negative, nan, -0.0,
                Health.OK, nan, false, "", List.of(new FrameReport(0, nan, FrameDecision.REJECTED_CHI_SQUARE, positive, negative, nan, List.of(1))),
                List.of(event), 1, Optional.of(report), NO_PROBLEMS, 0, 0);
        final RunnerStatus status = new RunnerStatus(result, false, false, 0, nan, positive, negative, 0, 0, FaultCode.NONE, "", "", false, false);

        final RunnerStatus unpacked = roundTrip(status);

        assertEquals(status, unpacked);
        assertEquals(Double.doubleToRawLongBits(-0.0), Double.doubleToRawLongBits(unpacked.latestResult().headingStandardDeviationRadians()));
        assertEquals(Double.doubleToRawLongBits(-0.0), Double.doubleToRawLongBits(unpacked.latestResult().estimationReport().orElseThrow()
                .quantities().get(0).value().get(3)));
    }

    /**
     * The largest and smallest whole numbers pass through, such as a cycle ID or a count past 32 bits.
     */
    @Test
    void extremeWholeNumbersRoundTrip() throws IOException {
        final GTSAMLocalizerResult result = new GTSAMLocalizerResult(Long.MIN_VALUE, false, 0, Pose3d.kZero, false, Collections.nCopies(36, 0.0),
                0, 0, 0, 0, Health.OK, 0, false, "", List.of(new FrameReport(Integer.MIN_VALUE, 0, FrameDecision.ACCEPTED, 0, 0, 0,
                List.of(Integer.MAX_VALUE, Integer.MIN_VALUE, -1))), List.of(), Integer.MAX_VALUE, Optional.empty(),
                new InputProblemCounts(Integer.MAX_VALUE, Integer.MIN_VALUE, -1, 0, 1, 2, 3), Long.MAX_VALUE, Long.MAX_VALUE - 1);
        final RunnerStatus status = new RunnerStatus(result, false, false, Integer.MAX_VALUE, 0, 0, 0, Long.MAX_VALUE, Long.MIN_VALUE, FaultCode.NONE,
                "", "", false, false);

        assertEquals(status, roundTrip(status));
    }

    /**
     * A pose with a rotation about every axis comes back as the same pose.
     */
    @Test
    void aTiltedPoseRoundTrips() throws IOException {
        final Pose3d pose = new Pose3d(1.25, -2.5, 0.125, new Rotation3d(0.1, -0.2, 2.9));
        final GTSAMLocalizerResult result = new GTSAMLocalizerResult(1, true, 2, pose, false, Collections.nCopies(36, 0.0), 0, 0, 0, 0, Health.OK,
                0, false, "", List.of(), List.of(), 0, Optional.empty(), NO_PROBLEMS, 0, 0);

        final Pose3d unpacked = roundTrip(result).fieldToRobot();

        assertEquals(pose, unpacked);
        assertEquals(pose.getX(), unpacked.getX());
        assertEquals(pose.getRotation().getQuaternion().getW(), unpacked.getRotation().getQuaternion().getW(), 1e-15);
    }

    /**
     * A log of a later version of the library may hold enum values this version does not know. Each one unpacks as the value that makes
     * robot code trust the localizer least, never as the value of the status before it in the reused message, and a quantity of an
     * unknown kind is left out while the others are kept.
     */
    @Test
    void unknownEnumValuesUnpackAsTheSafeValues() throws IOException {
        final GTSAMLocalizerResult result = createBareResult(Health.OK, createFrameReports(1, 1), Optional.of(new EstimationReport(1, List.of(
                new QuantityEstimate(QuantityKind.CAMERA_MOUNT, 1, List.of(1.0), List.of(), List.of(), List.of(), false),
                new QuantityEstimate(QuantityKind.ODOMETRY_SCALE, 2, List.of(2.0), List.of(), List.of(), List.of(), false)), new TreeMap<>())));
        final RunnerStatus status = new RunnerStatus(result, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false);
        final ProtobufRunnerStatus message = ProtobufRunnerStatus.newInstance();
        RunnerStatus.proto.pack(message, status);
        message.setFaultCodeValue(UNKNOWN_ENUM_NUMBER);
        message.getMutableLatestResult().setHealthValue(UNKNOWN_ENUM_NUMBER);
        message.getMutableLatestResult().getMutableFrameReports().get(0).setDecisionValue(UNKNOWN_ENUM_NUMBER);
        message.getMutableLatestResult().getMutableEstimationReport().getMutableQuantities().get(0).setKindValue(UNKNOWN_ENUM_NUMBER);
        assertEquals(status, roundTrip(status));

        final RunnerStatus unpacked = statusBuffer.read(message.toByteArray());

        assertEquals(FaultCode.UNEXPECTED_EXCEPTION, unpacked.faultCode());
        assertEquals(Health.LOST, unpacked.latestResult().health());
        assertEquals(FrameDecision.REJECTED_INVALID, unpacked.latestResult().frameReports().get(0).decision());
        final List<QuantityEstimate> quantities = unpacked.latestResult().estimationReport().orElseThrow().quantities();
        assertEquals(1, quantities.size());
        assertEquals(QuantityKind.ODOMETRY_SCALE, quantities.get(0).kind());
    }

    /**
     * An empty message is what a writer that leaves out every default value sends for a status of defaults.
     */
    @Test
    void anEmptyMessageUnpacksAsAStatusThatIsNotTrusted() throws IOException {
        final RunnerStatus status = ProtobufBuffer.create(RunnerStatus.proto).read(new byte[0]);
        final GTSAMLocalizerResult result = ProtobufBuffer.create(GTSAMLocalizerResult.proto).read(new byte[0]);

        assertNull(status.latestResult());
        assertEquals(FaultCode.UNEXPECTED_EXCEPTION, status.faultCode());
        assertEquals("", status.faultMessage());
        assertEquals(Health.LOST, result.health());
        assertFalse(result.hasPose());
        assertEquals(Pose3d.kZero, result.fieldToRobot());
        assertEquals(Collections.nCopies(36, 0.0), result.covariance());
        assertTrue(result.estimationReport().isEmpty());
    }

    /**
     * A covariance that does not have its 36 values, which the library never packs, unpacks as no covariance, so that reading it as a
     * matrix cannot fail.
     */
    @Test
    void aCovarianceOfAnotherLengthUnpacksAsNoCovariance() throws IOException {
        final GTSAMLocalizerResult result = DistinctValues.createDistinctResult();
        for (int length : new int[]{0, 35, 37}) {
            final ProtobufGTSAMLocalizerResult message = ProtobufGTSAMLocalizerResult.newInstance();
            GTSAMLocalizerResult.proto.pack(message, result);
            message.setHasCovariance(true).clearCovariance();
            for (int i = 0; i < length; i++)
                message.addCovariance(i + 0.5);

            final GTSAMLocalizerResult unpacked = resultBuffer.read(message.toByteArray());

            assertFalse(unpacked.hasCovariance(), length + " values");
            assertEquals(Collections.nCopies(36, 0.0), unpacked.covariance(), length + " values");
            assertEquals(0, unpacked.getCovarianceMatrix().get(5, 5));
            assertEquals(result.cycleID(), unpacked.cycleID());
        }
    }

    /**
     * Packing clears the message first, so a message that still holds another status gives the same bytes as an empty one.
     */
    @Test
    void packingIntoAMessageThatHoldsAnotherStatusReplacesIt() {
        final RunnerStatus larger = createDistinctStatus(DistinctValues.createDistinctResult());
        final RunnerStatus smaller = createDistinctStatus(createBareResult(Health.DEGRADED, createFrameReports(1, 1), Optional.empty()));
        final ProtobufRunnerStatus usedMessage = ProtobufRunnerStatus.newInstance(), freshMessage = ProtobufRunnerStatus.newInstance();
        final ProtobufGTSAMLocalizerResult usedResultMessage = ProtobufGTSAMLocalizerResult.newInstance();

        RunnerStatus.proto.pack(usedMessage, larger);
        RunnerStatus.proto.pack(usedMessage, smaller);
        RunnerStatus.proto.pack(freshMessage, smaller);
        assertArrayEquals(freshMessage.toByteArray(), usedMessage.toByteArray());

        RunnerStatus.proto.pack(usedMessage, RunnerStatus.EMPTY);
        assertFalse(usedMessage.hasLatestResult());
        assertEquals(RunnerStatus.EMPTY, RunnerStatus.proto.unpack(usedMessage));

        GTSAMLocalizerResult.proto.pack(usedResultMessage, larger.latestResult());
        GTSAMLocalizerResult.proto.pack(usedResultMessage, larger.latestResult());
        assertEquals(36, usedResultMessage.getCovariance().length());
        assertEquals(larger.latestResult(), GTSAMLocalizerResult.proto.unpack(usedResultMessage));
    }

    /**
     * A replay reads the status the robot logged, and must compute with the very values the robot computed with. Every result of the
     * simulated drive, as the binary format decodes it, comes back the same in every bit: its protobuf bytes are the same when it is packed
     * again, and so is every component of its pose.
     */
    @Test
    void theResultsOfASimulatedDriveRoundTripBitForBit() throws IOException {
        final List<byte[]> resultMessages = TestFiles.readBatchFileMessages(TestFiles.getTestOutputPath("simulator-run.results"));
        for (int i = 0; i < resultMessages.size(); i++) {
            final GTSAMLocalizerResult result = WireFormat.decodeResult(resultMessages.get(i));
            final RunnerStatus status = new RunnerStatus(result, false, false, 1, 0.004, 0.009, 0.012, 0, 0, FaultCode.NONE, "", "", false, false);

            final RunnerStatus unpacked = roundTrip(status);

            ResultBits.assertSameBits(result, unpacked.latestResult(), "batch " + i);
            ResultBits.assertSameBits(result, roundTrip(unpacked).latestResult(), "batch " + i + ", read back twice");
        }
        assertEquals(300, resultMessages.size());
    }

    /**
     * Far more frame reports than a robot's cameras give in a cycle, each with many tags.
     */
    @Test
    void aLargeListOfFrameReportsRoundTrips() throws IOException {
        final GTSAMLocalizerResult result = createBareResult(Health.OK, createFrameReports(5000, 40), Optional.empty());
        final RunnerStatus status = createDistinctStatus(result);

        final RunnerStatus unpacked = roundTrip(status);

        assertEquals(status, unpacked);
        assertEquals(5000, unpacked.latestResult().frameReports().size());
        assertEquals(RunnerStatus.EMPTY, roundTrip(RunnerStatus.EMPTY));
    }

    /**
     * What AdvantageKit and AdvantageScope read: the type's name, and its schema with WPILib's geometry schema before it.
     */
    @Test
    void theSchemaNamesTheTypesAndCarriesWPILibsGeometry() {
        final List<String> schemaNames = new ArrayList<>();
        RunnerStatus.proto.forEachDescriptor(name -> false, (name, schema) -> schemaNames.add(name));

        assertEquals("proto:gtsamlocalizer.proto.ProtobufRunnerStatus", RunnerStatus.proto.getTypeString());
        assertEquals("proto:gtsamlocalizer.proto.ProtobufGTSAMLocalizerResult", GTSAMLocalizerResult.proto.getTypeString());
        assertEquals(List.of("proto:geometry3d.proto", "proto:gtsamlocalizer.proto"), schemaNames);
        assertEquals(RunnerStatus.class, RunnerStatus.proto.getTypeClass());
        assertEquals(GTSAMLocalizerResult.class, GTSAMLocalizerResult.proto.getTypeClass());
        assertTrue(RunnerStatus.proto.isImmutable());
    }

    /**
     * Every status of a simulated drive, with the results the native localizer gives: each one packed and unpacked equals the original,
     * and its result is the one the binary format decodes.
     */
    @Test
    void theStatusesOfASimulatedDriveRoundTrip() throws IOException {
        final List<byte[]> messages = TestFiles.readBatchFileMessages(TestFiles.getTestOutputPath("simulator-run.batches"));
        final List<byte[]> resultMessages = TestFiles.readBatchFileMessages(TestFiles.getTestOutputPath("simulator-run.results"));
        int resultsWithFrameReports = 0, resultsWithEstimationReports = 0;
        for (int i = 0; i < resultMessages.size(); i++) {
            final GTSAMLocalizerResult result = WireFormat.decodeResult(resultMessages.get(i));
            final RunnerStatus status = new RunnerStatus(result, false, false, 1, 0.004, 0.009, 0.012, 0, 0, FaultCode.NONE, "", "", false, false);
            assertEquals(status, roundTrip(status), "batch " + i);
            resultsWithFrameReports += result.frameReports().isEmpty() ? 0 : 1;
            resultsWithEstimationReports += result.estimationReport().isPresent() ? 1 : 0;
        }

        assertEquals(messages.size() - 2, resultMessages.size());
        assertTrue(resultsWithFrameReports > 0);
        assertTrue(resultsWithEstimationReports > 0);
    }

    /**
     * A runner's own status, with a result that came through JNI.
     */
    @Test
    void aRunnersStatusRoundTrips() throws IOException {
        try (GTSAMInlineRunner runner = new GTSAMInlineRunner()) {
            assertEquals(RunnerStatus.EMPTY, runner.getStatus());
            assertEquals(runner.getStatus(), roundTrip(runner.getStatus()));
            runner.start(new GTSAMLocalizerConfig(), "");
            for (long cycle = 1; cycle <= 20; cycle++) {
                runner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
                final RunnerStatus status = runner.getStatus();
                assertEquals(cycle, status.latestResult().cycleID());
                assertEquals(status, roundTrip(status));
            }
        }
    }
}
