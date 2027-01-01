package com.levyishai.gtsamlocalizer.wireformat;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.SwerveModuleReading;
import com.levyishai.gtsamlocalizer.TagFrame;
import com.levyishai.gtsamlocalizer.TagObservation;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.config.ReinitConfig;
import com.levyishai.gtsamlocalizer.config.TagConfig;
import com.levyishai.gtsamlocalizer.config.TagEstimationConfig;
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
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.SortedMap;
import java.util.TreeMap;
import java.util.function.ToIntFunction;

/**
 * The library's binary format, which carries configs, maps, batches and results between Java and the native solver, and fills batch files.
 * Java encodes configs, maps and batches, and decodes results. A message is a type byte, a 2-byte format version, then one record; numbers
 * are little-endian, and NaN passes through unchanged. Fields are only ever appended to a record, and a reader takes fields missing at a
 * record's end as their defaults, so messages logged by an earlier release of the same format version still decode.
 * <p>
 * Logs do not need it: {@link com.levyishai.gtsamlocalizer.runner.RunnerStatus} and {@link GTSAMLocalizerResult} are WPILib protobuf
 * types.
 */
public final class WireFormat {
    /** The format version every message carries. A message of another version does not decode. */
    public static final int FORMAT_VERSION = 1;
    /** The type byte of a config message. */
    public static final int CONFIG_MESSAGE = 1;
    /** The type byte of a map message. */
    public static final int MAP_MESSAGE = 2;
    /** The type byte of a batch message. */
    public static final int BATCH_MESSAGE = 3;
    /** The type byte of a result message. */
    public static final int RESULT_MESSAGE = 4;
    private static final int ENVELOPE_SIZE = 3;
    private static final int RECORD_LENGTH_SIZE = 4;
    private static final int DOUBLE_SIZE = 8;
    private static final int INT32_SIZE = 4;
    private static final int COUNT_SIZE = 4;
    private static final int POSE_SIZE = WireFormatReader.POSE_SIZE;
    /*
     * The smallest size of each kind of list element in a result: its record's length and its version 1 fields, which every writer writes.
     * A list's count is bounded by the bytes left divided by it, as on the native side.
     */
    private static final int POSE_CANDIDATE_SIZE = RECORD_LENGTH_SIZE + 2 * INT32_SIZE + 2 * DOUBLE_SIZE + POSE_SIZE;
    private static final int FRAME_REPORT_SIZE = RECORD_LENGTH_SIZE + INT32_SIZE + 4 * DOUBLE_SIZE + 1 + COUNT_SIZE;
    private static final int REINIT_EVENT_SIZE = RECORD_LENGTH_SIZE + 3 * DOUBLE_SIZE + 3 + 2 * POSE_SIZE + 4 * INT32_SIZE + COUNT_SIZE;
    private static final int QUANTITY_SIZE = RECORD_LENGTH_SIZE + 1 + INT32_SIZE + 4 * COUNT_SIZE + 1;
    private static final int TAG_STATISTICS_SIZE = RECORD_LENGTH_SIZE + 2 * INT32_SIZE + 5 * DOUBLE_SIZE;

    private WireFormat() {
    }

    /**
     * @param config the settings to encode
     * @return the config message
     * @throws IllegalArgumentException if a camera's intrinsics or their prior standard deviations do not have
     *                                  {@link CameraConfig#INTRINSICS_COUNT} values
     */
    public static byte[] encodeConfig(GTSAMLocalizerConfig config) {
        final WireFormatWriter writer = new WireFormatWriter(CONFIG_MESSAGE);
        writer.writeRecord(() -> {
            writer.writeCount(config.tags.size());
            for (Map.Entry<Integer, TagConfig> tag : config.tags.entrySet()) {
                writer.writeRecord(() -> {
                    writer.writeInt32(tag.getKey());
                    writer.writePose(tag.getValue().fieldToTag.getTranslation(), tag.getValue().fieldToTag.getRotation());
                    writer.writeDouble(tag.getValue().sizeMeters);
                });
            }
            writeTagEstimation(writer, config.tagEstimation);
            writer.writeDouble(config.odometryScale);
            writer.writeUint8(config.odometryScaleMode.code);
            writer.writeDouble(config.odometryScalePriorStandardDeviation);
            writer.writeCount(config.cameras.size());
            for (Map.Entry<Integer, CameraConfig> camera : config.cameras.entrySet())
                writeCamera(writer, camera.getKey(), camera.getValue());
            writer.writeInt32(config.advanced.relinearizeSkip);
            writer.writeDoubles(new double[]{config.fieldLengthMeters, config.fieldWidthMeters, config.advanced.poseKeyRateHertz, config.advanced.smootherLagSeconds,
                    config.advanced.covarianceIntervalSeconds, config.advanced.estimationReportIntervalSeconds, config.advanced.estimationUpdateIntervalSeconds,
                    config.advanced.huberThreshold, config.advanced.frameGateProbability, config.advanced.maximumFrameWaitSeconds, config.advanced.planarHeightStandardDeviationMeters,
                    config.advanced.planarTiltStandardDeviationRadians, config.advanced.degradedAfterSeconds, config.advanced.lostAfterSeconds,
                    config.advanced.maximumOdometryStepSeconds, config.advanced.maximumOdometryStepMeters, config.advanced.maximumOdometryStepRadians,
                    config.advanced.maximumAbsolutePixel, config.advanced.maximumAbsoluteFieldCoordinateMeters, config.advanced.minimumStandardDeviation,
                    config.advanced.maximumStandardDeviation, config.advanced.maximumOdometryGapSeconds, config.maximumSpeedMetersPerSecond,
                    config.maximumAngularSpeedRadiansPerSecond});
            writeReinit(writer, config.advanced.reinit);
            final Translation2d[] moduleLocations = Objects.requireNonNull(config.swerveModuleLocations,
                    "GTSAMLocalizerConfig.swerveModuleLocations must not be null: leave it empty when the module locations are unknown");
            writer.writeCount(moduleLocations.length);
            for (Translation2d moduleLocation : moduleLocations) {
                writer.writeDouble(moduleLocation.getX());
                writer.writeDouble(moduleLocation.getY());
            }
            writer.writeRecord(() -> {
                writer.writeBool(config.advanced.gyroTilt.isEnabled);
                writer.writeDouble(config.advanced.gyroTilt.heightStandardDeviationMeters);
                writer.writeDouble(config.advanced.gyroTilt.tiltStandardDeviationRadians);
            });
        });
        return writer.toByteArray();
    }

    /**
     * @param mapText a map's text, as a localizer exports it, or an empty text for no map
     * @return the map message
     */
    public static byte[] encodeMap(String mapText) {
        final WireFormatWriter writer = new WireFormatWriter(MAP_MESSAGE);
        writer.writeRecord(() -> writer.writeString(mapText));
        return writer.toByteArray();
    }

    /**
     * @param batch the batch to encode
     * @return the batch message
     */
    public static byte[] encodeBatch(GTSAMCycleBatch batch) {
        return encodeBatch(batch, true);
    }

    /**
     * Encodes a batch for the native solver alone, which does not use the swerve modules' readings: each step's list of them is empty. The
     * message is shorter and gives the same result. A batch file needs the readings, which the calibrator fits the wheels from.
     *
     * @param batch the batch to encode
     * @return the batch message, without the modules' readings
     */
    public static byte[] encodeBatchWithoutModuleReadings(GTSAMCycleBatch batch) {
        return encodeBatch(batch, false);
    }

    private static byte[] encodeBatch(GTSAMCycleBatch batch, boolean shouldWriteModuleReadings) {
        final WireFormatWriter writer = new WireFormatWriter(BATCH_MESSAGE);
        writer.writeRecord(() -> {
            writer.writeInt64(batch.getCycleID());
            writer.writeDouble(batch.getCycleTimeSeconds());
            writer.writeCount(batch.getOdometry().size());
            for (OdometryStep step : batch.getOdometry()) {
                writer.writeRecord(() -> {
                    writer.writeDouble(step.startTimeSeconds());
                    writer.writeDouble(step.endTimeSeconds());
                    writeTransform(writer, step.motion());
                    writeStandardDeviations(writer, step.standardDeviations());
                    writer.writeDouble(step.wheelYawChangeRadians());
                    writer.writeDouble(step.kinematicResidualMeters());
                    writer.writeBool(step.isCollisionDetected());
                    writer.writeBool(step.isGyroJump());
                    writer.writeDouble(step.gyroYawChangeRadians());
                    final List<SwerveModuleReading> moduleReadings = shouldWriteModuleReadings ? step.moduleReadings() : List.of();
                    writer.writeCount(moduleReadings.size());
                    for (SwerveModuleReading reading : moduleReadings) {
                        writer.writeDouble(reading.driveDistanceChangeMeters());
                        writer.writeDouble(reading.startSteeringAngleRadians());
                        writer.writeDouble(reading.endSteeringAngleRadians());
                    }
                    writer.writeDouble(step.gyroRollRadians());
                    writer.writeDouble(step.gyroPitchRadians());
                });
            }
            writer.writeCount(batch.getResets().size());
            for (PoseReset reset : batch.getResets()) {
                writer.writeRecord(() -> {
                    writer.writeDouble(reset.timeSeconds());
                    writer.writePose(reset.fieldToRobot().getTranslation(), reset.fieldToRobot().getRotation());
                    writeStandardDeviations(writer, reset.standardDeviations());
                });
            }
            writer.writeCount(batch.getTagFrames().size());
            for (TagFrame frame : batch.getTagFrames())
                writeTagFrame(writer, frame);
            writer.writeCount(batch.getPoseCandidates().size());
            for (PoseCandidate candidate : batch.getPoseCandidates())
                writePoseCandidate(writer, candidate);
            writer.writeBool(batch.shouldReinit());
            writer.writeBool(batch.shouldFreezeMap());
        });
        return writer.toByteArray();
    }

    /**
     * @param message a result message, as the native localizer returns it
     * @return the result
     * @throws WireFormatException if the bytes are not a valid result message of this format version
     */
    public static GTSAMLocalizerResult decodeResult(byte[] message) {
        final WireFormatReader reader = readEnvelope(message, RESULT_MESSAGE);
        final WireFormatReader record = reader.readRecord(true);
        final GTSAMLocalizerResult result = readResult(record);
        if (reader.getRemainingSize() != 0)
            throw new WireFormatException("Bytes follow the message");
        return result;
    }

    private static void writeTagEstimation(WireFormatWriter writer, TagEstimationConfig tagEstimation) {
        writer.writeRecord(() -> {
            writer.writeUint8(tagEstimation.mode.code);
            writer.writeUint8(tagEstimation.gauge.code);
            writer.writeInt32(tagEstimation.referenceTagID);
            writer.writeUint8(tagEstimation.referenceTagHold.code);
            writer.writeDouble(tagEstimation.priorPositionStandardDeviationMeters);
            writer.writeDouble(tagEstimation.priorAngleStandardDeviationRadians);
            writer.writeDouble(tagEstimation.referenceTagHoldStandardDeviation);
        });
    }

    private static void writeCamera(WireFormatWriter writer, int cameraID, CameraConfig camera) {
        if (camera.intrinsics.length != CameraConfig.INTRINSICS_COUNT || camera.intrinsicsPriorStandardDeviations.length != CameraConfig.INTRINSICS_COUNT)
            throw new IllegalArgumentException("Camera " + cameraID + " needs " + CameraConfig.INTRINSICS_COUNT + " intrinsics and prior standard deviations");
        writer.writeRecord(() -> {
            writer.writeInt32(cameraID);
            writeTransform(writer, camera.robotToCamera);
            writer.writeDoubles(camera.intrinsics);
            writer.writeDouble(camera.noiseValues.pixelStandardDeviation);
            writer.writeDouble(camera.timeOffsetSeconds);
            writer.writeUint8(camera.mountMode.code);
            writer.writeUint8(camera.intrinsicsMode.code);
            writer.writeUint8(camera.timeOffsetMode.code);
            writeStandardDeviations(writer, camera.mountPriorStandardDeviations);
            writer.writeDoubles(camera.intrinsicsPriorStandardDeviations);
            writer.writeDouble(camera.timeOffsetPriorStandardDeviationSeconds);
            writer.writeDouble(camera.noiseValues.captureTimeStandardDeviationSeconds);
            writer.writeDouble(camera.noiseValues.tagShiftStandardDeviationPixels);
        });
    }

    private static void writeReinit(WireFormatWriter writer, ReinitConfig reinit) {
        writer.writeRecord(() -> {
            writer.writeBool(reinit.isEnabled);
            writer.writeDoubles(new double[]{reinit.rewindBufferSeconds, reinit.candidateWindowSeconds, reinit.agreementDistanceMeters,
                    reinit.agreementAngleRadians});
            writer.writeInt32(reinit.minimumAgreeingCandidates);
            writer.writeDoubles(new double[]{reinit.maximumSingleTagAmbiguity, reinit.singleTagHeadingToleranceRadians,
                    reinit.maximumCandidateTagDistanceMeters, reinit.maximumCandidateReprojectionErrorPixels,
                    reinit.headingCorrectionMinimumAngleRadians, reinit.headingCorrectionMinimumSpanSeconds, reinit.cooldownSeconds,
                    reinit.positionStandardDeviationMeters, reinit.headingStandardDeviationRadians, reinit.contradictionSeconds});
        });
    }

    private static void writeTransform(WireFormatWriter writer, Transform3d transform) {
        writer.writePose(transform.getTranslation(), transform.getRotation());
    }

    private static void writeStandardDeviations(WireFormatWriter writer, PoseStandardDeviations standardDeviations) {
        writer.writeDoubles(new double[]{standardDeviations.x(), standardDeviations.y(), standardDeviations.z(), standardDeviations.roll(),
                standardDeviations.pitch(), standardDeviations.yaw()});
    }

    private static void writeTagFrame(WireFormatWriter writer, TagFrame frame) {
        writer.writeRecord(() -> {
            writer.writeInt32(frame.cameraID());
            writer.writeDouble(frame.captureTimeSeconds());
            writer.writeCount(frame.tags().size());
            for (TagObservation tag : frame.tags()) {
                writer.writeRecord(() -> {
                    writer.writeInt32(tag.tagID());
                    writer.writeDoubles(tag.cornersPixels());
                });
            }
            writer.writeBool(frame.robotToCamera() != null);
            if (frame.robotToCamera() != null)
                writeTransform(writer, frame.robotToCamera());
        });
    }

    private static void writePoseCandidate(WireFormatWriter writer, PoseCandidate candidate) {
        writer.writeRecord(() -> {
            writer.writeInt32(candidate.cameraID());
            writer.writeDouble(candidate.timeSeconds());
            writer.writePose(candidate.fieldToRobot().getTranslation(), candidate.fieldToRobot().getRotation());
            writer.writeDouble(candidate.ambiguity());
            writer.writeInt32(candidate.tagCount());
        });
    }

    private static WireFormatReader readEnvelope(byte[] message, int messageType) {
        if (message == null || message.length < ENVELOPE_SIZE + RECORD_LENGTH_SIZE)
            throw new WireFormatException("The message is too short");
        if ((message[0] & 0xFF) != messageType)
            throw new WireFormatException("The message is of another type");
        final int version = (message[1] & 0xFF) | ((message[2] & 0xFF) << 8);
        if (version != FORMAT_VERSION)
            throw new WireFormatException("The message has format version " + version + ", not " + FORMAT_VERSION);
        return new WireFormatReader(message, ENVELOPE_SIZE, message.length);
    }

    private static GTSAMLocalizerResult readResult(WireFormatReader reader) {
        final long cycleID = reader.readInt64(0);
        final boolean hasPose = reader.readBool(false);
        if (hasPose && reader.getRemainingSize() < DOUBLE_SIZE + POSE_SIZE)
            throw new WireFormatException("Pose fields are cut off");
        final double poseTimeSeconds = reader.readDouble(0);
        final Pose3d fieldToRobot = reader.readPose();
        final boolean hasCovariance = reader.readBool(false);
        final int covarianceElementCount = GTSAMLocalizerResult.COVARIANCE_SIZE * GTSAMLocalizerResult.COVARIANCE_SIZE;
        final int covarianceByteSize = covarianceElementCount * DOUBLE_SIZE;
        if (reader.getRemainingSize() < covarianceByteSize && (hasCovariance || reader.getRemainingSize() > 0))
            throw new WireFormatException("Covariance is cut off");
        final List<Double> covariance = readDoubles(reader, covarianceElementCount);
        final double covarianceAgeSeconds = reader.readDouble(0);
        final double fieldXStandardDeviationMeters = reader.readDouble(0);
        final double fieldYStandardDeviationMeters = reader.readDouble(0);
        final double headingStandardDeviationRadians = reader.readDouble(0);
        final Health health = readEnum(reader, Health.values(), value -> value.code, Health.LOST);
        final double secondsSinceLastAcceptedFrame = reader.readDouble(0);
        final boolean isFaulted = reader.readBool(false);
        final String faultMessage = reader.readString("");
        final int reportCount = reader.readCount(FRAME_REPORT_SIZE);
        final List<FrameReport> frameReports = new ArrayList<>(reportCount);
        for (int i = 0; i < reportCount; i++)
            frameReports.add(readFrameReport(reader.readRecord(true)));
        final int eventCount = reader.readCount(REINIT_EVENT_SIZE);
        final List<ReinitEvent> reinitEvents = new ArrayList<>(eventCount);
        for (int i = 0; i < eventCount; i++)
            reinitEvents.add(readReinitEvent(reader.readRecord(true)));
        final int reinitCount = reader.readInt32(0);
        final Optional<EstimationReport> estimationReport = reader.readBool(false) ? Optional.of(readEstimationReport(reader.readRecord(true)))
                : Optional.empty();
        final InputProblemCounts inputProblemCounts = readInputProblemCounts(reader.readRecord(false));
        final long variableCount = reader.readInt64(0);
        final long factorCount = reader.readInt64(0);
        if (variableCount < 0 || factorCount < 0)
            throw new WireFormatException("Variable or factor count exceeds signed 64-bit range");
        return new GTSAMLocalizerResult(cycleID, hasPose, poseTimeSeconds, fieldToRobot, hasCovariance, covariance, covarianceAgeSeconds,
                fieldXStandardDeviationMeters, fieldYStandardDeviationMeters, headingStandardDeviationRadians, health, secondsSinceLastAcceptedFrame,
                isFaulted, faultMessage, Collections.unmodifiableList(frameReports), Collections.unmodifiableList(reinitEvents), reinitCount,
                estimationReport, inputProblemCounts, variableCount, factorCount);
    }

    private static FrameReport readFrameReport(WireFormatReader reader) {
        final int cameraID = reader.readInt32(0);
        final double captureTimeSeconds = reader.readDouble(0);
        final FrameDecision decision = readEnum(reader, FrameDecision.values(), value -> value.code, FrameDecision.REJECTED_INVALID);
        final double chiSquare = reader.readDouble(0);
        final double chiSquareThreshold = reader.readDouble(0);
        final double rmsPixelError = reader.readDouble(0);
        final int tagCount = reader.readCount(INT32_SIZE);
        final List<Integer> tagIDs = new ArrayList<>(tagCount);
        for (int i = 0; i < tagCount; i++)
            tagIDs.add(reader.readInt32(0));
        return new FrameReport(cameraID, captureTimeSeconds, decision, chiSquare, chiSquareThreshold, rmsPixelError,
                Collections.unmodifiableList(tagIDs));
    }

    private static ReinitEvent readReinitEvent(WireFormatReader reader) {
        final double timeSeconds = reader.readDouble(0);
        final boolean wasRequested = reader.readBool(false);
        final boolean hadPreviousPose = reader.readBool(false);
        final Pose3d previousPose = reader.readPose();
        final Pose3d newPose = reader.readPose();
        final double distanceMeters = reader.readDouble(0);
        final double distanceStandardDeviations = reader.readDouble(0);
        final int agreeingCandidates = reader.readInt32(0);
        final int agreeingCameras = reader.readInt32(0);
        final int candidateCount = reader.readCount(POSE_CANDIDATE_SIZE);
        final List<PoseCandidate> candidates = new ArrayList<>(candidateCount);
        for (int i = 0; i < candidateCount; i++)
            candidates.add(readPoseCandidate(reader.readRecord(true)));
        final boolean isHeadingCorrected = reader.readBool(false);
        final int acceptedFrames = reader.readInt32(0);
        final int rejectedFrames = reader.readInt32(0);
        return new ReinitEvent(timeSeconds, wasRequested, hadPreviousPose, previousPose, newPose, distanceMeters, distanceStandardDeviations,
                agreeingCandidates, agreeingCameras, Collections.unmodifiableList(candidates), isHeadingCorrected, acceptedFrames, rejectedFrames);
    }

    private static PoseCandidate readPoseCandidate(WireFormatReader reader) {
        final int cameraID = reader.readInt32(0);
        final double timeSeconds = reader.readDouble(0);
        final Pose3d fieldToRobot = reader.readPose();
        final double ambiguity = reader.readDouble(0);
        final int tagCount = reader.readInt32(0);
        return new PoseCandidate(cameraID, timeSeconds, fieldToRobot, ambiguity, tagCount);
    }

    private static EstimationReport readEstimationReport(WireFormatReader reader) {
        final double timeSeconds = reader.readDouble(0);
        final int quantityCount = reader.readCount(QUANTITY_SIZE);
        final List<QuantityEstimate> quantities = new ArrayList<>(quantityCount);
        for (int i = 0; i < quantityCount; i++) {
            final WireFormatReader quantityReader = reader.readRecord(true);
            final QuantityKind kind = readEnum(quantityReader, QuantityKind.values(), value -> value.code, QuantityKind.TAG_POSE);
            final int id = quantityReader.readInt32(0);
            final List<Double> value = readCountedDoubles(quantityReader);
            final List<Double> startValue = readCountedDoubles(quantityReader);
            final List<Double> standardDeviations = readCountedDoubles(quantityReader);
            final List<Double> priorStandardDeviations = readCountedDoubles(quantityReader);
            final boolean isTightened = quantityReader.readBool(false);
            quantities.add(new QuantityEstimate(kind, id, value, startValue, standardDeviations, priorStandardDeviations, isTightened));
        }
        final int tagCount = reader.readCount(TAG_STATISTICS_SIZE);
        final SortedMap<Integer, TagObservationStatistics> tagStatistics = new TreeMap<>();
        for (int i = 0; i < tagCount; i++) {
            final WireFormatReader statisticsReader = reader.readRecord(true);
            final int tagID = statisticsReader.readInt32(0);
            final TagObservationStatistics statistics = new TagObservationStatistics(statisticsReader.readInt32(0), statisticsReader.readDouble(0),
                    statisticsReader.readDouble(0), statisticsReader.readDouble(0), statisticsReader.readDouble(0), statisticsReader.readDouble(0));
            if (tagStatistics.put(tagID, statistics) != null)
                throw new WireFormatException("A tag's statistics appear twice");
        }
        return new EstimationReport(timeSeconds, Collections.unmodifiableList(quantities), Collections.unmodifiableSortedMap(tagStatistics));
    }

    private static InputProblemCounts readInputProblemCounts(WireFormatReader reader) {
        return new InputProblemCounts(reader.readInt32(0), reader.readInt32(0), reader.readInt32(0), reader.readInt32(0), reader.readInt32(0),
                reader.readInt32(0), reader.readInt32(0));
    }

    private static List<Double> readDoubles(WireFormatReader reader, int count) {
        final List<Double> values = new ArrayList<>(count);
        for (int i = 0; i < count; i++)
            values.add(reader.readDouble(0));
        return Collections.unmodifiableList(values);
    }

    private static List<Double> readCountedDoubles(WireFormatReader reader) {
        return readDoubles(reader, reader.readCount(DOUBLE_SIZE));
    }

    /**
     * Reads an enum by its explicit code, never by its position, so reordering an enum cannot change the format.
     */
    private static <E extends Enum<E>> E readEnum(WireFormatReader reader, E[] values, ToIntFunction<E> getCode, E defaultValue) {
        final int code = reader.readUint8(getCode.applyAsInt(defaultValue));
        for (E value : values)
            if (getCode.applyAsInt(value) == code)
                return value;
        throw new WireFormatException("An enum code is unknown");
    }
}
