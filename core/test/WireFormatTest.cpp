#include "gtsamlocalizer/BatchFile.h"
#include "gtsamlocalizer/WireFormat.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <random>

using namespace gtsamlocalizer;

namespace {
    /**
     * Gives every field its own value, so a field written in the wrong place, or read into the wrong field, changes the bytes. Doubles are a
     * count plus a half and rotations are by 0 or 180 degrees about an axis, which every platform represents exactly, so the golden files are
     * the same everywhere.
     */
    class DistinctValues {
    public:
        double nextDouble() {
            return ++count + 0.5;
        }

        int nextInt() {
            return ++count;
        }

        gtsam::Pose3 nextPose() {
            static const gtsam::Rot3 ROTATIONS[] = {gtsam::Rot3(), gtsam::Rot3::Quaternion(0, 1, 0, 0), gtsam::Rot3::Quaternion(0, 0, 1, 0),
                                                    gtsam::Rot3::Quaternion(0, 0, 0, 1)};
            const gtsam::Rot3 rotation = ROTATIONS[++count % 4];
            const double x = nextDouble(), y = nextDouble(), z = nextDouble();
            return gtsam::Pose3(rotation, gtsam::Point3(x, y, z));
        }

        PoseStandardDeviations nextStandardDeviations() {
            PoseStandardDeviations standardDeviations;
            for (double *value : {&standardDeviations.x, &standardDeviations.y, &standardDeviations.z, &standardDeviations.roll,
                                  &standardDeviations.pitch, &standardDeviations.yaw})
                *value = nextDouble();
            return standardDeviations;
        }

        CameraModel::Intrinsics nextIntrinsics() {
            CameraModel::Intrinsics intrinsics;
            for (int i = 0; i < intrinsics.size(); i++)
                intrinsics(i) = nextDouble();
            return intrinsics;
        }

        std::vector<double> nextDoubles(int size) {
            std::vector<double> values;
            for (int i = 0; i < size; i++)
                values.push_back(nextDouble());
            return values;
        }

    private:
        int count = 0;
    };

    /**
     * @return a config whose every field differs from its default and from every other field, set field by field here rather than through the
     * format's own field lists, so a field the format forgets is caught
     */
    LocalizerConfig createDistinctConfig() {
        DistinctValues values;
        LocalizerConfig config;
        for (const int tagID : {3, 8}) {
            TagConfig tag;
            tag.fieldToTag = values.nextPose();
            tag.sizeMeters = values.nextDouble();
            config.tags[tagID] = tag;
        }
        config.tagEstimation.mode = EstimationMode::ESTIMATED;
        config.tagEstimation.gauge = TagGauge::REFERENCE_TAG;
        config.tagEstimation.referenceTagID = values.nextInt();
        config.tagEstimation.referenceTagHold = ReferenceTagHold::PLANAR_POSE;
        config.tagEstimation.priorPositionStandardDeviationMeters = values.nextDouble();
        config.tagEstimation.priorAngleStandardDeviationRadians = values.nextDouble();
        config.tagEstimation.referenceTagHoldStandardDeviation = values.nextDouble();
        config.odometryScale = values.nextDouble();
        config.odometryScaleMode = EstimationMode::ESTIMATED;
        config.odometryScalePriorStandardDeviation = values.nextDouble();
        for (const int cameraID : {0, 2}) {
            CameraConfig camera;
            camera.robotToCamera = values.nextPose();
            camera.intrinsics = values.nextIntrinsics();
            camera.pixelStandardDeviation = values.nextDouble();
            camera.timeOffsetSeconds = values.nextDouble();
            camera.mountMode = EstimationMode::ESTIMATED;
            camera.intrinsicsMode = cameraID == 0 ? EstimationMode::ESTIMATED : EstimationMode::FIXED;
            camera.timeOffsetMode = cameraID == 0 ? EstimationMode::FIXED : EstimationMode::ESTIMATED;
            camera.mountPriorStandardDeviations = values.nextStandardDeviations();
            camera.intrinsicsPriorStandardDeviations = values.nextIntrinsics();
            camera.timeOffsetPriorStandardDeviationSeconds = values.nextDouble();
            camera.captureTimeStandardDeviationSeconds = values.nextDouble();
            camera.tagShiftStandardDeviationPixels = values.nextDouble();
            config.cameras[cameraID] = camera;
        }
        config.fieldLengthMeters = values.nextDouble();
        config.fieldWidthMeters = values.nextDouble();
        config.poseKeyRateHertz = values.nextDouble();
        config.smootherLagSeconds = values.nextDouble();
        config.relinearizeSkip = values.nextInt();
        config.covarianceIntervalSeconds = values.nextDouble();
        config.estimationReportIntervalSeconds = values.nextDouble();
        config.estimationUpdateIntervalSeconds = values.nextDouble();
        config.huberThreshold = values.nextDouble();
        config.frameGateProbability = values.nextDouble();
        config.maximumFrameWaitSeconds = values.nextDouble();
        config.planarHeightStandardDeviationMeters = values.nextDouble();
        config.planarTiltStandardDeviationRadians = values.nextDouble();
        config.degradedAfterSeconds = values.nextDouble();
        config.lostAfterSeconds = values.nextDouble();
        config.maximumOdometryStepSeconds = values.nextDouble();
        config.maximumOdometryStepMeters = values.nextDouble();
        config.maximumOdometryStepRadians = values.nextDouble();
        config.maximumAbsolutePixel = values.nextDouble();
        config.maximumAbsoluteFieldCoordinateMeters = values.nextDouble();
        config.minimumStandardDeviation = values.nextDouble();
        config.maximumStandardDeviation = values.nextDouble();
        config.maximumOdometryGapSeconds = values.nextDouble();
        config.maximumSpeedMetersPerSecond = values.nextDouble();
        config.maximumAngularSpeedRadiansPerSecond = values.nextDouble();
        config.reinit.isEnabled = false;
        config.reinit.rewindBufferSeconds = values.nextDouble();
        config.reinit.candidateWindowSeconds = values.nextDouble();
        config.reinit.agreementDistanceMeters = values.nextDouble();
        config.reinit.agreementAngleRadians = values.nextDouble();
        config.reinit.minimumAgreeingCandidates = values.nextInt();
        config.reinit.maximumSingleTagAmbiguity = values.nextDouble();
        config.reinit.singleTagHeadingToleranceRadians = values.nextDouble();
        config.reinit.maximumCandidateTagDistanceMeters = values.nextDouble();
        config.reinit.maximumCandidateReprojectionErrorPixels = values.nextDouble();
        config.reinit.headingCorrectionMinimumAngleRadians = values.nextDouble();
        config.reinit.headingCorrectionMinimumSpanSeconds = values.nextDouble();
        config.reinit.cooldownSeconds = values.nextDouble();
        config.reinit.positionStandardDeviationMeters = values.nextDouble();
        config.reinit.headingStandardDeviationRadians = values.nextDouble();
        config.reinit.contradictionSeconds = values.nextDouble();
        for (int i = 0; i < 2; i++) {
            SwerveModuleLocation location;
            location.xMeters = values.nextDouble();
            location.yMeters = values.nextDouble();
            config.swerveModuleLocations.push_back(location);
        }
        config.gyroTilt.isEnabled = true;
        config.gyroTilt.heightStandardDeviationMeters = values.nextDouble();
        config.gyroTilt.tiltStandardDeviationRadians = values.nextDouble();
        return config;
    }

    PoseCandidate createDistinctCandidate(DistinctValues &values) {
        PoseCandidate candidate;
        candidate.cameraID = values.nextInt();
        candidate.timeSeconds = values.nextDouble();
        candidate.fieldToRobot = values.nextPose();
        candidate.ambiguity = values.nextDouble();
        candidate.tagCount = values.nextInt();
        return candidate;
    }

    CycleBatch createDistinctBatch() {
        DistinctValues values;
        CycleBatch batch;
        batch.cycleID = 1234567890123LL;
        batch.cycleTimeSeconds = values.nextDouble();
        for (int i = 0; i < 2; i++) {
            OdometryStep step;
            step.startTimeSeconds = values.nextDouble();
            step.endTimeSeconds = values.nextDouble();
            step.motion = values.nextPose();
            step.standardDeviations = values.nextStandardDeviations();
            step.wheelYawChangeRadians = values.nextDouble();
            step.kinematicResidualMeters = values.nextDouble();
            step.isCollisionDetected = i == 0;
            step.isGyroJump = i == 1;
            step.gyroYawChangeRadians = values.nextDouble();
            // Only the first step has module readings, so the golden file holds a step with them and a step without.
            for (int module = 0; module < (i == 0 ? 2 : 0); module++) {
                SwerveModuleReading reading;
                reading.driveDistanceChangeMeters = values.nextDouble();
                reading.startSteeringAngleRadians = values.nextDouble();
                reading.endSteeringAngleRadians = values.nextDouble();
                step.moduleReadings.push_back(reading);
            }
            step.gyroRollRadians = values.nextDouble();
            step.gyroPitchRadians = values.nextDouble();
            batch.odometry.push_back(step);
        }
        PoseReset reset;
        reset.timeSeconds = values.nextDouble();
        reset.fieldToRobot = values.nextPose();
        reset.standardDeviations = values.nextStandardDeviations();
        batch.resets.push_back(reset);
        for (int i = 0; i < 2; i++) {
            TagFrame frame;
            frame.cameraID = values.nextInt();
            frame.captureTimeSeconds = values.nextDouble();
            for (int j = 0; j < 2; j++) {
                TagObservation tag;
                tag.tagID = values.nextInt();
                for (double &corner : tag.cornersPixels)
                    corner = values.nextDouble();
                frame.tags.push_back(tag);
            }
            if (i == 1)
                frame.robotToCamera = values.nextPose();
            batch.tagFrames.push_back(frame);
        }
        batch.poseCandidates = {createDistinctCandidate(values), createDistinctCandidate(values)};
        batch.shouldReinit = true;
        batch.shouldFreezeMap = false;
        return batch;
    }

    CycleResult createDistinctResult() {
        DistinctValues values;
        CycleResult result;
        result.cycleID = -987654321098LL;
        result.hasPose = true;
        result.poseTimeSeconds = values.nextDouble();
        result.fieldToRobot = values.nextPose();
        result.hasCovariance = false;
        for (int row = 0; row < 6; row++)
            for (int column = 0; column < 6; column++)
                result.covariance(row, column) = values.nextDouble();
        result.covarianceAgeSeconds = values.nextDouble();
        result.fieldXStandardDeviationMeters = values.nextDouble();
        result.fieldYStandardDeviationMeters = values.nextDouble();
        result.headingStandardDeviationRadians = values.nextDouble();
        result.health = Health::DEGRADED;
        result.secondsSinceLastAcceptedFrame = values.nextDouble();
        result.isFaulted = true;
        result.faultMessage = "A fault, with UTF-8: \xC3\xA9";
        for (const FrameDecision decision : {FrameDecision::REJECTED_OUT_OF_VIEW, FrameDecision::ACCEPTED}) {
            FrameReport report;
            report.cameraID = values.nextInt();
            report.captureTimeSeconds = values.nextDouble();
            report.decision = decision;
            report.chiSquare = values.nextDouble();
            report.chiSquareThreshold = values.nextDouble();
            report.rmsPixelError = values.nextDouble();
            report.tagIDs = {values.nextInt(), values.nextInt()};
            result.frameReports.push_back(report);
        }
        ReinitEvent event;
        event.timeSeconds = values.nextDouble();
        event.wasRequested = true;
        event.hadPreviousPose = false;
        event.previousPose = values.nextPose();
        event.newPose = values.nextPose();
        event.distanceMeters = values.nextDouble();
        event.distanceStandardDeviations = values.nextDouble();
        event.agreeingCandidates = values.nextInt();
        event.agreeingCameras = values.nextInt();
        event.candidates = {createDistinctCandidate(values), createDistinctCandidate(values)};
        event.isHeadingCorrected = true;
        event.acceptedFramesSincePreviousReinit = values.nextInt();
        event.rejectedFramesSincePreviousReinit = values.nextInt();
        result.reinitEvents.push_back(event);
        result.reinitCount = values.nextInt();
        EstimationReport report;
        report.timeSeconds = values.nextDouble();
        for (const QuantityKind kind : {QuantityKind::CAMERA_INTRINSICS, QuantityKind::ODOMETRY_SCALE}) {
            QuantityEstimate quantity;
            quantity.kind = kind;
            quantity.id = values.nextInt();
            quantity.value = values.nextDoubles(3);
            quantity.startValue = values.nextDoubles(2);
            quantity.standardDeviations = values.nextDoubles(4);
            quantity.priorStandardDeviations = values.nextDoubles(1);
            quantity.isTightened = kind == QuantityKind::ODOMETRY_SCALE;
            report.quantities.push_back(quantity);
        }
        for (const int tagID : {4, 9}) {
            TagObservationStatistics statistics;
            statistics.frameCount = values.nextInt();
            statistics.minimumDistanceMeters = values.nextDouble();
            statistics.maximumDistanceMeters = values.nextDouble();
            statistics.minimumViewAngleRadians = values.nextDouble();
            statistics.maximumViewAngleRadians = values.nextDouble();
            statistics.rmsPixelError = values.nextDouble();
            report.tagStatistics[tagID] = statistics;
        }
        result.estimationReport = report;
        result.inputProblemCounts.odometry = values.nextInt();
        result.inputProblemCounts.resets = values.nextInt();
        result.inputProblemCounts.tagFrames = values.nextInt();
        result.inputProblemCounts.poseCandidates = values.nextInt();
        result.inputProblemCounts.unknownTags = values.nextInt();
        result.inputProblemCounts.odometryGaps = values.nextInt();
        result.inputProblemCounts.odometryTimeJumps = values.nextInt();
        result.variableCount = 5000000001ULL;
        result.factorCount = 7;
        return result;
    }

    struct EncodedMessage {
        const char *name;
        std::vector<uint8_t> bytes;
        /** Decodes and encodes again, or gives nothing if decoding fails. */
        std::optional<std::vector<uint8_t>> (*reencode)(const std::vector<uint8_t> &bytes);
    };

    template<typename Decode, typename Encode>
    std::optional<std::vector<uint8_t>> reencodeWith(const std::vector<uint8_t> &bytes, Decode decode, Encode encode) {
        std::string errorMessage;
        const auto decoded = decode(bytes.data(), bytes.size(), errorMessage);
        if (!decoded.has_value())
            return std::nullopt;
        return encode(decoded.value());
    }

    std::vector<EncodedMessage> createDistinctMessages() {
        return {
                {"config", WireFormat::encodeConfig(createDistinctConfig()), [](const std::vector<uint8_t> &bytes) {
                    return reencodeWith(bytes, WireFormat::decodeConfig, WireFormat::encodeConfig);
                }},
                // The Java side's default config must encode to the same bytes, so its defaults match the core's.
                {"default-config", WireFormat::encodeConfig(LocalizerConfig()), [](const std::vector<uint8_t> &bytes) {
                    return reencodeWith(bytes, WireFormat::decodeConfig, WireFormat::encodeConfig);
                }},
                {"map", WireFormat::encodeMap("GTSAMLocalizer map\nversion 1\n"), [](const std::vector<uint8_t> &bytes) {
                    return reencodeWith(bytes, WireFormat::decodeMap, WireFormat::encodeMap);
                }},
                {"batch", WireFormat::encodeBatch(createDistinctBatch()), [](const std::vector<uint8_t> &bytes) {
                    return reencodeWith(bytes, WireFormat::decodeBatch, WireFormat::encodeBatch);
                }},
                {"result", WireFormat::encodeResult(createDistinctResult()), [](const std::vector<uint8_t> &bytes) {
                    return reencodeWith(bytes, WireFormat::decodeResult, WireFormat::encodeResult);
                }}
        };
    }

    std::string getTestDataPath(const std::string &fileName) {
        const char *overridingDirectory = std::getenv("GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY");
        const std::string directory = overridingDirectory != nullptr && *overridingDirectory != '\0' ? overridingDirectory
                                                                                                      : GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY;
        return directory + "/" + fileName;
    }

    std::vector<uint8_t> readFile(const std::string &path) {
        std::ifstream file(path, std::ios::binary);
        return std::vector<uint8_t>(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    }

    void writeDouble(std::vector<uint8_t> &bytes, size_t offset, double value) {
        uint64_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        for (size_t i = 0; i < sizeof(bits); i++)
            bytes[offset + i] = static_cast<uint8_t>(bits >> (8 * i));
    }

    void writeUint32(std::vector<uint8_t> &bytes, size_t offset, uint32_t value) {
        for (size_t i = 0; i < 4; i++)
            bytes[offset + i] = static_cast<uint8_t>(value >> (8 * i));
    }

    uint32_t readUint32(const std::vector<uint8_t> &bytes, size_t offset) {
        uint32_t value = 0;
        for (size_t i = 0; i < 4; i++)
            value |= static_cast<uint32_t>(bytes[offset + i]) << (8 * i);
        return value;
    }

    /** Where a message's record starts: after its type and format version. */
    constexpr size_t ROOT_RECORD_OFFSET = 3;
    /** The reinitialization settings' record before contradictionSeconds, with its length: a boolean, an integer and 13 doubles. */
    constexpr size_t OLDER_REINIT_RECORD_SIZE = 4 + 1 + 4 + 13 * 8;
    /** The gyro tilt's record at the end of a config: its length, a boolean and two doubles. */
    constexpr int GYRO_TILT_RECORD_SIZE = 4 + 1 + 2 * 8;
    /** The bytes of a record's length, which come before its fields. */
    constexpr size_t RECORD_LENGTH_SIZE = 4;

    /**
     * Cuts a record short, as a writer that stopped inside one of its fields would leave it.
     *
     * @param bytes         the message
     * @param recordOffsets where the lengths of the nested records are, from the root record to the record to cut
     * @param keptSize      how many bytes of the cut record's fields to keep
     * @return the message without the rest of the record, with the length of every record on the way shortened to match
     */
    std::vector<uint8_t> cutRecord(std::vector<uint8_t> bytes, const std::vector<size_t> &recordOffsets, size_t keptSize) {
        const size_t fieldsOffset = recordOffsets.back() + RECORD_LENGTH_SIZE;
        const size_t removedSize = readUint32(bytes, recordOffsets.back()) - keptSize;
        bytes.erase(bytes.begin() + static_cast<std::ptrdiff_t>(fieldsOffset + keptSize),
                    bytes.begin() + static_cast<std::ptrdiff_t>(fieldsOffset + keptSize + removedSize));
        for (const size_t recordOffset : recordOffsets)
            writeUint32(bytes, recordOffset, readUint32(bytes, recordOffset) - static_cast<uint32_t>(removedSize));
        return bytes;
    }

    bool isMapTextAccepted(const std::string &text) {
        const std::vector<uint8_t> message = WireFormat::encodeMap(text);
        std::string errorMessage;
        return WireFormat::decodeMap(message.data(), message.size(), errorMessage).has_value();
    }
}

/**
 * Every field reads back into its own place: encoding what was decoded gives the same bytes, and every field has its own value.
 */
TEST(WireFormatTest, everyFieldReadsBack) {
    for (const EncodedMessage &message : createDistinctMessages()) {
        const std::optional<std::vector<uint8_t>> reencoded = message.reencode(message.bytes);
        ASSERT_TRUE(reencoded.has_value()) << message.name;
        EXPECT_EQ(message.bytes, reencoded.value()) << message.name;
    }
}

/**
 * The format is fixed by golden files, which the Java tests check too: a change to how anything is written fails here, and needs either a
 * new format version or appended fields only. Set GTSAMLOCALIZER_WRITE_GOLDEN_FILES to write the files from the current format.
 */
TEST(WireFormatTest, bytesMatchTheGoldenFiles) {
    const bool shouldWriteGoldenFiles = std::getenv("GTSAMLOCALIZER_WRITE_GOLDEN_FILES") != nullptr;
    for (const EncodedMessage &message : createDistinctMessages()) {
        const std::string path = getTestDataPath(std::string("wireformat/") + message.name + ".bin");
        if (shouldWriteGoldenFiles) {
            std::ofstream file(path, std::ios::binary);
            file.write(reinterpret_cast<const char *>(message.bytes.data()), static_cast<std::streamsize>(message.bytes.size()));
        }
        EXPECT_EQ(message.bytes, readFile(path)) << path;
    }
}

TEST(WireFormatTest, generalRotationsReadBackWithinRounding) {
    CycleBatch batch;
    PoseReset reset;
    reset.fieldToRobot = gtsam::Pose3(gtsam::Rot3::Ypr(2.9, -0.4, 1.1), gtsam::Point3(1.25, -3.5, 0.125));
    batch.resets.push_back(reset);
    std::string errorMessage;
    const std::vector<uint8_t> bytes = WireFormat::encodeBatch(batch);

    const std::optional<CycleBatch> decoded = WireFormat::decodeBatch(bytes.data(), bytes.size(), errorMessage);

    ASSERT_TRUE(decoded.has_value()) << errorMessage;
    EXPECT_TRUE(reset.fieldToRobot.equals(decoded->resets.front().fieldToRobot, 1e-15));
}

/**
 * A message cut off anywhere is refused, never read past its end.
 */
TEST(WireFormatTest, everyCutOffMessageIsRefused) {
    for (const EncodedMessage &message : createDistinctMessages()) {
        for (size_t size = 0; size < message.bytes.size(); size++) {
            const std::vector<uint8_t> cutOff(message.bytes.begin(), message.bytes.begin() + static_cast<std::ptrdiff_t>(size));
            EXPECT_FALSE(message.reencode(cutOff).has_value()) << message.name << " cut to " << size << " bytes";
        }
    }
}

/**
 * Random damage never crashes the decoder or makes it read out of bounds (the AddressSanitizer run checks the second part). Some damaged
 * messages still decode, since a changed number is still a number.
 */
TEST(WireFormatTest, damagedBytesNeverCrash) {
    std::mt19937 random(5990);
    for (const EncodedMessage &message : createDistinctMessages()) {
        for (int trial = 0; trial < 3000; trial++) {
            std::vector<uint8_t> damaged = message.bytes;
            const int damageCount = 1 + static_cast<int>(random() % 4);
            for (int i = 0; i < damageCount; i++)
                damaged[random() % damaged.size()] = static_cast<uint8_t>(random());
            message.reencode(damaged);
        }
    }
}

/**
 * A record whose own length ends in the middle of a field is corrupt, not an older writer's record, so it is refused. Here the result's last
 * field, the factor count, keeps 5 of its 8 bytes.
 */
TEST(WireFormatTest, fieldCutByItsRecordIsRefused) {
    const std::vector<uint8_t> original = WireFormat::encodeResult(createDistinctResult());
    std::vector<uint8_t> cut(original.begin(), original.end() - 3);
    writeUint32(cut, ROOT_RECORD_OFFSET, readUint32(original, ROOT_RECORD_OFFSET) - 3);
    std::string errorMessage;

    EXPECT_FALSE(WireFormat::decodeResult(cut.data(), cut.size(), errorMessage).has_value());
    EXPECT_FALSE(errorMessage.empty());
}

/**
 * Every writer writes all of an element's version 1 fields, so a list of empty records is corrupt. Refusing it bounds what decoding
 * allocates: a thousand empty frame records would otherwise become a thousand frames, each far larger than its 4 bytes.
 */
TEST(WireFormatTest, listOfEmptyRecordsIsRefused) {
    std::vector<uint8_t> bytes = WireFormat::encodeBatch(CycleBatch());
    // The frame count follows the root record's length, the cycle ID, the cycle time, and the odometry and reset counts.
    const size_t frameCountOffset = ROOT_RECORD_OFFSET + 4 + 8 + 8 + 4 + 4;
    const uint32_t emptyRecordCount = 1000;
    writeUint32(bytes, frameCountOffset, emptyRecordCount);
    bytes.insert(bytes.begin() + static_cast<std::ptrdiff_t>(frameCountOffset + 4), emptyRecordCount * 4, 0);
    writeUint32(bytes, ROOT_RECORD_OFFSET, static_cast<uint32_t>(bytes.size() - ROOT_RECORD_OFFSET - 4));
    std::string errorMessage;

    EXPECT_FALSE(WireFormat::decodeBatch(bytes.data(), bytes.size(), errorMessage).has_value());
}

TEST(WireFormatTest, countLargerThanTheMessageIsRefused) {
    std::vector<uint8_t> bytes = WireFormat::encodeBatch(createDistinctBatch());
    // The odometry count follows the root record's length, the cycle ID and the cycle time.
    const size_t odometryCountOffset = ROOT_RECORD_OFFSET + 4 + 8 + 8;
    ASSERT_EQ(2u, readUint32(bytes, odometryCountOffset));
    writeUint32(bytes, odometryCountOffset, std::numeric_limits<uint32_t>::max());
    std::string errorMessage;

    EXPECT_FALSE(WireFormat::decodeBatch(bytes.data(), bytes.size(), errorMessage).has_value());
    EXPECT_FALSE(errorMessage.empty());
}

TEST(WireFormatTest, wrongTypeVersionOrTrailingBytesAreRefused) {
    const std::vector<uint8_t> batch = WireFormat::encodeBatch(createDistinctBatch());
    std::string errorMessage;
    EXPECT_FALSE(WireFormat::decodeResult(batch.data(), batch.size(), errorMessage).has_value());

    std::vector<uint8_t> newerVersion = batch;
    newerVersion[1] = static_cast<uint8_t>(WireFormat::FORMAT_VERSION + 1);
    EXPECT_FALSE(WireFormat::decodeBatch(newerVersion.data(), newerVersion.size(), errorMessage).has_value());
    EXPECT_FALSE(WireFormat::readMessageType(newerVersion.data(), newerVersion.size()).has_value());

    std::vector<uint8_t> trailing = batch;
    trailing.push_back(0);
    EXPECT_FALSE(WireFormat::decodeBatch(trailing.data(), trailing.size(), errorMessage).has_value());

    EXPECT_EQ(WireFormat::MessageType::BATCH, WireFormat::readMessageType(batch.data(), batch.size()));
}

/**
 * Fields a newer writer appends at the end of a record are skipped, so old code reads new logs.
 */
TEST(WireFormatTest, fieldsAppendedByANewerWriterAreSkipped) {
    const std::vector<uint8_t> original = WireFormat::encodeConfig(createDistinctConfig());
    std::vector<uint8_t> newer = original;
    newer.insert(newer.end(), {1, 2, 3, 4, 5});
    writeUint32(newer, ROOT_RECORD_OFFSET, readUint32(original, ROOT_RECORD_OFFSET) + 5);
    std::string errorMessage;

    const std::optional<LocalizerConfig> decoded = WireFormat::decodeConfig(newer.data(), newer.size(), errorMessage);

    ASSERT_TRUE(decoded.has_value()) << errorMessage;
    EXPECT_EQ(original, WireFormat::encodeConfig(decoded.value()));
}

/**
 * Fields an older writer did not write get their defaults, so new code reads old logs. Here the config's last two fields, the reinit
 * settings and the swerve module locations, are missing.
 */
TEST(WireFormatTest, fieldsAnOlderWriterDidNotWriteGetTheirDefaults) {
    const LocalizerConfig config = createDistinctConfig();
    const std::vector<uint8_t> original = WireFormat::encodeConfig(config);
    // The reinit record, which has gained a double, the module locations: their count and two doubles each, and the gyro tilt's record.
    const size_t reinitRecordSize = OLDER_REINIT_RECORD_SIZE + 8;
    const size_t moduleLocationsSize = 4 + config.swerveModuleLocations.size() * 2 * 8;
    const size_t missingSize = reinitRecordSize + moduleLocationsSize + GYRO_TILT_RECORD_SIZE;
    std::vector<uint8_t> older(original.begin(), original.end() - static_cast<std::ptrdiff_t>(missingSize));
    writeUint32(older, ROOT_RECORD_OFFSET, readUint32(original, ROOT_RECORD_OFFSET) - static_cast<uint32_t>(missingSize));
    std::string errorMessage;

    const std::optional<LocalizerConfig> decoded = WireFormat::decodeConfig(older.data(), older.size(), errorMessage);

    ASSERT_TRUE(decoded.has_value()) << errorMessage;
    LocalizerConfig expected = config;
    expected.reinit = LocalizerConfig::Reinit();
    expected.swerveModuleLocations.clear();
    expected.reinit.contradictionSeconds = std::numeric_limits<double>::infinity();
    expected.gyroTilt = LocalizerConfig::GyroTilt();
    expected.gyroTilt.isEnabled = false;
    EXPECT_EQ(WireFormat::encodeConfig(expected), WireFormat::encodeConfig(decoded.value()));
}

/**
 * Odometry steps from a writer before the quality signals and the raw readings, as in older batch files, read with both unknown.
 */
TEST(WireFormatTest, odometryStepsWithoutQualitySignalsReadAsUnknown) {
    CycleBatch batch;
    OdometryStep step;
    step.wheelYawChangeRadians = 0.5;
    step.kinematicResidualMeters = 0.25;
    step.isCollisionDetected = true;
    step.isGyroJump = true;
    step.gyroRollRadians = 0.25;
    step.gyroPitchRadians = 0.5;
    step.gyroYawChangeRadians = 0.75;
    step.moduleReadings.assign(4, SwerveModuleReading{0.5, 0.25, 0.125});
    batch.odometry.push_back(step);
    const std::vector<uint8_t> original = WireFormat::encodeBatch(batch);
    // The step's record length follows the root record's length, the cycle ID, the cycle time and the odometry count. The record ends with
    // the quality signals, two doubles and two booleans, then the raw readings: the gyro's double, the module count and three doubles
    // per module, and last the gyro's roll and pitch.
    const size_t stepRecordOffset = ROOT_RECORD_OFFSET + 4 + 8 + 8 + 4;
    const size_t qualitySignalsSize = 2 * 8 + 2 + 8 + 4 + step.moduleReadings.size() * 3 * 8 + 2 * 8;
    const size_t stepEnd = stepRecordOffset + 4 + readUint32(original, stepRecordOffset);
    std::vector<uint8_t> older(original.begin(), original.begin() + static_cast<std::ptrdiff_t>(stepEnd - qualitySignalsSize));
    older.insert(older.end(), original.begin() + static_cast<std::ptrdiff_t>(stepEnd), original.end());
    writeUint32(older, stepRecordOffset, readUint32(original, stepRecordOffset) - static_cast<uint32_t>(qualitySignalsSize));
    writeUint32(older, ROOT_RECORD_OFFSET, readUint32(original, ROOT_RECORD_OFFSET) - static_cast<uint32_t>(qualitySignalsSize));
    std::string errorMessage;

    const std::optional<CycleBatch> decoded = WireFormat::decodeBatch(older.data(), older.size(), errorMessage);

    ASSERT_TRUE(decoded.has_value()) << errorMessage;
    ASSERT_EQ(1u, decoded->odometry.size());
    EXPECT_TRUE(std::isnan(decoded->odometry.front().wheelYawChangeRadians));
    EXPECT_TRUE(std::isnan(decoded->odometry.front().kinematicResidualMeters));
    EXPECT_FALSE(decoded->odometry.front().isCollisionDetected);
    EXPECT_FALSE(decoded->odometry.front().isGyroJump);
    EXPECT_TRUE(std::isnan(decoded->odometry.front().gyroYawChangeRadians));
    EXPECT_TRUE(decoded->odometry.front().moduleReadings.empty());
    EXPECT_TRUE(std::isnan(decoded->odometry.front().gyroRollRadians));
    EXPECT_TRUE(std::isnan(decoded->odometry.front().gyroPitchRadians));
}

/**
 * A step written before the raw readings, with its quality signals, keeps the signals and reads the readings as unknown.
 */
TEST(WireFormatTest, odometryStepsWithoutRawReadingsKeepTheirQualitySignals) {
    CycleBatch batch;
    OdometryStep step;
    step.wheelYawChangeRadians = 0.5;
    step.kinematicResidualMeters = 0.25;
    step.isGyroJump = true;
    step.gyroYawChangeRadians = 0.75;
    step.moduleReadings.assign(4, SwerveModuleReading{0.5, 0.25, 0.125});
    batch.odometry.push_back(step);
    const std::vector<uint8_t> original = WireFormat::encodeBatch(batch);
    const size_t stepRecordOffset = ROOT_RECORD_OFFSET + 4 + 8 + 8 + 4;
    const size_t rawReadingsSize = 8 + 4 + step.moduleReadings.size() * 3 * 8 + 2 * 8;
    const size_t stepEnd = stepRecordOffset + 4 + readUint32(original, stepRecordOffset);
    std::vector<uint8_t> older(original.begin(), original.begin() + static_cast<std::ptrdiff_t>(stepEnd - rawReadingsSize));
    older.insert(older.end(), original.begin() + static_cast<std::ptrdiff_t>(stepEnd), original.end());
    writeUint32(older, stepRecordOffset, readUint32(original, stepRecordOffset) - static_cast<uint32_t>(rawReadingsSize));
    writeUint32(older, ROOT_RECORD_OFFSET, readUint32(original, ROOT_RECORD_OFFSET) - static_cast<uint32_t>(rawReadingsSize));
    std::string errorMessage;

    const std::optional<CycleBatch> decoded = WireFormat::decodeBatch(older.data(), older.size(), errorMessage);

    ASSERT_TRUE(decoded.has_value()) << errorMessage;
    ASSERT_EQ(1u, decoded->odometry.size());
    EXPECT_EQ(0.5, decoded->odometry.front().wheelYawChangeRadians);
    EXPECT_EQ(0.25, decoded->odometry.front().kinematicResidualMeters);
    EXPECT_TRUE(decoded->odometry.front().isGyroJump);
    EXPECT_TRUE(std::isnan(decoded->odometry.front().gyroYawChangeRadians));
    EXPECT_TRUE(decoded->odometry.front().moduleReadings.empty());
}

/**
 * The batch and config golden files as they were before steps carried raw readings and the config carried the swerve module locations
 * are kept, and still read: every value they hold is where it was, and what they do not hold is unknown.
 */
TEST(WireFormatTest, filesWrittenBeforeTheRawReadingsStillRead) {
    const std::vector<uint8_t> olderBatch = readFile(getTestDataPath("wireformat/batch-without-raw-readings.bin"));
    const std::vector<uint8_t> olderConfig = readFile(getTestDataPath("wireformat/config-without-module-locations.bin"));
    std::string errorMessage;

    const std::optional<CycleBatch> batch = WireFormat::decodeBatch(olderBatch.data(), olderBatch.size(), errorMessage);
    ASSERT_TRUE(batch.has_value()) << errorMessage;
    const std::optional<LocalizerConfig> config = WireFormat::decodeConfig(olderConfig.data(), olderConfig.size(), errorMessage);
    ASSERT_TRUE(config.has_value()) << errorMessage;

    EXPECT_EQ(1234567890123LL, batch->cycleID);
    ASSERT_EQ(2u, batch->odometry.size());
    // The older file's values count up by one from the cycle time's 1.5, a pose taking four counts.
    EXPECT_EQ(2.5, batch->odometry[0].startTimeSeconds);
    EXPECT_EQ(14.5, batch->odometry[0].wheelYawChangeRadians);
    EXPECT_EQ(15.5, batch->odometry[0].kinematicResidualMeters);
    EXPECT_TRUE(batch->odometry[0].isCollisionDetected);
    EXPECT_EQ(16.5, batch->odometry[1].startTimeSeconds);
    EXPECT_TRUE(batch->odometry[1].isGyroJump);
    for (const OdometryStep &step : batch->odometry) {
        EXPECT_TRUE(std::isnan(step.gyroYawChangeRadians));
        EXPECT_TRUE(step.moduleReadings.empty());
        EXPECT_TRUE(std::isnan(step.gyroRollRadians));
        EXPECT_TRUE(std::isnan(step.gyroPitchRadians));
    }
    EXPECT_EQ(1u, batch->resets.size());
    EXPECT_EQ(2u, batch->tagFrames.size());
    EXPECT_EQ(2u, batch->poseCandidates.size());
    EXPECT_TRUE(batch->shouldReinit);

    EXPECT_TRUE(config->swerveModuleLocations.empty());
    EXPECT_FALSE(config->gyroTilt.isEnabled);
    EXPECT_EQ(std::numeric_limits<double>::infinity(), config->reinit.contradictionSeconds);
    // Encoding it again gives the older bytes, the setting added since at the end of the reinitialization's record, which the older file ends
    // with, an empty list of module locations, the gyro tilt's record at its defaults, and a tag shift of zero at the end of
    // each camera's record: nothing else moved. The cameras are followed by an integer, the config's 24 plain numbers and the reinitialization's record.
    std::vector<uint8_t> expectedConfig = olderConfig;
    LocalizerConfig oneCamera;
    oneCamera.cameras[0] = CameraConfig();
    const size_t olderCameraSize = WireFormat::encodeConfig(oneCamera).size() - WireFormat::encodeConfig(LocalizerConfig()).size() - 8;
    size_t cameraEnd = olderConfig.size() - OLDER_REINIT_RECORD_SIZE - 24 * 8 - 4;
    for (size_t camera = 0; camera < config->cameras.size(); camera++) {
        const size_t cameraOffset = cameraEnd - olderCameraSize;
        ASSERT_EQ(olderCameraSize - RECORD_LENGTH_SIZE, readUint32(olderConfig, cameraOffset));
        writeUint32(expectedConfig, cameraOffset, static_cast<uint32_t>(olderCameraSize - RECORD_LENGTH_SIZE + 8));
        expectedConfig.insert(expectedConfig.begin() + static_cast<std::ptrdiff_t>(cameraEnd), 8, 0);
        cameraEnd = cameraOffset;
    }
    const size_t tagShiftsSize = 8 * config->cameras.size();
    // The last bytes of a default config without the later settings are the same: the contradiction's double, the empty list's count and the tilt's record.
    LocalizerConfig withoutLaterSettings;
    withoutLaterSettings.gyroTilt.isEnabled = false;
    withoutLaterSettings.reinit.contradictionSeconds = std::numeric_limits<double>::infinity();
    const std::vector<uint8_t> defaultConfig = WireFormat::encodeConfig(withoutLaterSettings);
    const size_t addedSize = 8 + 4 + GYRO_TILT_RECORD_SIZE;
    expectedConfig.insert(expectedConfig.end(), defaultConfig.end() - static_cast<std::ptrdiff_t>(addedSize), defaultConfig.end());
    const size_t reinitRecordOffset = olderConfig.size() - OLDER_REINIT_RECORD_SIZE;
    writeUint32(expectedConfig, reinitRecordOffset + tagShiftsSize, readUint32(olderConfig, reinitRecordOffset) + 8);
    writeUint32(expectedConfig, ROOT_RECORD_OFFSET, static_cast<uint32_t>(readUint32(olderConfig, ROOT_RECORD_OFFSET) + addedSize + tagShiftsSize));
    EXPECT_EQ(expectedConfig, WireFormat::encodeConfig(config.value()));
}

/**
 * Validating inputs is the core's job, so the format passes NaN and infinity through, and reads a rotation without normalizing it, which
 * leaves a quaternion that is not a unit quaternion as a matrix the core's check rejects.
 */
TEST(WireFormatTest, invalidValuesPassThroughForTheCoreToReject) {
    CycleBatch batch;
    OdometryStep step;
    step.motion = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(std::numeric_limits<double>::quiet_NaN(), 0, 0));
    step.standardDeviations.yaw = std::numeric_limits<double>::infinity();
    batch.odometry.push_back(step);
    std::vector<uint8_t> bytes = WireFormat::encodeBatch(batch);
    // The step's quaternion w follows the root record's length, the cycle ID, the cycle time, the odometry count, the step record's length,
    // its two times and its translation.
    const size_t quaternionWOffset = ROOT_RECORD_OFFSET + 4 + 8 + 8 + 4 + 4 + 8 + 8 + 3 * 8;
    writeDouble(bytes, quaternionWOffset, 2.0);
    std::string errorMessage;

    const std::optional<CycleBatch> decoded = WireFormat::decodeBatch(bytes.data(), bytes.size(), errorMessage);

    ASSERT_TRUE(decoded.has_value()) << errorMessage;
    const OdometryStep &decodedStep = decoded->odometry.front();
    EXPECT_TRUE(std::isnan(decodedStep.motion.x()));
    EXPECT_TRUE(std::isinf(decodedStep.standardDeviations.yaw));
    const gtsam::Matrix3 rotation = decodedStep.motion.rotation().matrix();
    EXPECT_GT((rotation.transpose() * rotation - gtsam::Matrix3::Identity()).cwiseAbs().maxCoeff(), 1.0);
}

TEST(BatchFileTest, entriesReadBackAndACutOffLastEntryIsDropped) {
    const std::vector<uint8_t> config = WireFormat::encodeConfig(LocalizerConfig());
    const std::vector<uint8_t> batch = WireFormat::encodeBatch(createDistinctBatch());
    std::vector<uint8_t> file = BatchFile::encodeHeader("1.2.3");
    for (const std::vector<uint8_t> *message : {&config, &batch}) {
        const std::vector<uint8_t> entry = BatchFile::encodeEntry(*message);
        file.insert(file.end(), entry.begin(), entry.end());
    }
    std::string errorMessage;

    const std::optional<BatchFile::Contents> contents = BatchFile::decode(file.data(), file.size(), errorMessage);
    const std::optional<BatchFile::Contents> cutOffContents = BatchFile::decode(file.data(), file.size() - 1, errorMessage);

    ASSERT_TRUE(contents.has_value()) << errorMessage;
    EXPECT_EQ("1.2.3", contents->libraryVersion);
    EXPECT_FALSE(contents->isCutOff);
    ASSERT_EQ(2u, contents->messages.size());
    EXPECT_EQ(config, contents->messages[0]);
    EXPECT_EQ(batch, contents->messages[1]);
    ASSERT_TRUE(cutOffContents.has_value()) << errorMessage;
    EXPECT_TRUE(cutOffContents->isCutOff);
    EXPECT_EQ(1u, cutOffContents->messages.size());
}

TEST(BatchFileTest, otherFilesAndOtherVersionsAreRefused) {
    std::vector<uint8_t> file = BatchFile::encodeHeader("1.2.3");
    std::string errorMessage;
    const std::vector<uint8_t> notABatchFile = {'F', 'G', 'L', 'X', 'A', 'T', 'C', 'H', 1, 0, 0, 0, 0, 0};
    EXPECT_FALSE(BatchFile::decode(notABatchFile.data(), notABatchFile.size(), errorMessage).has_value());

    file[8] = static_cast<uint8_t>(BatchFile::FORMAT_VERSION + 1);
    EXPECT_FALSE(BatchFile::decode(file.data(), file.size(), errorMessage).has_value());
    EXPECT_FALSE(BatchFile::decode(file.data(), 5, errorMessage).has_value());
}

TEST(WireFormatTest, emptyRootRecordIsRefused) {
    std::string errorMessage;
    const uint8_t emptyResult[] = {4, 1, 0, 0, 0, 0, 0};
    EXPECT_FALSE(WireFormat::decodeResult(emptyResult, sizeof(emptyResult), errorMessage).has_value());
    const uint8_t emptyConfig[] = {1, 1, 0, 0, 0, 0, 0};
    EXPECT_FALSE(WireFormat::decodeConfig(emptyConfig, sizeof(emptyConfig), errorMessage).has_value());
}

TEST(WireFormatTest, resultCutInsideItsPoseIsRefused) {
    CycleResult result;
    result.cycleID = 42;
    result.hasPose = true;
    result.poseTimeSeconds = 1.5;
    result.fieldToRobot = gtsam::Pose3(gtsam::Rot3::Yaw(1.0), gtsam::Point3(3.0, 4.0, 0.5));
    // The cycle ID, whether there is a pose, the pose's time, and its x and y.
    const size_t keptSize = 8 + 1 + 8 + 8 + 8;
    const std::vector<uint8_t> cut = cutRecord(WireFormat::encodeResult(result), {ROOT_RECORD_OFFSET}, keptSize);
    std::string errorMessage;

    EXPECT_FALSE(WireFormat::decodeResult(cut.data(), cut.size(), errorMessage).has_value());
    EXPECT_EQ("Pose fields are cut off", errorMessage);
}

TEST(WireFormatTest, resultCutInsideItsCovarianceIsRefused) {
    CycleResult result;
    result.hasPose = true;
    result.hasCovariance = true;
    // The cycle ID, whether there is a pose, the pose's time, the pose, whether there is a covariance, and two of its 36 values.
    const size_t keptSize = 8 + 1 + 8 + 7 * 8 + 1 + 2 * 8;
    const std::vector<uint8_t> cut = cutRecord(WireFormat::encodeResult(result), {ROOT_RECORD_OFFSET}, keptSize);
    std::string errorMessage;

    EXPECT_FALSE(WireFormat::decodeResult(cut.data(), cut.size(), errorMessage).has_value());
    EXPECT_EQ("Covariance is cut off", errorMessage);
}

TEST(WireFormatTest, tagCutInsideItsCornersIsRefused) {
    CycleBatch batch;
    TagFrame frame;
    frame.tags.emplace_back();
    // The mount keeps the frame's record long enough for its tag count to be believed after the cut.
    frame.robotToCamera = gtsam::Pose3();
    batch.tagFrames.push_back(frame);
    // The frame's record follows the root record's length, the cycle ID, the cycle time, and the odometry, reset and frame counts.
    const size_t frameOffset = ROOT_RECORD_OFFSET + RECORD_LENGTH_SIZE + 8 + 8 + 4 + 4 + 4;
    // The tag's record follows the frame's length, camera ID, capture time and tag count.
    const size_t tagOffset = frameOffset + RECORD_LENGTH_SIZE + 4 + 8 + 4;
    // The tag ID, and seven of the eight corner coordinates.
    const size_t keptSize = 4 + 7 * 8;
    const std::vector<uint8_t> cut = cutRecord(WireFormat::encodeBatch(batch), {ROOT_RECORD_OFFSET, frameOffset, tagOffset}, keptSize);
    std::string errorMessage;

    EXPECT_FALSE(WireFormat::decodeBatch(cut.data(), cut.size(), errorMessage).has_value());
    EXPECT_EQ("Tag corners are cut off", errorMessage);
}

TEST(WireFormatTest, odometryStepCutInsideItsStandardDeviationsIsRefused) {
    CycleBatch batch;
    batch.odometry.emplace_back();
    // The step's record follows the root record's length, the cycle ID, the cycle time and the odometry count.
    const size_t stepOffset = ROOT_RECORD_OFFSET + RECORD_LENGTH_SIZE + 8 + 8 + 4;
    // The start and end times, the motion, and five of the six standard deviations.
    const size_t keptSize = 8 + 8 + 7 * 8 + 5 * 8;
    const std::vector<uint8_t> cut = cutRecord(WireFormat::encodeBatch(batch), {ROOT_RECORD_OFFSET, stepOffset}, keptSize);
    std::string errorMessage;

    EXPECT_FALSE(WireFormat::decodeBatch(cut.data(), cut.size(), errorMessage).has_value());
    EXPECT_EQ("Standard deviations are cut off", errorMessage);
}

TEST(WireFormatTest, cameraCutInsideItsIntrinsicsIsRefused) {
    LocalizerConfig config;
    config.tags.clear();
    config.cameras.clear();
    config.cameras[0] = CameraConfig();
    const std::vector<uint8_t> message = WireFormat::encodeConfig(config);
    // The tag estimation's record follows the root record's length and the tag count.
    const size_t tagEstimationOffset = ROOT_RECORD_OFFSET + RECORD_LENGTH_SIZE + 4;
    // The camera's record follows the tag estimation, the odometry scale, its mode and prior, and the camera count.
    const size_t cameraOffset = tagEstimationOffset + RECORD_LENGTH_SIZE + readUint32(message, tagEstimationOffset) + 8 + 1 + 8 + 4;
    // The camera ID, the mount, and all but one of the intrinsics.
    const size_t keptSize = 4 + 7 * 8 + (CameraModel::INTRINSICS_DIMENSION - 1) * 8;
    const std::vector<uint8_t> cut = cutRecord(message, {ROOT_RECORD_OFFSET, cameraOffset}, keptSize);
    std::string errorMessage;

    EXPECT_FALSE(WireFormat::decodeConfig(cut.data(), cut.size(), errorMessage).has_value());
    EXPECT_EQ("Camera intrinsics are cut off", errorMessage);
}

TEST(WireFormatTest, textThatIsNotValidUtf8IsRefused) {
    const std::vector<std::pair<std::string, std::string>> invalidTexts = {
            {"a byte that starts no sequence", "\xFF\xFE"},
            {"a continuation byte on its own", "\x80"},
            {"an overlong two-byte form", "\xC0\x80"},
            {"a two-byte sequence without its continuation", "\xC3\x28"},
            {"a two-byte sequence cut off", "\xC3"},
            {"an overlong three-byte form", "\xE0\x80\x80"},
            {"a surrogate", "\xED\xA0\x80"},
            {"a three-byte sequence cut off", "\xE2\x82"},
            {"an overlong four-byte form", "\xF0\x80\x80\x80"},
            {"a code point above U+10FFFF", "\xF4\x90\x80\x80"},
            {"a lead byte above F4", "\xF5\x80\x80\x80"},
            {"a four-byte sequence cut off", "\xF0\x9F\x98"},
    };
    for (const auto &[name, text] : invalidTexts)
        EXPECT_FALSE(isMapTextAccepted("map " + text)) << name;
}

TEST(WireFormatTest, validUtf8OfEveryLengthIsAccepted) {
    const std::vector<std::pair<std::string, std::string>> validTexts = {
            {"ASCII", "map"},
            {"a two-byte sequence", "\xC3\xA9"},
            {"a three-byte sequence", "\xE2\x82\xAC"},
            {"the last code point before the surrogates", "\xED\x9F\xBF"},
            {"a four-byte sequence", "\xF0\x9F\x98\x80"},
            {"U+10FFFF", "\xF4\x8F\xBF\xBF"},
    };
    for (const auto &[name, text] : validTexts)
        EXPECT_TRUE(isMapTextAccepted("map " + text + " end")) << name;
}

/**
 * The localizer's decoder leaves out the steps' module readings, which the localizer does not use, and nothing else: the batch it
 * gives is the batch without them, byte for byte when written again. It refuses what the full decoder refuses: a message cut inside
 * the readings, and a count of readings larger than the bytes left.
 */
TEST(WireFormatTest, theLocalizersDecoderLeavesOutTheModuleReadingsOnly) {
    const CycleBatch batch = createDistinctBatch();
    ASSERT_FALSE(batch.odometry.front().moduleReadings.empty());
    CycleBatch batchWithoutReadings = batch;
    for (OdometryStep &step : batchWithoutReadings.odometry)
        step.moduleReadings.clear();
    const std::vector<uint8_t> bytes = WireFormat::encodeBatch(batch);
    std::string errorMessage;

    const std::optional<CycleBatch> decoded = WireFormat::decodeBatchWithoutModuleReadings(bytes.data(), bytes.size(), errorMessage);

    ASSERT_TRUE(decoded.has_value()) << errorMessage;
    EXPECT_EQ(WireFormat::encodeBatch(batchWithoutReadings), WireFormat::encodeBatch(decoded.value()));
    for (size_t size = 0; size < bytes.size(); size++)
        EXPECT_EQ(WireFormat::decodeBatch(bytes.data(), size, errorMessage).has_value(),
                  WireFormat::decodeBatchWithoutModuleReadings(bytes.data(), size, errorMessage).has_value()) << size;

    CycleBatch oneStep;
    OdometryStep step;
    step.moduleReadings.assign(2, SwerveModuleReading{0.5, 0.25, 0.125});
    oneStep.odometry.push_back(step);
    std::vector<uint8_t> tooMany = WireFormat::encodeBatch(oneStep);
    const size_t stepRecordOffset = ROOT_RECORD_OFFSET + 4 + 8 + 8 + 4;
    const size_t countOffset = stepRecordOffset + 4 + readUint32(tooMany, stepRecordOffset) - 2 * 8 - 2 * 3 * 8 - 4;
    ASSERT_EQ(2u, readUint32(tooMany, countOffset));
    writeUint32(tooMany, countOffset, 3);
    EXPECT_FALSE(WireFormat::decodeBatchWithoutModuleReadings(tooMany.data(), tooMany.size(), errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("A count is larger than the bytes left can hold")) << errorMessage;
}
