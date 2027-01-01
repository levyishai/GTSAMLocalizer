#include "LogSegment.h"
#include "TestOutput.h"

#include "Inspect.h"

#include "gtsamlocalizer/BatchFile.h"
#include "gtsamlocalizer/WireFormat.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    void writeFile(const std::string &path, const std::vector<uint8_t> &bytes) {
        std::ofstream file(path, std::ios::binary);
        file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    }

    void appendEntry(std::vector<uint8_t> &file, const std::vector<uint8_t> &message) {
        const std::vector<uint8_t> entry = BatchFile::encodeEntry(message);
        file.insert(file.end(), entry.begin(), entry.end());
    }

    simulator::SimulationResult runShortScenario() {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = 5;
        scenario.shouldRecordBatches = true;
        return simulator::Simulation::run(scenario, simulator::Simulation::createLocalizerConfig(scenario));
    }
}

/**
 * A file with two localizers, as after a restart, reads as two segments, each with its own config, map and batches.
 */
TEST(LogSegmentTest, eachLocalizerInAFileIsASegment) {
    const simulator::SimulationResult run = runShortScenario();
    ASSERT_GT(run.batches.size(), 200u);
    LocalizerConfig secondConfig = simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario());
    secondConfig.smootherLagSeconds = 7;
    std::vector<uint8_t> file = BatchFile::encodeHeader("9.8.7");
    appendEntry(file, WireFormat::encodeConfig(simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario())));
    appendEntry(file, WireFormat::encodeMap(""));
    for (size_t i = 0; i < 100; i++)
        appendEntry(file, WireFormat::encodeBatch(run.batches[i]));
    appendEntry(file, WireFormat::encodeConfig(secondConfig));
    appendEntry(file, WireFormat::encodeMap("a map"));
    for (size_t i = 100; i < run.batches.size(); i++)
        appendEntry(file, WireFormat::encodeBatch(run.batches[i]));
    const std::string path = getTestCaseOutputPath("two-localizers.batches");
    writeFile(path, file);
    std::string errorMessage;

    const std::optional<LoadedFile> loaded = loadBatchFile(path, errorMessage);

    ASSERT_TRUE(loaded.has_value()) << errorMessage;
    ASSERT_EQ(2u, loaded->segments.size());
    EXPECT_TRUE(loaded->warnings.empty());
    EXPECT_EQ("two-localizers.batches#1", loaded->segments[0].name);
    EXPECT_EQ("two-localizers.batches#2", loaded->segments[1].name);
    EXPECT_EQ("9.8.7", loaded->segments[0].libraryVersion);
    EXPECT_EQ(100u, loaded->segments[0].batches.size());
    EXPECT_EQ(run.batches.size() - 100, loaded->segments[1].batches.size());
    EXPECT_EQ("", loaded->segments[0].mapText);
    EXPECT_EQ("a map", loaded->segments[1].mapText);
    EXPECT_DOUBLE_EQ(7, loaded->segments[1].config.smootherLagSeconds);
    // A general rotation reads back to within rounding, so the loaded batch is compared with the same message decoded directly.
    const std::vector<uint8_t> message = WireFormat::encodeBatch(run.batches[150]);
    const std::optional<CycleBatch> decoded = WireFormat::decodeBatch(message.data(), message.size(), errorMessage);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(WireFormat::encodeBatch(decoded.value()), WireFormat::encodeBatch(loaded->segments[1].batches[50]));
}

TEST(LogSegmentTest, aCutOffFileKeepsItsWholeEntriesWithAWarning) {
    std::vector<uint8_t> file = BatchFile::encodeHeader("1.0.0");
    appendEntry(file, WireFormat::encodeConfig(LocalizerConfig()));
    appendEntry(file, WireFormat::encodeBatch(CycleBatch()));
    file.resize(file.size() - 3);
    const std::string path = getTestCaseOutputPath("cut-off.batches");
    writeFile(path, file);
    std::string errorMessage;

    const std::optional<LoadedFile> loaded = loadBatchFile(path, errorMessage);

    ASSERT_TRUE(loaded.has_value()) << errorMessage;
    ASSERT_EQ(1u, loaded->segments.size());
    EXPECT_TRUE(loaded->segments[0].batches.empty());
    ASSERT_EQ(1u, loaded->warnings.size());
}

TEST(LogSegmentTest, filesThatAreNotBatchFilesAreRefused) {
    std::string errorMessage;
    EXPECT_FALSE(loadBatchFile(getTestCaseOutputPath("missing.batches"), errorMessage).has_value());

    const std::string notABatchFile = getTestCaseOutputPath("not-a-batch-file.batches");
    writeFile(notABatchFile, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16});
    EXPECT_FALSE(loadBatchFile(notABatchFile, errorMessage).has_value());

    std::vector<uint8_t> batchBeforeConfig = BatchFile::encodeHeader("1.0.0");
    appendEntry(batchBeforeConfig, WireFormat::encodeBatch(CycleBatch()));
    const std::string batchBeforeConfigPath = getTestCaseOutputPath("batch-before-config.batches");
    writeFile(batchBeforeConfigPath, batchBeforeConfig);
    EXPECT_FALSE(loadBatchFile(batchBeforeConfigPath, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("before any config")) << errorMessage;
}

/**
 * A tag's distance follows from its size in the image and from how far off the camera's axis it is, and tags past the limit are left out,
 * with the frames the cutoff left empty and the pose candidates of the frames that lost tags; a frame logged without tags stays.
 */
TEST(LogSegmentTest, farTagsAreLeftOutByTheirSizeInTheImage) {
    constexpr double focalLengthPixels = 900, tagSizeMeters = 0.1651, PI = 3.14159265358979323846;
    CameraModel::Intrinsics intrinsics = CameraModel::Intrinsics::Zero();
    intrinsics << focalLengthPixels, focalLengthPixels, 800, 600, 0, 0, 0, 0, 0, 0, 0, 0;
    /** A tag facing the camera at a depth along its axis, its center the given angle off the axis to the right. */
    const auto createTag = [&](int tagID, double depthMeters, double angleRadians = 0) {
        const double halfEdgePixels = focalLengthPixels * tagSizeMeters / depthMeters / 2;
        const double centerXPixels = 800 + focalLengthPixels * std::tan(angleRadians);
        TagObservation tag;
        tag.tagID = tagID;
        tag.cornersPixels = {centerXPixels - halfEdgePixels, 600 + halfEdgePixels, centerXPixels + halfEdgePixels, 600 + halfEdgePixels,
                             centerXPixels + halfEdgePixels, 600 - halfEdgePixels, centerXPixels - halfEdgePixels, 600 - halfEdgePixels};
        return tag;
    };
    EXPECT_NEAR(4.0, estimateTagDistanceMeters(createTag(1, 4), intrinsics, tagSizeMeters), 0.002);
    // 45 degrees off the axis, at the edge of a wide camera's image, a tag at a depth of 5 m is 7.07 m away, though its pixels show it
    // as big as a tag 5 m away on the axis (to 1%: its nearer edge, which spans the widest angle, is a little closer).
    EXPECT_NEAR(5 * std::sqrt(2.0), estimateTagDistanceMeters(createTag(1, 5, PI / 4), intrinsics, tagSizeMeters), 0.08);

    LogSegment segment;
    segment.config.cameras[0].intrinsics = intrinsics;
    for (const int tagID : {1, 2})
        segment.config.tags[tagID].sizeMeters = tagSizeMeters;
    CycleBatch batch;
    TagFrame nearAndFar, onlyFar, loggedEmpty, onlyNear;
    nearAndFar.captureTimeSeconds = 1;
    nearAndFar.tags = {createTag(1, 3), createTag(2, 5.5, PI / 4), createTag(99, 8)};
    onlyFar.captureTimeSeconds = 2;
    onlyFar.tags = {createTag(2, 9)};
    loggedEmpty.captureTimeSeconds = 3;
    onlyNear.captureTimeSeconds = 4;
    onlyNear.tags = {createTag(1, 2)};
    batch.tagFrames = {nearAndFar, onlyFar, loggedEmpty, onlyNear};
    for (const double timeSeconds : {1.0, 4.0}) {
        PoseCandidate candidate;
        candidate.timeSeconds = timeSeconds;
        batch.poseCandidates.push_back(candidate);
    }
    segment.batches.push_back(batch);

    EXPECT_EQ(2, removeFarTags(segment, 7));
    const std::vector<TagFrame> &frames = segment.batches[0].tagFrames;
    ASSERT_EQ(3u, frames.size());
    ASSERT_EQ(2u, frames[0].tags.size());
    EXPECT_EQ(1, frames[0].tags[0].tagID);
    EXPECT_EQ(99, frames[0].tags[1].tagID) << "a tag the layout lacks is kept, for the localizer to count";
    EXPECT_DOUBLE_EQ(3, frames[1].captureTimeSeconds) << "a frame logged without tags is kept";
    EXPECT_TRUE(frames[1].tags.empty());
    EXPECT_DOUBLE_EQ(4, frames[2].captureTimeSeconds);
    ASSERT_EQ(1u, segment.batches[0].poseCandidates.size()) << "the candidate solved with a far tag goes";
    EXPECT_DOUBLE_EQ(4, segment.batches[0].poseCandidates[0].timeSeconds);
}

/**
 * The gyro is mounted 2 degrees off level, and the robot leans by 6 degrees more for 0.2 s. The frames in that time and half a second around
 * it are left out with their pose candidates, and the odometry stays.
 */
TEST(LogSegmentTest, framesOfATiltingRobotAreLeftOut) {
    constexpr double STEP_SECONDS = 0.02, LEVEL_ROLL_RADIANS = 2 * 3.14159265358979323846 / 180, LEAN_RADIANS = 6 * 3.14159265358979323846 / 180;
    LogSegment segment;
    for (int i = 0; i < 250; i++) {
        CycleBatch batch;
        OdometryStep step;
        step.startTimeSeconds = i * STEP_SECONDS;
        step.endTimeSeconds = (i + 1) * STEP_SECONDS;
        const bool isLeaning = step.startTimeSeconds >= 2 - 1e-9 && step.endTimeSeconds <= 2.2 + 1e-9;
        step.gyroRollRadians = LEVEL_ROLL_RADIANS;
        step.gyroPitchRadians = isLeaning ? LEAN_RADIANS : 0;
        batch.odometry.push_back(step);
        TagFrame frame;
        frame.captureTimeSeconds = step.endTimeSeconds - STEP_SECONDS / 2;
        frame.tags.emplace_back();
        batch.tagFrames.push_back(frame);
        PoseCandidate candidate;
        candidate.timeSeconds = frame.captureTimeSeconds;
        batch.poseCandidates.push_back(candidate);
        segment.batches.push_back(batch);
    }

    const TiltingFrames counted = countTiltingFrames(segment);
    const TiltingFrames removed = removeTiltingFrames(segment);

    EXPECT_TRUE(counted.isTiltKnown);
    EXPECT_EQ(250, counted.frameCount);
    EXPECT_EQ(60, counted.tiltingFrameCount) << "0.2 s of leaning and 0.5 s on both sides, at 50 frames a second";
    EXPECT_EQ(counted.tiltingFrameCount, removed.tiltingFrameCount);
    size_t frameCount = 0, candidateCount = 0, stepCount = 0;
    for (const CycleBatch &batch : segment.batches) {
        for (const TagFrame &frame : batch.tagFrames)
            EXPECT_TRUE(frame.captureTimeSeconds < 1.5 || frame.captureTimeSeconds > 2.7) << frame.captureTimeSeconds;
        frameCount += batch.tagFrames.size();
        candidateCount += batch.poseCandidates.size();
        stepCount += batch.odometry.size();
    }
    EXPECT_EQ(190u, frameCount);
    EXPECT_EQ(190u, candidateCount);
    EXPECT_EQ(250u, stepCount);
    EXPECT_EQ(0, countTiltingFrames(segment).tiltingFrameCount);
}

TEST(LogSegmentTest, withoutTheGyrosTiltNoFrameIsLeftOut) {
    LogSegment segment;
    CycleBatch batch;
    OdometryStep step;
    step.endTimeSeconds = 1;
    step.gyroRollRadians = step.gyroPitchRadians = std::numeric_limits<double>::quiet_NaN();
    batch.odometry.push_back(step);
    TagFrame frame;
    frame.captureTimeSeconds = 0.5;
    frame.tags.emplace_back();
    batch.tagFrames.push_back(frame);
    segment.batches.push_back(batch);

    const TiltingFrames frames = removeTiltingFrames(segment);

    EXPECT_FALSE(frames.isTiltKnown);
    EXPECT_EQ(1, frames.frameCount);
    EXPECT_EQ(0, frames.tiltingFrameCount);
    EXPECT_EQ(1u, segment.batches[0].tagFrames.size());
}

/**
 * Inspecting a segment says whether it holds what a swerve module calibration needs: the modules' locations and the steps' module
 * readings, or that they are missing.
 */
TEST(LogSegmentTest, inspectSaysWhichStepsCarryModuleReadings) {
    LogSegment segment;
    segment.name = "drive.batches";
    CycleBatch batch;
    for (int i = 0; i < 3; i++) {
        OdometryStep step;
        step.startTimeSeconds = 0.02 * i;
        step.endTimeSeconds = 0.02 * (i + 1);
        batch.odometry.push_back(step);
    }
    segment.batches.push_back(batch);
    const std::string withoutReadings = inspectSegments({segment});

    segment.config.swerveModuleLocations = {{0.3, 0.25}, {0.3, -0.25}, {-0.3, 0.25}, {-0.3, -0.25}};
    segment.batches.front().odometry[0].moduleReadings.assign(4, SwerveModuleReading());
    segment.batches.front().odometry[2].moduleReadings.assign(4, SwerveModuleReading());
    const std::string withReadings = inspectSegments({segment});

    EXPECT_EQ(std::string::npos, withoutReadings.find("module readings on")) << withoutReadings;
    EXPECT_NE(std::string::npos, withoutReadings.find("module locations (only swerve needs them)")) << withoutReadings;
    EXPECT_EQ(std::string::npos, withReadings.find("only swerve needs them")) << withReadings;
    EXPECT_NE(std::string::npos, withReadings.find("module readings on 2")) << withReadings;
    EXPECT_NE(std::string::npos, withReadings.find("swerve modules: (0.3000, 0.2500) (0.3000, -0.2500) (-0.3000, 0.2500) (-0.3000, -0.2500) m"))
                        << withReadings;
}
