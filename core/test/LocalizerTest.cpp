#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtest/gtest.h>

#include <functional>

#include <cmath>
#include <array>
#include <limits>
#include <optional>
#include <vector>

using namespace gtsamlocalizer;

namespace {
    constexpr double LOOP_PERIOD_SECONDS = 0.02;
    constexpr int ODOMETRY_STEPS_PER_LOOP = 5;

    LocalizerConfig createConfig() {
        LocalizerConfig config;
        config.tags[8].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(-3.14159265358979323846 / 2), gtsam::Point3(12.27, 3.43, 1.12));
        CameraConfig camera;
        camera.intrinsics << 910, 910, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
        config.cameras[0] = camera;
        return config;
    }

    PoseStandardDeviations createStandardDeviations(double value) {
        return {value, value, value, value, value, value};
    }

    /**
     * @return a batch with one loop's odometry of the robot driving forward at the given speed
     */
    CycleBatch createDrivingBatch(int64_t cycleID, double metersPerSecond) {
        CycleBatch batch;
        batch.cycleID = cycleID;
        const double stepSeconds = LOOP_PERIOD_SECONDS / ODOMETRY_STEPS_PER_LOOP;
        for (int i = 0; i < ODOMETRY_STEPS_PER_LOOP; i++) {
            OdometryStep step;
            step.startTimeSeconds = (cycleID - 1) * LOOP_PERIOD_SECONDS + i * stepSeconds;
            step.endTimeSeconds = step.startTimeSeconds + stepSeconds;
            step.motion = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(metersPerSecond * stepSeconds, 0, 0));
            step.standardDeviations = createStandardDeviations(1e-4);
            batch.odometry.push_back(step);
        }
        return batch;
    }

    PoseReset createReset(double timeSeconds, const gtsam::Pose3 &pose) {
        PoseReset reset;
        reset.timeSeconds = timeSeconds;
        reset.fieldToRobot = pose;
        reset.standardDeviations = createStandardDeviations(0.01);
        return reset;
    }
}

TEST(LocalizerTest, invalidConfigFaultsInsteadOfThrowing) {
    LocalizerConfig config = createConfig();
    config.cameras[0].intrinsics[0] = 0;

    Localizer localizer(config);
    const CycleResult result = localizer.process(createDrivingBatch(1, 1));

    EXPECT_TRUE(localizer.isFaulted());
    EXPECT_TRUE(result.isFaulted);
    EXPECT_FALSE(result.hasPose);
    EXPECT_NE(std::string::npos, result.faultMessage.find("camera 0"));
}

TEST(LocalizerTest, estimationSwitchesAreValidatedAndTradeOffsAreWarnedAbout) {
    LocalizerConfig config = createConfig();
    config.tagEstimation = TagEstimationConfig::createLearn();
    config.cameras[0].mountMode = EstimationMode::ESTIMATED;
    config.cameras[0].intrinsicsMode = EstimationMode::ESTIMATED;
    const Localizer localizer(config);

    EXPECT_FALSE(localizer.isFaulted()) << localizer.getFaultMessage();
    EXPECT_EQ(3u, localizer.getConfigWarnings().size());

    LocalizerConfig missingReferenceConfig = createConfig();
    missingReferenceConfig.tagEstimation = TagEstimationConfig::createLearnFull();
    missingReferenceConfig.tagEstimation.gauge = TagGauge::REFERENCE_TAG;
    missingReferenceConfig.tagEstimation.referenceTagID = 99;
    EXPECT_TRUE(Localizer(missingReferenceConfig).isFaulted());
    EXPECT_TRUE(Localizer(createConfig()).getConfigWarnings().empty());
}

/**
 * The gyro's tilt is there at any time the odometry covers, and a bridged gap keeps the one before it, since a robot on a ramp is still
 * there after a CAN dropout. With the setting off the cameras are level.
 */
TEST(LocalizerTest, theGyrosTiltIsKeptAcrossAnOdometryGap) {
    const auto createTiltedBatch = [](int64_t cycleID) {
        CycleBatch batch = createDrivingBatch(cycleID, 1);
        for (OdometryStep &step : batch.odometry) {
            step.gyroRollRadians = 0.05;
            step.gyroPitchRadians = -0.2;
        }
        return batch;
    };
    for (const bool isEnabled : {true, false}) {
        LocalizerConfig config = createConfig();
        config.gyroTilt.isEnabled = isEnabled;
        Localizer localizer(config);
        for (const int64_t cycle : {1, 2, 3, 13, 14})
            localizer.process(createTiltedBatch(cycle));

        const gtsam::Rot3 expected = isEnabled ? gtsam::Rot3::Ypr(0, -0.2, 0.05) : gtsam::Rot3();
        for (const double timeSeconds : {0.05, 0.15, 0.27})
            EXPECT_TRUE(gtsam::assert_equal(expected, localizer.getTiltAt(timeSeconds), 1e-9)) << timeSeconds << " s";
    }
}

/**
 * The floor is what keeps estimated tags and mounts level, so while any is estimated the cameras do not tilt, and the robot is held to the
 * floor as it is without the setting.
 */
TEST(LocalizerTest, theGyrosTiltIsNotUsedWhileTagsOrMountsAreEstimated) {
    LocalizerConfig config = createConfig();
    config.gyroTilt.isEnabled = true;
    EXPECT_TRUE(config.usesGyroTilt());
    LocalizerConfig tagsConfig = config;
    tagsConfig.tagEstimation.mode = EstimationMode::ESTIMATED;
    LocalizerConfig mountConfig = config;
    mountConfig.cameras[0].mountMode = EstimationMode::ESTIMATED;
    for (const LocalizerConfig &estimatingConfig : {tagsConfig, mountConfig}) {
        EXPECT_FALSE(estimatingConfig.usesGyroTilt());
        EXPECT_DOUBLE_EQ(config.planarHeightStandardDeviationMeters, estimatingConfig.getFloorHeightStandardDeviationMeters());
        EXPECT_DOUBLE_EQ(config.planarTiltStandardDeviationRadians, estimatingConfig.getFloorTiltStandardDeviationRadians());
        Localizer localizer(estimatingConfig);
        CycleBatch batch = createDrivingBatch(1, 1);
        for (OdometryStep &step : batch.odometry)
            step.gyroPitchRadians = -0.2;
        localizer.process(batch);
        EXPECT_TRUE(gtsam::assert_equal(gtsam::Rot3(), localizer.getTiltAt(0.01), 1e-9));
        EXPECT_TRUE(localizer.getConfigWarnings().empty());
    }
}

TEST(LocalizerTest, aRewindBufferShorterThanTheCandidateWindowIsWarnedAbout) {
    LocalizerConfig config = createConfig();
    config.reinit.rewindBufferSeconds = 0.5 * config.reinit.candidateWindowSeconds;
    EXPECT_EQ(1u, Localizer(config).getConfigWarnings().size());
    config.reinit.isEnabled = false;
    EXPECT_TRUE(Localizer(config).getConfigWarnings().empty());
}

TEST(LocalizerTest, poseFollowsOdometryAfterAReset) {
    Localizer localizer(createConfig());
    const gtsam::Pose3 startPose(gtsam::Rot3::Yaw(0.5), gtsam::Point3(2, 3, 0));
    CycleBatch firstBatch = createDrivingBatch(1, 2);
    firstBatch.resets.push_back(createReset(0, startPose));
    localizer.process(firstBatch);

    CycleResult result;
    for (int64_t cycle = 2; cycle <= 50; cycle++)
        result = localizer.process(createDrivingBatch(cycle, 2));

    ASSERT_TRUE(result.hasPose);
    EXPECT_NEAR(1.0, result.poseTimeSeconds, 1e-9);
    const gtsam::Pose3 expectedPose = startPose * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2.0, 0, 0));
    EXPECT_NEAR(0, (result.fieldToRobot.translation() - expectedPose.translation()).norm(), 1e-3);
    EXPECT_NEAR(0.5, result.fieldToRobot.rotation().yaw(), 1e-3);
    EXPECT_NEAR(0, result.fieldToRobot.z(), 1e-3);
}

TEST(LocalizerTest, healthGoesFromOkToDegradedToLostWithoutFrames) {
    Localizer localizer(createConfig());
    CycleBatch firstBatch = createDrivingBatch(1, 0.5);
    firstBatch.resets.push_back(createReset(0, gtsam::Pose3()));
    EXPECT_EQ(Health::OK, localizer.process(firstBatch).health);

    Health healthAtTwoSeconds = Health::OK, healthAtSixSeconds = Health::OK;
    for (int64_t cycle = 2; cycle <= 300; cycle++) {
        const Health health = localizer.process(createDrivingBatch(cycle, 0.5)).health;
        if (cycle == 100)
            healthAtTwoSeconds = health;
        if (cycle == 300)
            healthAtSixSeconds = health;
    }

    EXPECT_EQ(Health::DEGRADED, healthAtTwoSeconds);
    EXPECT_EQ(Health::LOST, healthAtSixSeconds);
}

TEST(LocalizerTest, healthIsLostAndFramesAreRejectedBeforeAnyReset) {
    Localizer localizer(createConfig());
    CycleBatch batch = createDrivingBatch(1, 0);
    TagFrame frame;
    frame.cameraID = 0;
    frame.captureTimeSeconds = 0.01;
    frame.tags.push_back({8, {600, 380, 680, 380, 680, 300, 600, 300}});
    batch.tagFrames.push_back(frame);

    const CycleResult result = localizer.process(batch);

    EXPECT_FALSE(result.hasPose);
    EXPECT_EQ(Health::LOST, result.health);
    ASSERT_EQ(1u, result.frameReports.size());
    EXPECT_EQ(FrameDecision::REJECTED_NOT_INITIALIZED, result.frameReports[0].decision);
}

TEST(LocalizerTest, invalidInputsAreDroppedAndCounted) {
    const double notANumber = std::numeric_limits<double>::quiet_NaN();
    Localizer localizer(createConfig());
    CycleBatch batch = createDrivingBatch(1, 1);
    batch.resets.push_back(createReset(0, gtsam::Pose3()));

    OdometryStep nanStep = batch.odometry.back();
    nanStep.startTimeSeconds = nanStep.endTimeSeconds;
    nanStep.endTimeSeconds += 0.004;
    nanStep.motion = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(notANumber, 0, 0));
    batch.odometry.push_back(nanStep);
    OdometryStep hugeStep = nanStep;
    hugeStep.motion = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(50, 0, 0));
    batch.odometry.push_back(hugeStep);
    OdometryStep backwardsStep = batch.odometry.front();
    batch.odometry.push_back(backwardsStep);

    PoseReset zeroDeviationReset = createReset(0, gtsam::Pose3());
    zeroDeviationReset.standardDeviations.x = 0;
    batch.resets.push_back(zeroDeviationReset);

    TagFrame emptyFrame;
    emptyFrame.captureTimeSeconds = 0.01;
    batch.tagFrames.push_back(emptyFrame);
    TagFrame nanFrame = emptyFrame;
    nanFrame.tags.push_back({8, {notANumber, 0, 0, 0, 0, 0, 0, 0}});
    batch.tagFrames.push_back(nanFrame);

    PoseCandidate infiniteCandidate;
    infiniteCandidate.timeSeconds = std::numeric_limits<double>::infinity();
    infiniteCandidate.tagCount = 2;
    batch.poseCandidates.push_back(infiniteCandidate);

    const CycleResult result = localizer.process(batch);

    EXPECT_FALSE(result.isFaulted);
    EXPECT_TRUE(result.hasPose);
    EXPECT_TRUE(result.fieldToRobot.translation().allFinite());
    EXPECT_EQ(3, result.inputProblemCounts.odometry);
    EXPECT_EQ(1, result.inputProblemCounts.resets);
    EXPECT_EQ(1, result.inputProblemCounts.tagFrames) << "a frame without tags is ignored, not counted as invalid";
    EXPECT_EQ(1, result.inputProblemCounts.poseCandidates);
}

TEST(LocalizerTest, unknownCamerasAndTagsAreRejected) {
    Localizer localizer(createConfig());
    CycleBatch firstBatch = createDrivingBatch(1, 0);
    firstBatch.resets.push_back(createReset(0, gtsam::Pose3()));
    localizer.process(firstBatch);

    CycleBatch batch = createDrivingBatch(2, 0);
    TagFrame unknownCameraFrame;
    unknownCameraFrame.cameraID = 7;
    unknownCameraFrame.captureTimeSeconds = 0.025;
    unknownCameraFrame.tags.push_back({8, {600, 380, 680, 380, 680, 300, 600, 300}});
    TagFrame unknownTagFrame = unknownCameraFrame;
    unknownTagFrame.cameraID = 0;
    unknownTagFrame.tags[0].tagID = 99;
    batch.tagFrames = {unknownCameraFrame, unknownTagFrame};

    const CycleResult result = localizer.process(batch);

    ASSERT_EQ(2u, result.frameReports.size());
    EXPECT_EQ(FrameDecision::REJECTED_UNKNOWN_CAMERA, result.frameReports[0].decision);
    EXPECT_EQ(FrameDecision::REJECTED_NO_KNOWN_TAGS, result.frameReports[1].decision);
    EXPECT_EQ(1, result.inputProblemCounts.unknownTags);
}

/**
 * A reset that says "I barely know where I am", next to very precise odometry, is a well posed problem. GTSAM's Cholesky used to call it an
 * indeterminate system and fault the localizer, so the smoother uses QR.
 */
TEST(LocalizerTest, veryUncertainResetWithPreciseOdometryDoesNotFault) {
    for (const double resetStandardDeviation : {1.0, 10.0, 1e3}) {
        Localizer localizer(createConfig());
        CycleBatch firstBatch = createDrivingBatch(1, 1);
        PoseReset reset = createReset(0, gtsam::Pose3(gtsam::Rot3::Yaw(0.7), gtsam::Point3(3, 2, 0)));
        reset.standardDeviations = createStandardDeviations(resetStandardDeviation);
        firstBatch.resets.push_back(reset);
        CycleResult result = localizer.process(firstBatch);
        for (int64_t cycle = 2; cycle <= 50; cycle++)
            result = localizer.process(createDrivingBatch(cycle, 1));

        EXPECT_FALSE(result.isFaulted) << "reset standard deviation " << resetStandardDeviation << ": " << result.faultMessage;
        EXPECT_TRUE(result.hasPose);
    }
}

/**
 * A jump of the odometry time that the following steps confirm cannot be joined to the history. It used to fault the localizer, or block it
 * for seconds while it filled the jump with pose keys. Now the graph starts over without a pose, and a reset brings it back.
 */
TEST(LocalizerTest, odometryTimeJumpStartsOverWithoutAPose) {
    for (const double jumpSeconds : {60.0, 20000.0, -3.0}) {
        Localizer localizer(createConfig());
        CycleBatch firstBatch = createDrivingBatch(1, 1);
        firstBatch.resets.push_back(createReset(0, gtsam::Pose3()));
        localizer.process(firstBatch);
        for (int64_t cycle = 2; cycle <= 250; cycle++)
            localizer.process(createDrivingBatch(cycle, 1));

        CycleBatch jumpedBatch = createDrivingBatch(251, 1);
        for (OdometryStep &step : jumpedBatch.odometry) {
            step.startTimeSeconds += jumpSeconds;
            step.endTimeSeconds += jumpSeconds;
        }
        const CycleResult jumpResult = localizer.process(jumpedBatch);

        EXPECT_FALSE(jumpResult.isFaulted) << "jump " << jumpSeconds << ": " << jumpResult.faultMessage;
        EXPECT_FALSE(jumpResult.hasPose) << "jump " << jumpSeconds;
        EXPECT_EQ(Health::LOST, jumpResult.health);
        EXPECT_EQ(1, jumpResult.inputProblemCounts.odometryTimeJumps);

        CycleBatch resetBatch = createDrivingBatch(252, 1);
        for (OdometryStep &step : resetBatch.odometry) {
            step.startTimeSeconds += jumpSeconds;
            step.endTimeSeconds += jumpSeconds;
        }
        resetBatch.resets.push_back(createReset(resetBatch.odometry.front().startTimeSeconds, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(4, 4, 0))));
        EXPECT_TRUE(localizer.process(resetBatch).hasPose) << "jump " << jumpSeconds;
    }
}

/**
 * A short gap between odometry steps means samples were lost, so the pose must become uncertain instead of staying confidently wrong.
 */
TEST(LocalizerTest, odometryGapMakesThePoseUncertain) {
    Localizer localizer(createConfig());
    CycleBatch firstBatch = createDrivingBatch(1, 1);
    firstBatch.resets.push_back(createReset(0, gtsam::Pose3()));
    localizer.process(firstBatch);
    CycleResult beforeGap;
    for (int64_t cycle = 2; cycle <= 50; cycle++)
        beforeGap = localizer.process(createDrivingBatch(cycle, 1));

    const CycleResult afterGap = localizer.process(createDrivingBatch(71, 1));

    EXPECT_FALSE(afterGap.isFaulted);
    EXPECT_EQ(1, afterGap.inputProblemCounts.odometryGaps);
    EXPECT_LT(beforeGap.fieldXStandardDeviationMeters, 0.05);
    EXPECT_GT(afterGap.fieldXStandardDeviationMeters, 1.0);
}

/**
 * Health must keep counting when odometry stops, from the cycle time, instead of freezing at the last odometry time.
 */
TEST(LocalizerTest, healthBecomesLostWhenOdometryStops) {
    Localizer localizer(createConfig());
    CycleBatch firstBatch = createDrivingBatch(1, 0.5);
    firstBatch.resets.push_back(createReset(0, gtsam::Pose3()));
    firstBatch.cycleTimeSeconds = LOOP_PERIOD_SECONDS;
    localizer.process(firstBatch);

    CycleResult result;
    for (int64_t cycle = 2; cycle <= 300; cycle++) {
        CycleBatch emptyBatch;
        emptyBatch.cycleID = cycle;
        emptyBatch.cycleTimeSeconds = cycle * LOOP_PERIOD_SECONDS;
        result = localizer.process(emptyBatch);
    }

    EXPECT_EQ(Health::LOST, result.health);
    EXPECT_NEAR(6.0, result.secondsSinceLastAcceptedFrame, 1e-9);
}

/**
 * Times before the robot clock started, resets older than the odometry history (also one given before any odometry), rotations that are
 * not rotations, odometry steps that turn too far, and frames that list a tag twice are all dropped and counted.
 */
TEST(LocalizerTest, impossibleInputsAreDroppedAndCounted) {
    Localizer localizer(createConfig());
    CycleBatch startBatch;
    startBatch.cycleID = 1;
    startBatch.resets.push_back(createReset(0, gtsam::Pose3()));
    localizer.process(startBatch);

    CycleBatch batch = createDrivingBatch(1, 0);
    for (OdometryStep &step : batch.odometry) {
        step.startTimeSeconds += 100;
        step.endTimeSeconds += 100;
    }
    OdometryStep negativeStep = batch.odometry.front();
    negativeStep.startTimeSeconds = -0.004;
    negativeStep.endTimeSeconds = 0;
    batch.odometry.insert(batch.odometry.begin(), negativeStep);
    OdometryStep spinningStep = batch.odometry.back();
    spinningStep.startTimeSeconds = spinningStep.endTimeSeconds;
    spinningStep.endTimeSeconds += 0.004;
    spinningStep.motion = gtsam::Pose3(gtsam::Rot3::Yaw(2.0), gtsam::Point3::Zero());
    batch.odometry.push_back(spinningStep);

    PoseReset reflectedReset = createReset(100, gtsam::Pose3());
    reflectedReset.fieldToRobot = gtsam::Pose3(gtsam::Rot3(5 * gtsam::Matrix3::Identity()), gtsam::Point3::Zero());
    batch.resets.push_back(reflectedReset);
    batch.resets.push_back(createReset(-1, gtsam::Pose3()));

    TagFrame repeatedTagFrame;
    repeatedTagFrame.captureTimeSeconds = 100.01;
    repeatedTagFrame.tags = {{8, {600, 380, 680, 380, 680, 300, 600, 300}}, {8, {600, 380, 680, 380, 680, 300, 600, 300}}};
    batch.tagFrames.push_back(repeatedTagFrame);

    const CycleResult result = localizer.process(batch);

    EXPECT_FALSE(result.isFaulted);
    EXPECT_FALSE(result.hasPose) << "the reset from before any odometry is 100 s older than it, so it must not be applied";
    EXPECT_EQ(2, result.inputProblemCounts.odometry);
    EXPECT_EQ(3, result.inputProblemCounts.resets);
    EXPECT_EQ(1, result.inputProblemCounts.tagFrames);
}

TEST(LocalizerTest, poseAtAnEarlierTimeFollowsOdometry) {
    Localizer localizer(createConfig());
    CycleBatch firstBatch = createDrivingBatch(1, 1);
    firstBatch.resets.push_back(createReset(0, gtsam::Pose3()));
    localizer.process(firstBatch);
    for (int64_t cycle = 2; cycle <= 100; cycle++)
        localizer.process(createDrivingBatch(cycle, 1));

    const std::optional<gtsam::Pose3> poseAtOneAndAHalfSeconds = localizer.getPoseAt(1.5);

    ASSERT_TRUE(poseAtOneAndAHalfSeconds.has_value());
    EXPECT_NEAR(1.5, poseAtOneAndAHalfSeconds->x(), 1e-3);
    EXPECT_FALSE(localizer.getPoseAt(10.0).has_value());
}

namespace {
    PoseCandidate createCandidate(int cameraID, double timeSeconds, const gtsam::Pose3 &pose) {
        PoseCandidate candidate;
        candidate.cameraID = cameraID;
        candidate.timeSeconds = timeSeconds;
        candidate.fieldToRobot = pose;
        candidate.tagCount = 2;
        return candidate;
    }

    /**
     * @return a localizer that was reset to the pose and then driven for the given number of cycles at the given speed, without frames
     */
    Localizer createDrivenLocalizer(const gtsam::Pose3 &startPose, double metersPerSecond, int64_t cycleCount) {
        Localizer localizer(createConfig());
        CycleBatch firstBatch = createDrivingBatch(1, metersPerSecond);
        firstBatch.resets.push_back(createReset(0, startPose));
        localizer.process(firstBatch);
        for (int64_t cycle = 2; cycle <= cycleCount; cycle++)
            localizer.process(createDrivingBatch(cycle, metersPerSecond));
        return localizer;
    }
}

/**
 * One odometry sample stamped far from the rest is a bad sample, not a clock change, since the next step continues the old timeline. It must
 * be dropped, and must not throw the pose away.
 */
TEST(LocalizerTest, loneOdometrySampleFarInTimeIsDropped) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(), 1, 50);

    CycleBatch batch = createDrivingBatch(51, 1);
    batch.odometry[2].startTimeSeconds += 60;
    batch.odometry[2].endTimeSeconds += 60;
    const CycleResult result = localizer.process(batch);

    EXPECT_TRUE(result.hasPose);
    EXPECT_EQ(0, result.inputProblemCounts.odometryTimeJumps);
    EXPECT_EQ(1, result.inputProblemCounts.odometry);
    EXPECT_NEAR(1.02, result.fieldToRobot.x(), 0.01);
}

/**
 * A step longer than the limit is dropped, and the gap it leaves is bridged with large uncertainty, so the pose is kept.
 */
TEST(LocalizerTest, overlongOdometryStepBecomesABridgedGap) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(), 1, 50);

    CycleBatch batch;
    batch.cycleID = 51;
    OdometryStep longStep = createDrivingBatch(51, 1).odometry.front();
    longStep.endTimeSeconds = longStep.startTimeSeconds + 0.6;
    longStep.motion = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.6, 0, 0));
    batch.odometry.push_back(longStep);
    for (OdometryStep step : createDrivingBatch(51, 1).odometry) {
        step.startTimeSeconds += 0.6;
        step.endTimeSeconds += 0.6;
        batch.odometry.push_back(step);
    }
    const CycleResult result = localizer.process(batch);

    EXPECT_TRUE(result.hasPose);
    EXPECT_EQ(0, result.inputProblemCounts.odometryTimeJumps);
    EXPECT_EQ(1, result.inputProblemCounts.odometryGaps);
    EXPECT_GT(result.fieldXStandardDeviationMeters, 1.0);
}

/**
 * One absurd cycle time must not hold the health at LOST for good.
 */
TEST(LocalizerTest, oneBadCycleTimeIsIgnored) {
    Localizer localizer(createConfig());
    CycleBatch firstBatch = createDrivingBatch(1, 0);
    firstBatch.resets.push_back(createReset(0, gtsam::Pose3()));
    firstBatch.cycleTimeSeconds = LOOP_PERIOD_SECONDS;
    localizer.process(firstBatch);

    CycleResult result;
    for (int64_t cycle = 2; cycle <= 20; cycle++) {
        CycleBatch batch = createDrivingBatch(cycle, 0);
        batch.cycleTimeSeconds = cycle == 10 ? 1e9 : cycle * LOOP_PERIOD_SECONDS;
        result = localizer.process(batch);
    }

    EXPECT_EQ(Health::OK, result.health);
    EXPECT_NEAR(0.4, result.secondsSinceLastAcceptedFrame, 1e-9);
}

/**
 * A reset is placed at its own time, so it must be dropped when it is older than the odometry history (here 3.3 s old, with 3 s kept),
 * instead of being applied at the history's start, and applied exactly when the history covers it.
 */
TEST(LocalizerTest, resetIsAppliedAtItsOwnTimeOrDropped) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(), 1, 250);

    CycleBatch tooOldBatch = createDrivingBatch(251, 1);
    tooOldBatch.resets.push_back(createReset(5.02 - 3.3, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(10, 2, 0))));
    const CycleResult tooOldResult = localizer.process(tooOldBatch);

    CycleBatch coveredBatch = createDrivingBatch(252, 1);
    coveredBatch.resets.push_back(createReset(5.04 - 2.5, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(10, 2, 0))));
    const CycleResult coveredResult = localizer.process(coveredBatch);

    EXPECT_EQ(1, tooOldResult.inputProblemCounts.resets);
    EXPECT_NEAR(5.02, tooOldResult.fieldToRobot.x(), 0.01);
    EXPECT_NEAR(12.5, coveredResult.fieldToRobot.x(), 0.01);
}

/**
 * Vision's heading has a few degrees of error, so candidates that agree with the graph's position, with a 3 degree heading bias, must not
 * override the gyro heading, even when the localizer is LOST.
 */
TEST(LocalizerTest, smallHeadingDisagreementKeepsTheGyroHeading) {
    const gtsam::Pose3 pose(gtsam::Rot3::Yaw(0.7), gtsam::Point3(3, 2, 0));
    const gtsam::Pose3 biasedPose(gtsam::Rot3::Yaw(0.7 + 3 * 3.14159265358979323846 / 180), gtsam::Point3(3.02, 2, 0));
    Localizer localizer = createDrivenLocalizer(pose, 0, 300);

    CycleResult result;
    std::vector<ReinitEvent> reinitEvents;
    for (int64_t cycle = 301; cycle <= 340; cycle++) {
        CycleBatch batch = createDrivingBatch(cycle, 0);
        const double timeSeconds = cycle * LOOP_PERIOD_SECONDS;
        batch.poseCandidates = {createCandidate(0, timeSeconds, biasedPose), createCandidate(1, timeSeconds, biasedPose)};
        result = localizer.process(batch);
        reinitEvents.insert(reinitEvents.end(), result.reinitEvents.begin(), result.reinitEvents.end());
    }

    for (const ReinitEvent &event : reinitEvents)
        EXPECT_FALSE(event.isHeadingCorrected);
    EXPECT_NEAR(0.7, result.fieldToRobot.rotation().yaw(), 1e-3);
}

/**
 * A reinit replaces the graph, so the new one must have a pose on the same cycle, also when the next pose key after the newest candidate
 * (6.52 s) is later than the newest odometry (6.512 s).
 */
TEST(LocalizerTest, reinitHasAPoseOnItsOwnCycle) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 325);

    CycleBatch batch = createDrivingBatch(326, 0);
    batch.odometry.resize(3);
    const gtsam::Pose3 candidatePose(gtsam::Rot3(), gtsam::Point3(4, 2, 0));
    batch.poseCandidates = {createCandidate(0, 6.495, candidatePose), createCandidate(1, 6.500, candidatePose),
                            createCandidate(0, 6.505, candidatePose)};
    batch.shouldReinit = true;
    const CycleResult result = localizer.process(batch);

    ASSERT_EQ(1u, result.reinitEvents.size());
    EXPECT_TRUE(result.hasPose);
    EXPECT_NEAR(4, result.fieldToRobot.x(), 0.01);
}

/**
 * When the odometry clock steps back a little, the overlapping steps are dropped, and their motion is lost. The pose must then admit that,
 * instead of staying confidently short of where the robot is.
 */
TEST(LocalizerTest, odometryLostToAClockStepBackMakesThePoseUncertain) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(), 1, 50);

    CycleResult result;
    for (int64_t cycle = 51; cycle <= 80; cycle++) {
        CycleBatch batch = createDrivingBatch(cycle, 1);
        for (OdometryStep &step : batch.odometry) {
            step.startTimeSeconds -= 0.3;
            step.endTimeSeconds -= 0.3;
        }
        result = localizer.process(batch);
    }

    EXPECT_EQ(75, result.inputProblemCounts.odometry);
    EXPECT_GT(result.fieldXStandardDeviationMeters, 1.0);
}

/**
 * A reset stamped "now" is usually a few milliseconds ahead of the newest odometry sample. It must wait for the odometry to reach it, on the
 * first batch and with a running graph, instead of faulting the localizer.
 */
TEST(LocalizerTest, resetAheadOfTheOdometryWaitsForIt) {
    Localizer firstBatchLocalizer(createConfig());
    CycleBatch firstBatch = createDrivingBatch(1, 0);
    firstBatch.resets.push_back(createReset(0.023, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(6, 3, 0))));
    const CycleResult firstResult = firstBatchLocalizer.process(firstBatch);
    const CycleResult secondResult = firstBatchLocalizer.process(createDrivingBatch(2, 0));

    EXPECT_FALSE(firstResult.isFaulted) << firstResult.faultMessage;
    EXPECT_FALSE(firstResult.hasPose);
    EXPECT_TRUE(secondResult.hasPose);
    EXPECT_NEAR(6, secondResult.fieldToRobot.x(), 1e-3);

    Localizer runningLocalizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 50);
    CycleBatch batch = createDrivingBatch(51, 0);
    batch.resets.push_back(createReset(1.023, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(6, 3, 0))));
    const CycleResult runningResult = runningLocalizer.process(batch);
    const CycleResult nextResult = runningLocalizer.process(createDrivingBatch(52, 0));

    EXPECT_FALSE(runningResult.isFaulted) << runningResult.faultMessage;
    EXPECT_NEAR(6, nextResult.fieldToRobot.x(), 1e-3);
}

/**
 * A reset at the newest odometry's own time is applied in the same batch, also where rounding puts the 50 Hz pose key a hair after that time.
 */
TEST(LocalizerTest, resetAtTheNewestOdometrysTimeIsAppliedAtOnce) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 50);
    for (int64_t cycle = 51; cycle <= 250; cycle++) {
        const double x = cycle % 2 == 0 ? 6 : 9;
        CycleBatch batch = createDrivingBatch(cycle, 0);
        batch.resets.push_back(createReset(batch.odometry.back().endTimeSeconds, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(x, 3, 0))));
        const CycleResult result = localizer.process(batch);
        ASSERT_TRUE(result.hasPose) << cycle;
        ASSERT_NEAR(x, result.fieldToRobot.x(), 1e-3) << cycle;
    }
}

/**
 * A reset stamped far ahead of the odometry has a wrong time. Kept, it would move the pose by surprise once the odometry reached it.
 */
TEST(LocalizerTest, resetFarAheadOfTheOdometryIsDroppedAndCounted) {
    const PoseReset farReset = createReset(2.5, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(6, 3, 0)));
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 50);

    CycleBatch batch = createDrivingBatch(51, 0);
    batch.resets.push_back(farReset);
    CycleResult result = localizer.process(batch);
    EXPECT_EQ(1, result.inputProblemCounts.resets);
    for (int64_t cycle = 52; cycle <= 150; cycle++)
        result = localizer.process(createDrivingBatch(cycle, 0));
    EXPECT_NEAR(3, result.fieldToRobot.x(), 1e-3);

    Localizer newLocalizer(createConfig());
    CycleBatch firstBatch = createDrivingBatch(1, 0);
    firstBatch.resets.push_back(farReset);
    EXPECT_EQ(1, newLocalizer.process(firstBatch).inputProblemCounts.resets);
}

/**
 * A frame newer than the odometry waits for it, and a reset in between does not lose it: it belongs to the new graph. One too far ahead is
 * rejected at once.
 */
TEST(LocalizerTest, framesAheadOfTheOdometryWaitForItEvenThroughAReset) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 50);
    TagFrame frame;
    frame.cameraID = 0;
    frame.captureTimeSeconds = 1.05;
    TagObservation tag;
    tag.tagID = 8;
    tag.cornersPixels = {600, 420, 640, 420, 640, 380, 600, 380};
    frame.tags = {tag};
    TagFrame tooNewFrame = frame;
    tooNewFrame.captureTimeSeconds = 1.5;

    CycleBatch batch = createDrivingBatch(51, 0);
    batch.tagFrames = {frame, tooNewFrame};
    const CycleResult firstResult = localizer.process(batch);
    ASSERT_EQ(1u, firstResult.frameReports.size());
    EXPECT_EQ(FrameDecision::REJECTED_TOO_NEW, firstResult.frameReports.front().decision);

    CycleBatch resetBatch = createDrivingBatch(52, 0);
    resetBatch.resets.push_back(createReset(1.03, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0))));
    EXPECT_TRUE(localizer.process(resetBatch).frameReports.empty());
    const CycleResult lastResult = localizer.process(createDrivingBatch(53, 0));
    ASSERT_EQ(1u, lastResult.frameReports.size());
    EXPECT_NEAR(1.05, lastResult.frameReports.front().captureTimeSeconds, 1e-9);
}

/**
 * A reset that arrives with the first step on a new clock, before the next step confirms that the clock changed, belongs to the new clock.
 * It must wait for the confirmation and then be placed, instead of being judged against the old clock and lost.
 */
TEST(LocalizerTest, resetDuringAClockChangeIsPlacedOnTheNewClock) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(), 0, 50);
    const OdometryStep step = createDrivingBatch(51, 0).odometry.front();

    CycleBatch jumpBatch;
    jumpBatch.cycleID = 51;
    OdometryStep jumpStep = step;
    jumpStep.startTimeSeconds += 50;
    jumpStep.endTimeSeconds += 50;
    jumpBatch.odometry.push_back(jumpStep);
    jumpBatch.resets.push_back(createReset(jumpStep.startTimeSeconds, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(9, 5, 0))));
    localizer.process(jumpBatch);

    CycleBatch confirmingBatch;
    confirmingBatch.cycleID = 52;
    OdometryStep confirmingStep = jumpStep;
    confirmingStep.startTimeSeconds = jumpStep.endTimeSeconds;
    confirmingStep.endTimeSeconds = jumpStep.endTimeSeconds + 0.004;
    confirmingBatch.odometry.push_back(confirmingStep);
    const CycleResult result = localizer.process(confirmingBatch);

    EXPECT_EQ(1, result.inputProblemCounts.odometryTimeJumps);
    EXPECT_EQ(0, result.inputProblemCounts.resets);
    ASSERT_TRUE(result.hasPose);
    EXPECT_NEAR(9, result.fieldToRobot.x(), 1e-3);
}

/**
 * A user reset older than a reinit's candidates is older evidence. It must not undo the reinit when the buffered batches are replayed.
 */
TEST(LocalizerTest, reinitIsNotUndoneByAnOlderResetInTheBuffer) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 325);

    CycleBatch batch = createDrivingBatch(326, 0);
    const gtsam::Pose3 candidatePose(gtsam::Rot3(), gtsam::Point3(4, 2, 0));
    batch.poseCandidates = {createCandidate(0, 6.46, candidatePose), createCandidate(1, 6.47, candidatePose),
                            createCandidate(0, 6.47, candidatePose)};
    batch.shouldReinit = true;
    batch.resets.push_back(createReset(6.02, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(9, 5, 0))));
    const CycleResult result = localizer.process(batch);

    ASSERT_EQ(1u, result.reinitEvents.size());
    EXPECT_NEAR(4, result.fieldToRobot.x(), 0.01);
    EXPECT_NEAR(2, result.fieldToRobot.y(), 0.01);
}

TEST(ReinitManagerTest, candidateMustMovePlausiblyFromItsCamerasPreviousOne) {
    const PoseCandidate previous = createCandidate(0, 1.0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2, 2, 0)));

    EXPECT_TRUE(ReinitManager::isPlausibleMotion(previous, createCandidate(0, 1.1, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2.6, 2, 0))), 6, 0.1));
    EXPECT_FALSE(ReinitManager::isPlausibleMotion(previous, createCandidate(0, 1.02, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0))), 6, 0.1));
}

/**
 * A candidate that jumped further from its camera's previous one than the robot can move (here 3 m in 20 ms, as from a misread tag ID) is
 * not trusted, even when another camera agrees with it. Without the jump, the same three candidates reinit the pose.
 */
TEST(ReinitManagerTest, candidateThatJumpedFromItsCamerasPreviousOneIsNotTrusted) {
    const auto runRequestedReinit = [](double jumpMeters) {
        Localizer localizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 325);
        CycleBatch batch = createDrivingBatch(326, 0);
        const gtsam::Pose3 previousPose(gtsam::Rot3(), gtsam::Point3(4, 2, 0));
        const gtsam::Pose3 jumpedPose(gtsam::Rot3(), gtsam::Point3(4 + jumpMeters, 2, 0));
        batch.poseCandidates = {createCandidate(0, 6.46, previousPose), createCandidate(0, 6.48, jumpedPose), createCandidate(1, 6.48, jumpedPose)};
        batch.shouldReinit = true;
        return localizer.process(batch);
    };

    const CycleResult withoutJump = runRequestedReinit(0);
    ASSERT_EQ(1u, withoutJump.reinitEvents.size());
    EXPECT_NEAR(4, withoutJump.fieldToRobot.x(), 0.01);
    EXPECT_TRUE(runRequestedReinit(3).reinitEvents.empty());
}

/**
 * A camera that sends candidates without its corners skips the corner checks, so a single tag's flipped solution, which repeats frame after
 * frame and agrees with itself, is told apart only by its heading: it must not reinit the pose when its heading is far from the gyro's.
 */
TEST(ReinitManagerTest, singleTagCandidateWithoutCornersMustFitTheGyroHeading) {
    const auto runRequestedReinit = [](double candidateYawRadians) {
        Localizer localizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 325);
        CycleBatch batch = createDrivingBatch(326, 0);
        const gtsam::Pose3 candidatePose(gtsam::Rot3::Yaw(candidateYawRadians), gtsam::Point3(4, 2, 0));
        for (const double timeSeconds : {6.46, 6.47, 6.48}) {
            PoseCandidate candidate = createCandidate(0, timeSeconds, candidatePose);
            candidate.tagCount = 1;
            candidate.ambiguity = 0.05;
            batch.poseCandidates.push_back(candidate);
        }
        batch.shouldReinit = true;
        return localizer.process(batch);
    };

    const CycleResult fittingHeading = runRequestedReinit(0.02);
    ASSERT_EQ(1u, fittingHeading.reinitEvents.size());
    EXPECT_NEAR(4, fittingHeading.fieldToRobot.x(), 0.01);
    EXPECT_TRUE(runRequestedReinit(1.0).reinitEvents.empty());
}

namespace {
    /** @return a tag as the config's camera 0 sees it from a robot pose, without noise */
    TagObservation observeTag(const LocalizerConfig &config, int tagID, const gtsam::Pose3 &fieldToRobot) {
        const double halfSizeMeters = config.tags.at(tagID).sizeMeters / 2;
        const Eigen::Vector3d cornersInTagFrame[] = {{0, -halfSizeMeters, -halfSizeMeters}, {0, halfSizeMeters, -halfSizeMeters},
                                                     {0, halfSizeMeters, halfSizeMeters}, {0, -halfSizeMeters, halfSizeMeters}};
        TagObservation tag;
        tag.tagID = tagID;
        for (int corner = 0; corner < 4; corner++) {
            ReprojectionFactor::Measurement measurement;
            measurement.cornerInTagFrame = cornersInTagFrame[corner];
            const Eigen::Vector2d pixel = ReprojectionFactor::predictPixel(fieldToRobot, measurement, config.tags.at(tagID).fieldToTag,
                                                                           config.cameras.at(0).robotToCamera, config.cameras.at(0).intrinsics,
                                                                           0).value();
            tag.cornersPixels[corner * 2] = pixel.x();
            tag.cornersPixels[corner * 2 + 1] = pixel.y();
        }
        return tag;
    }

    const gtsam::Pose3 TWO_TAGS_POSE(gtsam::Rot3::Yaw(3.14159265358979323846 / 2), gtsam::Point3(12.27, 0.43, 0));

    /** @return a config with two tags, 1.5 m apart, both in camera 0's view from TWO_TAGS_POSE */
    LocalizerConfig createTwoTagsConfig() {
        LocalizerConfig config = createConfig();
        config.tags[9].fieldToTag = gtsam::Pose3(config.tags.at(8).fieldToTag.rotation(), gtsam::Point3(10.77, 3.43, 1.12));
        return config;
    }

    /**
     * @return a batch with three frames that see both tags, each with a single-tag candidate solved from the tag given for it: right about
     * that tag, and turned about it by the given angle
     */
    CycleBatch createTwoTagsBatch(const LocalizerConfig &config, int64_t cycleID, const std::array<int, 3> &solvedTagIDs, double turnRadians) {
        CycleBatch batch = createDrivingBatch(cycleID, 0);
        for (size_t i = 0; i < solvedTagIDs.size(); i++) {
            TagFrame frame;
            frame.cameraID = 0;
            frame.captureTimeSeconds = cycleID * LOOP_PERIOD_SECONDS - 0.016 + 0.005 * static_cast<double>(i);
            frame.tags = {observeTag(config, 8, TWO_TAGS_POSE), observeTag(config, 9, TWO_TAGS_POSE)};
            const gtsam::Point3 tagPosition = config.tags.at(solvedTagIDs[i]).fieldToTag.translation();
            const gtsam::Pose3 turn = gtsam::Pose3(gtsam::Rot3(), tagPosition) * gtsam::Pose3(gtsam::Rot3::Yaw(turnRadians), gtsam::Point3(0, 0, 0)) *
                                      gtsam::Pose3(gtsam::Rot3(), -tagPosition);
            PoseCandidate candidate = createCandidate(0, frame.captureTimeSeconds, turn * TWO_TAGS_POSE);
            candidate.tagCount = 1;
            candidate.ambiguity = 0.05;
            batch.tagFrames.push_back(frame);
            batch.poseCandidates.push_back(candidate);
        }
        return batch;
    }
}

/**
 * A single tag's solve gets the robot's heading a few degrees wrong, and with it the place, turned about the tag. Turned back to the gyro's
 * heading about the tag it was solved from, also when that is not the frame's first tag, it is right.
 */
TEST(ReinitManagerTest, singleTagCandidateIsTurnedToTheGyroHeadingAboutItsOwnTag) {
    const LocalizerConfig config = createTwoTagsConfig();
    for (const int solvedTagID : {8, 9}) {
        Localizer localizer(config);
        CycleBatch firstBatch = createDrivingBatch(1, 0);
        firstBatch.resets.push_back(createReset(0, gtsam::Pose3(TWO_TAGS_POSE.rotation(), TWO_TAGS_POSE.translation() + gtsam::Point3(-1, 0, 0))));
        localizer.process(firstBatch);
        for (int64_t cycle = 2; cycle <= 10; cycle++)
            localizer.process(createDrivingBatch(cycle, 0));
        CycleBatch batch = createTwoTagsBatch(config, 11, {solvedTagID, solvedTagID, solvedTagID}, 0.1);
        batch.shouldReinit = true;
        const CycleResult result = localizer.process(batch);

        ASSERT_EQ(1u, result.reinitEvents.size()) << "tag " << solvedTagID;
        EXPECT_LT((result.fieldToRobot.translation() - TWO_TAGS_POSE.translation()).norm(), 0.01) << "tag " << solvedTagID;
    }
}

/**
 * A frame that sees two tags does not make a candidate solved from one of them evidence of both: without a pose, the candidates themselves
 * must come from different tags.
 */
TEST(ReinitManagerTest, candidatesOfOneTagDoNotStartTheGraphWhenTheirFramesSeeAnother) {
    const LocalizerConfig config = createTwoTagsConfig();
    const auto start = [&config](const std::array<int, 3> &solvedTagIDs) {
        Localizer localizer(config);
        for (int64_t cycle = 1; cycle <= 10; cycle++)
            localizer.process(createDrivingBatch(cycle, 0));
        return localizer.process(createTwoTagsBatch(config, 11, solvedTagIDs, 0.01));
    };

    EXPECT_FALSE(start({9, 9, 9}).hasPose);
    const CycleResult startedByBoth = start({9, 8, 9});
    ASSERT_TRUE(startedByBoth.hasPose);
    EXPECT_LT((startedByBoth.fieldToRobot.translation() - TWO_TAGS_POSE.translation()).norm(), 0.05);
}

/**
 * A frame's corners reproject exactly from the pose they were taken at, and far off from a pose turned by 3 degrees.
 */
TEST(LocalizerCoreTest, frameReprojectsOnlyFromItsOwnPose) {
    const LocalizerConfig config = createConfig();
    const LocalizerCore core(config);
    const gtsam::Pose3 truePose(gtsam::Rot3::Yaw(3.14159265358979323846 / 2), gtsam::Point3(12.27, 0.43, 0));
    TagFrame frame;
    frame.cameraID = 0;
    frame.tags.push_back(observeTag(config, 8, truePose));

    EXPECT_NEAR(0, core.calculateReprojectionErrorPixels(frame, truePose).value(), 1e-6);
    EXPECT_GT(core.calculateReprojectionErrorPixels(frame, truePose * gtsam::Pose3(gtsam::Rot3::Yaw(0.05), gtsam::Point3::Zero())).value(), 20);
    EXPECT_NEAR(std::hypot(3.0, 1.12), core.calculateMeanTagDistanceMeters(frame, truePose).value(), 1e-6);
}

/**
 * A known odometry scale (set by hand, frozen after learning, or loaded from a map) must scale the motion in the graph, not only in the
 * pose output.
 */
TEST(LocalizerTest, fixedOdometryScaleIsApplied) {
    LocalizerConfig config = createConfig();
    config.odometryScale = 2.0;
    Localizer localizer(config);
    CycleBatch firstBatch = createDrivingBatch(1, 1);
    firstBatch.resets.push_back(createReset(0, gtsam::Pose3()));
    localizer.process(firstBatch);

    CycleResult result;
    for (int64_t cycle = 2; cycle <= 50; cycle++)
        result = localizer.process(createDrivingBatch(cycle, 1));

    EXPECT_NEAR(2.0, result.fieldToRobot.x(), 1e-3);
    ASSERT_TRUE(localizer.getPoseAt(0.5).has_value());
    EXPECT_NEAR(1.0, localizer.getPoseAt(0.5)->x(), 1e-3);
}

namespace {
    LocalizerConfig createLearningConfig() {
        LocalizerConfig config = createConfig();
        config.tagEstimation = TagEstimationConfig::createLearn();
        return config;
    }

    void driveLocalizer(Localizer &localizer, const gtsam::Pose3 &startPose, double metersPerSecond, int64_t cycleCount) {
        CycleBatch firstBatch = createDrivingBatch(1, metersPerSecond);
        firstBatch.resets.push_back(createReset(0, startPose));
        localizer.process(firstBatch);
        for (int64_t cycle = 2; cycle <= cycleCount; cycle++)
            localizer.process(createDrivingBatch(cycle, metersPerSecond));
    }
}

/**
 * Robot code may hold the freeze flag for several cycles, and a freeze can come in a cycle without odometry. The pose must stay, every cycle,
 * and the frozen map must still be there to save.
 */
TEST(LocalizerTest, freezeKeepsThePoseWhenHeldOrWithoutOdometry) {
    Localizer localizer(createLearningConfig());
    driveLocalizer(localizer, gtsam::Pose3(), 1, 50);

    std::vector<CycleResult> results;
    for (int64_t cycle = 51; cycle <= 60; cycle++) {
        CycleBatch batch = createDrivingBatch(cycle, 1);
        if (cycle == 52)
            batch.odometry.clear();
        batch.shouldFreezeMap = cycle <= 53;
        results.push_back(localizer.process(batch));
    }

    for (const CycleResult &result : results)
        EXPECT_TRUE(result.hasPose) << result.cycleID;
    // One loop of odometry was missing, and the gap it left is bridged without motion.
    EXPECT_NEAR(1.18, results.back().fieldToRobot.x(), 0.01);
    EXPECT_FALSE(localizer.exportMap().estimatedQuantities.empty());
}

/**
 * A reinit requested in the same cycle as a freeze must still happen: the frozen graph keeps the odometry history the candidates need.
 */
TEST(LocalizerTest, reinitRequestedWithAFreezeIsNotLost) {
    Localizer localizer(createLearningConfig());
    driveLocalizer(localizer, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 2, 0)), 0, 325);

    CycleBatch batch = createDrivingBatch(326, 0);
    const gtsam::Pose3 candidatePose(gtsam::Rot3(), gtsam::Point3(4, 2, 0));
    batch.poseCandidates = {createCandidate(0, 6.495, candidatePose), createCandidate(1, 6.500, candidatePose),
                            createCandidate(0, 6.505, candidatePose)};
    batch.shouldReinit = true;
    batch.shouldFreezeMap = true;
    const CycleResult result = localizer.process(batch);

    ASSERT_EQ(1u, result.reinitEvents.size());
    EXPECT_NEAR(4, result.fieldToRobot.x(), 0.01);
}

TEST(LocalizerTest, newestResetWinsBeforeAnyOdometry) {
    Localizer localizer(createConfig());
    CycleBatch resetBatch;
    resetBatch.cycleID = 1;
    resetBatch.resets.push_back(createReset(0.01, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(9, 5, 0))));
    resetBatch.resets.push_back(createReset(0.005, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2, 2, 0))));
    localizer.process(resetBatch);

    const CycleResult result = localizer.process(createDrivingBatch(1, 0));

    ASSERT_TRUE(result.hasPose);
    EXPECT_NEAR(9, result.fieldToRobot.x(), 1e-3);
}

TEST(LocalizerTest, invalidConfigsFaultInsteadOfCrashingOrPassing) {
    const auto expectFault = [](const std::string &name, auto mutate) {
        LocalizerConfig config = createConfig();
        mutate(config);
        Localizer localizer(config);
        EXPECT_TRUE(localizer.isFaulted()) << name;
        const CycleResult result = localizer.process(createDrivingBatch(1, 0));
        EXPECT_TRUE(result.isFaulted) << name;
    };
    expectFault("relinearizeSkip=0", [](LocalizerConfig &c) { c.relinearizeSkip = 0; });
    expectFault("frameGateProbability=0", [](LocalizerConfig &c) { c.frameGateProbability = 0.0; });
    expectFault("frameGateProbability=1", [](LocalizerConfig &c) { c.frameGateProbability = 1.0; });
    expectFault("frameGateProbability=NaN", [](LocalizerConfig &c) { c.frameGateProbability = std::numeric_limits<double>::quiet_NaN(); });
    expectFault("huberThreshold=-1", [](LocalizerConfig &c) { c.huberThreshold = -1.0; });
    expectFault("planarHeightStd=0", [](LocalizerConfig &c) { c.planarHeightStandardDeviationMeters = 0.0; });
    expectFault("odometryScale=+Inf", [](LocalizerConfig &c) { c.odometryScale = std::numeric_limits<double>::infinity(); });
    expectFault("tag.sizeMeters=+Inf", [](LocalizerConfig &c) { c.tags[8].sizeMeters = std::numeric_limits<double>::infinity(); });
    expectFault("camera.intrinsics[cx]=NaN", [](LocalizerConfig &c) { c.cameras[0].intrinsics(2) = std::numeric_limits<double>::quiet_NaN(); });
    expectFault("tag.fieldToTag=NaN", [](LocalizerConfig &c) {
        c.tags[8].fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(std::numeric_limits<double>::quiet_NaN(), 0, 0));
    });
    expectFault("tag.fieldToTag=zeroMatrix", [](LocalizerConfig &c) {
        c.tags[8].fieldToTag = gtsam::Pose3(gtsam::Rot3(gtsam::Matrix3::Zero()), gtsam::Point3(1, 2, 1));
    });
    expectFault("maximumSpeed=+Inf", [](LocalizerConfig &c) { c.maximumSpeedMetersPerSecond = std::numeric_limits<double>::infinity(); });
}

/**
 * One invalid value per check of the config, each of which must fault with a message that names the value.
 */
TEST(LocalizerTest, everyInvalidConfigValueFaultsWithAMessageThatNamesIt) {
    const double notANumber = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();
    struct InvalidValue {
        std::string name;
        std::function<void(LocalizerConfig &)> mutate;
    };
    const std::vector<InvalidValue> invalidValues = {
            {"fieldLengthMeters", [=](LocalizerConfig &config) { config.fieldLengthMeters = 0; }},
            {"fieldWidthMeters", [=](LocalizerConfig &config) { config.fieldWidthMeters = infinity; }},
            {"poseKeyRateHertz", [=](LocalizerConfig &config) { config.poseKeyRateHertz = -50; }},
            {"poseKeyRateHertz must be at most 250", [=](LocalizerConfig &config) { config.poseKeyRateHertz = 5000; }},
            {"smootherLagSeconds", [=](LocalizerConfig &config) { config.smootherLagSeconds = notANumber; }},
            {"smootherLagSeconds must hold at least 5 poses", [=](LocalizerConfig &config) { config.smootherLagSeconds = 0.05; }},
            {"degradedAfterSeconds", [=](LocalizerConfig &config) { config.degradedAfterSeconds = -1; }},
            {"lostAfterSeconds", [=](LocalizerConfig &config) { config.lostAfterSeconds = notANumber; }},
            {"degradedAfterSeconds must be below lostAfterSeconds", [=](LocalizerConfig &config) { config.lostAfterSeconds = config.degradedAfterSeconds; }},
            {"maximumFrameWaitSeconds", [=](LocalizerConfig &config) { config.maximumFrameWaitSeconds = infinity; }},
            {"planarTiltStandardDeviationRadians", [=](LocalizerConfig &config) { config.planarTiltStandardDeviationRadians = 0; }},
            {"gyroTilt.heightStandardDeviationMeters", [=](LocalizerConfig &config) { config.gyroTilt.heightStandardDeviationMeters = 0; }},
            {"gyroTilt.tiltStandardDeviationRadians", [=](LocalizerConfig &config) { config.gyroTilt.tiltStandardDeviationRadians = NAN; }},
            {"minimumStandardDeviation", [=](LocalizerConfig &config) { config.minimumStandardDeviation = 0; }},
            {"minimumStandardDeviation must be at least 1e-9", [=](LocalizerConfig &config) { config.minimumStandardDeviation = 1e-200; }},
            {"maximumStandardDeviation", [=](LocalizerConfig &config) { config.maximumStandardDeviation = notANumber; }},
            {"minimumStandardDeviation must be below maximumStandardDeviation",
             [=](LocalizerConfig &config) { config.maximumStandardDeviation = config.minimumStandardDeviation; }},
            {"maximumOdometryStepSeconds", [=](LocalizerConfig &config) { config.maximumOdometryStepSeconds = 0; }},
            {"maximumOdometryStepMeters", [=](LocalizerConfig &config) { config.maximumOdometryStepMeters = -1; }},
            {"maximumOdometryStepRadians", [=](LocalizerConfig &config) { config.maximumOdometryStepRadians = notANumber; }},
            {"maximumAbsolutePixel", [=](LocalizerConfig &config) { config.maximumAbsolutePixel = 0; }},
            {"maximumAbsoluteFieldCoordinateMeters", [=](LocalizerConfig &config) { config.maximumAbsoluteFieldCoordinateMeters = 0; }},
            {"maximumOdometryGapSeconds", [=](LocalizerConfig &config) { config.maximumOdometryGapSeconds = 0; }},
            {"maximumAngularSpeedRadiansPerSecond", [=](LocalizerConfig &config) { config.maximumAngularSpeedRadiansPerSecond = infinity; }},
            {"covarianceIntervalSeconds", [=](LocalizerConfig &config) { config.covarianceIntervalSeconds = -0.1; }},
            {"estimationReportIntervalSeconds", [=](LocalizerConfig &config) { config.estimationReportIntervalSeconds = infinity; }},
            {"estimationUpdateIntervalSeconds", [=](LocalizerConfig &config) { config.estimationUpdateIntervalSeconds = notANumber; }},
            {"odometryScalePriorStandardDeviation", [=](LocalizerConfig &config) {
                config.odometryScaleMode = EstimationMode::ESTIMATED;
                config.odometryScalePriorStandardDeviation = 0;
            }},
            {"reinit.rewindBufferSeconds", [=](LocalizerConfig &config) { config.reinit.rewindBufferSeconds = infinity; }},
            {"reinit.candidateWindowSeconds", [=](LocalizerConfig &config) { config.reinit.candidateWindowSeconds = 0; }},
            {"reinit.agreementDistanceMeters", [=](LocalizerConfig &config) { config.reinit.agreementDistanceMeters = infinity; }},
            {"reinit.agreementAngleRadians", [=](LocalizerConfig &config) { config.reinit.agreementAngleRadians = 0; }},
            {"reinit.minimumAgreeingCandidates", [=](LocalizerConfig &config) { config.reinit.minimumAgreeingCandidates = 0; }},
            {"reinit.maximumSingleTagAmbiguity", [=](LocalizerConfig &config) { config.reinit.maximumSingleTagAmbiguity = -0.1; }},
            {"reinit.singleTagHeadingToleranceRadians", [=](LocalizerConfig &config) { config.reinit.singleTagHeadingToleranceRadians = notANumber; }},
            {"reinit.maximumCandidateTagDistanceMeters", [=](LocalizerConfig &config) { config.reinit.maximumCandidateTagDistanceMeters = 0; }},
            {"reinit.maximumCandidateReprojectionErrorPixels",
             [=](LocalizerConfig &config) { config.reinit.maximumCandidateReprojectionErrorPixels = notANumber; }},
            {"reinit.headingCorrectionMinimumAngleRadians", [=](LocalizerConfig &config) { config.reinit.headingCorrectionMinimumAngleRadians = -1; }},
            {"reinit.headingCorrectionMinimumSpanSeconds",
             [=](LocalizerConfig &config) { config.reinit.headingCorrectionMinimumSpanSeconds = notANumber; }},
            {"reinit.cooldownSeconds", [=](LocalizerConfig &config) { config.reinit.cooldownSeconds = -1; }},
            {"reinit.contradictionSeconds", [=](LocalizerConfig &config) { config.reinit.contradictionSeconds = notANumber; }},
            {"reinit.positionStandardDeviationMeters", [=](LocalizerConfig &config) { config.reinit.positionStandardDeviationMeters = 0; }},
            {"reinit.headingStandardDeviationRadians", [=](LocalizerConfig &config) { config.reinit.headingStandardDeviationRadians = infinity; }},
            {"tagEstimation.priorAngleStandardDeviationRadians", [=](LocalizerConfig &config) {
                config.tagEstimation.mode = EstimationMode::ESTIMATED;
                config.tagEstimation.priorAngleStandardDeviationRadians = 0;
            }},
            {"pixel standard deviation", [=](LocalizerConfig &config) { config.cameras[0].pixelStandardDeviation = 0; }},
            {"time offset", [=](LocalizerConfig &config) { config.cameras[0].timeOffsetSeconds = notANumber; }},
            {"invalid mount pose", [=](LocalizerConfig &config) {
                config.cameras[0].robotToCamera = gtsam::Pose3(gtsam::Rot3(2 * gtsam::Matrix3::Identity()), gtsam::Point3(0.3, 0, 0.5));
            }},
            {"estimated mount", [=](LocalizerConfig &config) {
                config.cameras[0].mountMode = EstimationMode::ESTIMATED;
                config.cameras[0].mountPriorStandardDeviations.yaw = 0;
            }},
    };

    for (const InvalidValue &invalidValue : invalidValues) {
        LocalizerConfig config = createConfig();
        invalidValue.mutate(config);
        const Localizer localizer(config);
        EXPECT_TRUE(localizer.isFaulted()) << invalidValue.name;
        // The Java runner tells a config that cannot create a localizer from other faults by this start of the message.
        EXPECT_EQ(0u, localizer.getFaultMessage().find("Invalid config: ")) << localizer.getFaultMessage();
        EXPECT_NE(std::string::npos, localizer.getFaultMessage().find(invalidValue.name)) << localizer.getFaultMessage();
    }
}

TEST(LocalizerTest, anInvalidMapFaultsWithAMessageThatSaysSo) {
    MapState map;
    map.tags[8].sizeMeters = -1;

    const Localizer localizer(createConfig(), map);

    EXPECT_TRUE(localizer.isFaulted());
    // The Java runner tells a map that cannot create a localizer from other faults by this start of the message.
    EXPECT_EQ(0u, localizer.getFaultMessage().find("Invalid map: ")) << localizer.getFaultMessage();
}

/**
 * A mount is not a place on the field, so the limit on field coordinates does not apply to it.
 */
TEST(LocalizerTest, aCameraMountIsNotHeldToTheFieldCoordinateLimit) {
    LocalizerConfig config = createConfig();
    config.maximumAbsoluteFieldCoordinateMeters = 30;
    config.cameras[0].robotToCamera = gtsam::Pose3(config.cameras[0].robotToCamera.rotation(), gtsam::Point3(40, 0, 0.5));

    const Localizer localizer(config);

    EXPECT_FALSE(localizer.isFaulted()) << localizer.getFaultMessage();
}

TEST(LocalizerTest, anInfiniteUpperLimitTurnsItsCheckOff) {
    const double infinity = std::numeric_limits<double>::infinity();
    LocalizerConfig config = createConfig();
    config.lostAfterSeconds = infinity;
    config.huberThreshold = infinity;
    config.maximumStandardDeviation = infinity;
    config.maximumOdometryStepSeconds = infinity;
    config.maximumAbsolutePixel = infinity;
    config.reinit.headingCorrectionMinimumAngleRadians = infinity;
    config.reinit.cooldownSeconds = infinity;
    Localizer localizer(config);
    EXPECT_FALSE(localizer.isFaulted()) << localizer.getFaultMessage();

    CycleBatch batch = createDrivingBatch(1, 0);
    batch.resets.push_back(createReset(0.0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2, 2, 0))));
    const CycleResult result = localizer.process(batch);
    EXPECT_FALSE(result.isFaulted) << result.faultMessage;
    EXPECT_TRUE(result.hasPose);
}

TEST(LocalizerTest, poseCovariancePropagatesAcrossOdometryGapBeforeCovarianceTick) {
    LocalizerConfig config = createConfig();
    config.covarianceIntervalSeconds = 0.1;
    config.maximumSpeedMetersPerSecond = 6.0;
    Localizer localizer(config);

    CycleBatch firstBatch = createDrivingBatch(1, 0);
    firstBatch.resets.push_back(createReset(0.0, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2, 2, 0))));
    const CycleResult beforeGap = localizer.process(firstBatch);
    ASSERT_TRUE(beforeGap.hasPose);
    ASSERT_LT(beforeGap.fieldXStandardDeviationMeters, 0.02);

    // 60 ms odometry gap inside the 100 ms covariance tick interval (0.020 s -> 0.080 s).
    CycleBatch gapBatch;
    gapBatch.cycleID = 2;
    gapBatch.cycleTimeSeconds = 0.084;
    OdometryStep afterGapStep = createDrivingBatch(1, 0).odometry.front();
    afterGapStep.startTimeSeconds = 0.080;
    afterGapStep.endTimeSeconds = 0.084;
    gapBatch.odometry.push_back(afterGapStep);
    const CycleResult afterGap = localizer.process(gapBatch);

    ASSERT_TRUE(afterGap.hasPose);
    EXPECT_EQ(1, afterGap.inputProblemCounts.odometryGaps);
    EXPECT_GT(afterGap.fieldXStandardDeviationMeters, 0.30);
}

TEST(LocalizerTest, twoCameraReinitClusterWinsOverIneligibleSingleCameraTie) {
    Localizer localizer = createDrivenLocalizer(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2, 2, 0)), 0, 10);
    CycleBatch batch = createDrivingBatch(11, 0);
    batch.shouldReinit = true;
    const gtsam::Pose3 singleCamPose(gtsam::Rot3(), gtsam::Point3(9, 4, 0));
    const gtsam::Pose3 twoCamPose(gtsam::Rot3(), gtsam::Point3(6, 3, 0));
    // Two candidates from camera 0 (ineligible when minimumAgreeingCandidates == 3) precede two from cameras 1 and 2 (eligible).
    batch.poseCandidates = {
            createCandidate(0, 0.210, singleCamPose),
            createCandidate(0, 0.214, singleCamPose),
            createCandidate(1, 0.212, twoCamPose),
            createCandidate(2, 0.216, twoCamPose)
    };

    const CycleResult result = localizer.process(batch);

    ASSERT_EQ(1u, result.reinitEvents.size());
    EXPECT_NEAR(6.0, result.fieldToRobot.x(), 0.05);
    EXPECT_NEAR(3.0, result.fieldToRobot.y(), 0.05);
}

TEST(LocalizerTest, invalidMapStateValuesAndAsymmetricCovarianceAreRefused) {
    MapState infScale;
    infScale.odometryScale = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(infScale.findError().empty());

    MapState nanTag;
    nanTag.tags[1] = {gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(std::numeric_limits<double>::quiet_NaN(), 0, 0)), 0.1651};
    EXPECT_FALSE(nanTag.findError().empty());

    MapState asymmetricCovariance;
    asymmetricCovariance.tags[1] = {gtsam::Pose3(), 0.1651};
    asymmetricCovariance.estimatedQuantities = {{QuantityKind::TAG_POSE, 1}};
    asymmetricCovariance.priorStandardDeviations = gtsam::Vector::Constant(6, 0.1);
    asymmetricCovariance.covariance = gtsam::Matrix::Identity(6, 6);
    asymmetricCovariance.covariance(0, 5) = 1e9;
    EXPECT_FALSE(asymmetricCovariance.findError().empty());
}

/**
 * The way Eigen splits large products changes their last digits, so it must not follow the caches of the core the process started on: on a
 * processor with two kinds of cores, a replay would differ from run to run.
 */
TEST(LocalizerTest, resultsDoNotDependOnTheProcessorsCaches) {
    EXPECT_FALSE(Localizer(createConfig()).isFaulted());

    EXPECT_EQ(Eigen::internal::defaultL1CacheSize, Eigen::l1CacheSize());
    EXPECT_EQ(Eigen::internal::defaultL2CacheSize, Eigen::l2CacheSize());
    EXPECT_EQ(Eigen::internal::defaultL3CacheSize, Eigen::l3CacheSize());
}
