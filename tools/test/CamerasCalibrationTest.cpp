#include "CamerasCalibration.h"
#include "SegmentRun.h"
#include "TestOutput.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    /** The mount errors the robot code starts with, different for each camera, as CAD and a hand-built robot give. */
    gtsam::Pose3 createMountError(int cameraID) {
        const double sign = cameraID % 2 == 0 ? 1 : -1;
        return gtsam::Pose3(gtsam::Rot3::Ypr(sign * 1.5 * DEGREES, -1.0 * DEGREES, sign * 0.7 * DEGREES),
                            gtsam::Point3(0.015 * sign, -0.012, 0.01 * sign));
    }

    double getAngleDegrees(const gtsam::Pose3 &error) {
        return gtsam::Rot3::Logmap(error.rotation()).norm() / DEGREES;
    }

    struct HomeCalibration {
        simulator::ScenarioConfig scenario;
        CamerasCalibrationResult result;
    };

    /**
     * Records a minute at home with every camera mount off by a centimeter or two and a degree or two, and calibrates the cameras.
     */
    HomeCalibration calibrateAtHome(double camera0ClockOffsetSeconds, const CamerasOptions &options, double camera2ClockOffsetSeconds = 0) {
        HomeCalibration calibration;
        calibration.scenario = createHomeScenario(60);
        calibration.scenario.cameras[0].clockOffsetSeconds = camera0ClockOffsetSeconds;
        calibration.scenario.cameras[2].clockOffsetSeconds = camera2ClockOffsetSeconds;
        LocalizerConfig robotConfig = createHomeRobotConfig(calibration.scenario);
        for (auto &[cameraID, camera] : robotConfig.cameras)
            camera.robotToCamera = camera.robotToCamera * createMountError(cameraID);
        const simulator::SimulationResult run = simulator::Simulation::run(calibration.scenario, robotConfig);
        // The log, for running the executable on it by hand.
        writeBatchFile(createSegment(run, robotConfig, "home"), "home-calibration.batches");
        std::ostringstream log;
        std::string errorMessage;
        const std::optional<CamerasCalibrationResult> result = calibrateCameras({createSegment(run, robotConfig, "home")}, {robotConfig},
                                                                                options, CalibrationSettings(), log, errorMessage);
        EXPECT_TRUE(result.has_value()) << errorMessage << "\n" << log.str();
        if (result.has_value())
            calibration.result = result.value();
        return calibration;
    }

    bool hasWarningAbout(const CamerasCalibrationResult &result, const std::string &text) {
        for (const std::string &warning : result.warnings)
            if (warning.find(text) != std::string::npos)
                return true;
        return false;
    }
}

/**
 * The home calibration: every camera's mount starts a centimeter or two and a degree or two off. Against one trusted tag, with two other
 * tags in view that no layout places, the mounts come back to 2 mm and 0.1 degrees, which a camera needs for centimeter localization at
 * field distances, and the other tags are placed to a centimeter.
 */
TEST(CamerasCalibrationTest, mountsAreRecoveredAgainstOneTrustedTag) {
    const HomeCalibration calibration = calibrateAtHome(0, CamerasOptions());
    std::cout << formatCamerasReport(calibration.result);

    // One log: checked on its two halves, each calibrated alone and held out in turn.
    EXPECT_TRUE(calibration.result.isConfirmed) << calibration.result.confirmation;
    for (const auto &[cameraID, camera] : calibration.result.cameras) {
        EXPECT_EQ(camera.validationFoldCount, 2u) << cameraID;
        EXPECT_LT(camera.heldOutRmsPixels, camera.startHeldOutRmsPixels) << cameraID;
    }
    ASSERT_EQ(calibration.scenario.cameras.size(), calibration.result.cameras.size());
    for (const simulator::SimulatedCamera::Config &trueCamera : calibration.scenario.cameras) {
        const CameraCalibration &camera = calibration.result.cameras.at(trueCamera.cameraID);
        const gtsam::Pose3 startError = trueCamera.robotToCamera.between(camera.startMount);
        const gtsam::Pose3 error = trueCamera.robotToCamera.between(camera.mount);
        std::printf("[cameras] camera %d: mount %.2f mm, %.3f deg (from %.1f mm, %.2f deg)\n", trueCamera.cameraID,
                    error.translation().norm() * 1000, getAngleDegrees(error), startError.translation().norm() * 1000, getAngleDegrees(startError));

        ASSERT_GT(startError.translation().norm(), 3 * 0.002) << "premise: the mount starts off";
        ASSERT_GT(getAngleDegrees(startError), 3 * 0.1) << "premise: the mount starts off";
        EXPECT_TRUE(camera.isCalibrated) << camera.notCalibratedReason;
        EXPECT_LT(error.translation().norm(), 0.002);
        EXPECT_LT(getAngleDegrees(error), 0.1);
        EXPECT_LT(camera.finalRmsPixels, camera.startRmsPixels);
        EXPECT_GT(camera.inPlaceTurnLeftRadians, 10 * DEGREES);
        EXPECT_GT(camera.inPlaceTurnRightRadians, 10 * DEGREES);
    }
    EXPECT_EQ(2u, calibration.result.otherTags.size()) << "both other tags are placed from their sightings";
    for (const auto &[tagID, pose] : calibration.result.otherTags)
        EXPECT_LT((pose.translation() - calibration.scenario.trueLayout.tags.at(tagID).fieldToTag.translation()).norm(), 0.01) << tagID;
    EXPECT_FALSE(hasWarningAbout(calibration.result, "look about")) << "no camera is late here";
}

/**
 * A robot that crosses a bump every 6 s while it is calibrated. With the frames of those moments left out, as the command does, the mounts come
 * back whatever the gyro's level. With tilting allowed, they come back too, but only as exact as the gyro is level.
 */
TEST(CamerasCalibrationTest, aLogWithBumpsCalibratesWithAndWithoutItsTiltingFrames) {
    const auto getWorstAngleDegrees = [](bool isTiltingAllowed, double gyroErrorRadians) {
        simulator::ScenarioConfig scenario = createHomeScenario(60);
        scenario.gyroTiltErrorRadians = gyroErrorRadians;
        for (double startTimeSeconds = 4; startTimeSeconds < 56; startTimeSeconds += 6) {
            simulator::ScenarioConfig::Bump bump;
            bump.startTimeSeconds = startTimeSeconds;
            bump.durationSeconds = 1.2;
            bump.peakPitchRadians = 12 * DEGREES;
            bump.peakRollRadians = 5 * DEGREES;
            bump.peakHeightMeters = 0.05;
            scenario.bumps.push_back(bump);
        }
        LocalizerConfig robotConfig = createHomeRobotConfig(scenario);
        robotConfig.gyroTilt.isEnabled = true;
        for (auto &[cameraID, camera] : robotConfig.cameras)
            camera.robotToCamera = camera.robotToCamera * createMountError(cameraID);
        LogSegment segment = createSegment(simulator::Simulation::run(scenario, robotConfig), robotConfig, "bumps");
        if (!isTiltingAllowed)
            EXPECT_GT(removeTiltingFrames(segment).tiltingFrameCount, 100) << "premise: the robot leans";
        holdToCalibrationConditions(robotConfig, isTiltingAllowed);
        std::ostringstream log;
        std::string errorMessage;
        const std::optional<CamerasCalibrationResult> result = calibrateCameras({segment}, {robotConfig}, CamerasOptions(), CalibrationSettings(),
                                                                                log, errorMessage);
        EXPECT_TRUE(result.has_value()) << errorMessage;
        double worstAngleDegrees = result.has_value() ? 0 : 180;
        for (const simulator::SimulatedCamera::Config &trueCamera : scenario.cameras)
            if (result.has_value())
                worstAngleDegrees = std::max(worstAngleDegrees, getAngleDegrees(trueCamera.robotToCamera.between(result->cameras.at(trueCamera.cameraID).mount)));
        return worstAngleDegrees;
    };

    EXPECT_LT(getWorstAngleDegrees(false, 0.5 * DEGREES), 0.15);
    EXPECT_LT(getWorstAngleDegrees(true, 0), 0.1);
}

/**
 * One tag at home, 57 cm lower than the robot code's layout has it, and the pose solves as a camera program gives them: against that layout,
 * so 57 cm above the floor, and through mounts that are a degree or two off, so tilted. The solve starts from them all the same, and ends
 * where it does with a tag at its layout height.
 */
TEST(CamerasCalibrationTest, aHomeTagFarFromItsLayoutHeightStartsTheSolve) {
    simulator::ScenarioConfig scenario = createHomeScenario(30);
    const TagConfig homeTag = scenario.trueLayout.tags.at(HOME_TRUSTED_TAG_ID);
    scenario.trueLayout.tags = {{HOME_TRUSTED_TAG_ID, homeTag}};
    const LocalizerConfig trueConfig = createHomeRobotConfig(scenario);
    const simulator::SimulationResult run = simulator::Simulation::run(scenario, trueConfig);
    const auto calibrate = [&](double heightDifferenceMeters) {
        const gtsam::Pose3 above(gtsam::Rot3(), gtsam::Point3(0, 0, heightDifferenceMeters));
        LocalizerConfig robotConfig = trueConfig;
        robotConfig.tags.at(HOME_TRUSTED_TAG_ID).fieldToTag = above * homeTag.fieldToTag;
        for (auto &[cameraID, camera] : robotConfig.cameras)
            camera.robotToCamera = camera.robotToCamera * createMountError(cameraID);
        LogSegment segment = createSegment(run, robotConfig, "home");
        for (CycleBatch &batch : segment.batches)
            for (PoseCandidate &candidate : batch.poseCandidates)
                candidate.fieldToRobot = above * candidate.fieldToRobot * trueConfig.cameras.at(candidate.cameraID).robotToCamera *
                                         robotConfig.cameras.at(candidate.cameraID).robotToCamera.inverse();
        CamerasOptions options;
        options.tagHeightMeters = homeTag.fieldToTag.z();
        options.shouldValidate = false;
        std::ostringstream log;
        std::string errorMessage;
        const std::optional<CamerasCalibrationResult> result = calibrateCameras({segment}, {robotConfig}, options, CalibrationSettings(), log,
                                                                                errorMessage);
        EXPECT_TRUE(result.has_value()) << heightDifferenceMeters << " m: " << errorMessage;
        return result;
    };

    const std::optional<CamerasCalibrationResult> atLayoutHeight = calibrate(0), lower = calibrate(0.57);

    ASSERT_TRUE(atLayoutHeight.has_value() && lower.has_value());
    for (const auto &[cameraID, camera] : lower->cameras) {
        const gtsam::Pose3 difference = atLayoutHeight->cameras.at(cameraID).mount.between(camera.mount);
        EXPECT_TRUE(camera.isCalibrated) << cameraID << ": " << camera.notCalibratedReason;
        EXPECT_LT(difference.translation().norm(), 0.001) << cameraID;
        EXPECT_LT(getAngleDegrees(difference), 0.05) << cameraID;
        EXPECT_LT(trueConfig.cameras.at(cameraID).robotToCamera.between(camera.mount).translation().norm(), 0.01) << cameraID;
    }
}

/**
 * With the time offsets kept, a camera whose frames come 12 ms later than their timestamps say is still reported.
 */
TEST(CamerasCalibrationTest, aClearlyLateCameraIsReportedWhenTheTimeOffsetsAreKept) {
    CamerasOptions options;
    options.shouldEstimateTimeOffsets = false;
    const HomeCalibration calibration = calibrateAtHome(0.012, options);

    EXPECT_TRUE(hasWarningAbout(calibration.result, "Camera 0's frames look about")) << formatCamerasReport(calibration.result);
    EXPECT_TRUE(hasWarningAbout(calibration.result, "later"));
    EXPECT_FALSE(hasWarningAbout(calibration.result, "Camera 1's frames look about")) << formatCamerasReport(calibration.result);
    EXPECT_DOUBLE_EQ(0, calibration.result.cameras.at(0).timeOffsetSeconds);
}

/**
 * Two cameras whose frames come 12 ms late and 8 ms early come back to 1 ms, and every mount still to 2 mm and 0.1 degrees, against one
 * trusted tag.
 */
TEST(CamerasCalibrationTest, timeOffsetsAreRecoveredAgainstOneTrustedTag) {
    const HomeCalibration calibration = calibrateAtHome(0.012, CamerasOptions(), -0.008);
    std::cout << formatCamerasReport(calibration.result);

    for (const simulator::SimulatedCamera::Config &trueCamera : calibration.scenario.cameras) {
        const CameraCalibration &camera = calibration.result.cameras.at(trueCamera.cameraID);
        const gtsam::Pose3 error = trueCamera.robotToCamera.between(camera.mount);
        std::printf("[cameras] camera %d: mount %.2f mm, %.3f deg; time offset %.2f ms (true %.1f ms)\n", trueCamera.cameraID,
                    error.translation().norm() * 1000, getAngleDegrees(error), camera.timeOffsetSeconds * 1000, trueCamera.clockOffsetSeconds * 1000);
        EXPECT_LT(error.translation().norm(), 0.002);
        EXPECT_LT(getAngleDegrees(error), 0.1);
        EXPECT_LT(std::abs(camera.timeOffsetSeconds - trueCamera.clockOffsetSeconds), 0.001);
    }
}

/**
 * Two logs, with camera 0 knocked a centimeter and a degree between them: each log calibrates it alone, the two disagree far beyond their
 * uncertainties, and camera 0 is not confirmed, while the cameras that stayed put are.
 */
TEST(CamerasCalibrationTest, aCameraThatMovedBetweenLogsIsNotConfirmed) {
    std::vector<LogSegment> segments;
    std::vector<LocalizerConfig> configs;
    for (int log = 0; log < 2; log++) {
        simulator::ScenarioConfig scenario = createHomeScenario(40);
        scenario.seed = 10 + log;
        if (log == 1)
            scenario.cameras[0].robotToCamera = scenario.cameras[0].robotToCamera *
                                                gtsam::Pose3(gtsam::Rot3::Yaw(1.0 * DEGREES), gtsam::Point3(0.01, 0, 0));
        LocalizerConfig robotConfig = createHomeRobotConfig(createHomeScenario(40));
        for (auto &[cameraID, camera] : robotConfig.cameras)
            camera.robotToCamera = camera.robotToCamera * createMountError(cameraID);
        segments.push_back(createSegment(simulator::Simulation::run(scenario, robotConfig), robotConfig, "home " + std::to_string(log)));
        configs.push_back(robotConfig);
    }
    std::ostringstream log;
    std::string errorMessage;
    const std::optional<CamerasCalibrationResult> result = calibrateCameras(segments, configs, CamerasOptions(), CalibrationSettings(), log,
                                                                            errorMessage);
    ASSERT_TRUE(result.has_value()) << errorMessage << "\n" << log.str();
    std::cout << formatCamerasReport(result.value());

    EXPECT_FALSE(result->isConfirmed);
    const CameraCalibration &moved = result->cameras.at(0);
    EXPECT_EQ(moved.validationFoldCount, 2u);
    EXPECT_FALSE(moved.mountConsistency.isConsistent) << moved.confirmation;
    EXPECT_FALSE(moved.isConfirmed);
    for (const int cameraID : {1, 2, 3})
        EXPECT_TRUE(result->cameras.at(cameraID).isConfirmed) << cameraID << ": " << result->cameras.at(cameraID).confirmation;
}

/**
 * A camera with too few frames of the trusted tag is not calibrated, so its result keeps the start values: applied to later commands, it
 * must not move the camera on so little; and no stage is kept for it, so it does not move the other cameras' later stages either.
 */
TEST(CamerasCalibrationTest, aCameraWithTooFewFramesKeepsItsStartValues) {
    const simulator::ScenarioConfig scenario = createHomeScenario(20);
    LocalizerConfig robotConfig = createHomeRobotConfig(scenario);
    for (auto &[cameraID, camera] : robotConfig.cameras)
        camera.robotToCamera = camera.robotToCamera * createMountError(cameraID);
    CamerasOptions options;
    options.minimumFrameCount = 1000000;
    options.shouldValidate = false;
    std::ostringstream log;
    std::string errorMessage;

    const std::optional<CamerasCalibrationResult> result = calibrateCameras({createSegment(simulator::Simulation::run(scenario, robotConfig),
                                                                                           robotConfig, "home")}, {robotConfig}, options,
                                                                            CalibrationSettings(), log, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage << "\n" << log.str();
    for (const auto &[cameraID, camera] : result->cameras) {
        EXPECT_FALSE(camera.isCalibrated) << cameraID;
        EXPECT_TRUE(camera.mount.equals(robotConfig.cameras.at(cameraID).robotToCamera, 1e-12)) << cameraID;
        EXPECT_FALSE(camera.mountCovariance.has_value()) << cameraID;
        for (const StageDecision &stage : camera.stages)
            EXPECT_FALSE(stage.isKept) << cameraID << " " << stage.stage;
    }
    EXPECT_NE(std::string::npos, formatCamerasReport(result.value()).find("its values stay at the start"));
}

/**
 * A camera that never sees the trusted tag is not calibrated, and a tag only it sees is left out: it would be placed by a mount the result
 * does not hold.
 */
TEST(CamerasCalibrationTest, aTagOnlyAnUncalibratedCameraSeesIsLeftOut) {
    constexpr int UNCALIBRATED_CAMERA_ID = 1, ITS_TAG_ID = 3;
    const simulator::ScenarioConfig scenario = createHomeScenario(30);
    LocalizerConfig robotConfig = createHomeRobotConfig(scenario);
    for (auto &[cameraID, camera] : robotConfig.cameras)
        camera.robotToCamera = camera.robotToCamera * createMountError(cameraID);
    LogSegment segment = createSegment(simulator::Simulation::run(scenario, robotConfig), robotConfig, "home");
    size_t itsTagCount = 0;
    for (CycleBatch &batch : segment.batches) {
        for (TagFrame &frame : batch.tagFrames) {
            const bool isUncalibrated = frame.cameraID == UNCALIBRATED_CAMERA_ID;
            frame.tags.erase(std::remove_if(frame.tags.begin(), frame.tags.end(), [&](const TagObservation &tag) {
                return isUncalibrated ? tag.tagID == HOME_TRUSTED_TAG_ID : tag.tagID == ITS_TAG_ID;
            }), frame.tags.end());
            for (const TagObservation &tag : frame.tags)
                itsTagCount += tag.tagID == ITS_TAG_ID ? 1 : 0;
        }
    }
    ASSERT_GT(itsTagCount, 50u);
    CamerasOptions options;
    options.shouldValidate = false;
    std::ostringstream log;
    std::string errorMessage;

    const std::optional<CamerasCalibrationResult> result = calibrateCameras({segment}, {robotConfig}, options, CalibrationSettings(), log, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage << "\n" << log.str();
    EXPECT_FALSE(result->cameras.at(UNCALIBRATED_CAMERA_ID).isCalibrated);
    EXPECT_TRUE(result->cameras.at(0).isCalibrated);
    EXPECT_EQ(0u, result->otherTags.count(ITS_TAG_ID));
    EXPECT_EQ(1u, result->otherTags.count(5)) << "a tag the calibrated cameras see stays";
    EXPECT_TRUE(hasWarningAbout(result.value(), "no calibrated camera sees them: 3"));
}
