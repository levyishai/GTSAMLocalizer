#include "CamerasCalibration.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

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
    HomeCalibration calibrateAtHome(double camera0ClockOffsetSeconds, const CamerasOptions &options) {
        HomeCalibration calibration;
        calibration.scenario = createHomeScenario(60);
        calibration.scenario.cameras[0].clockOffsetSeconds = camera0ClockOffsetSeconds;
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
 * A camera whose frames come 12 ms later than their timestamps say is reported, though its time offset is not applied by default.
 */
TEST(CamerasCalibrationTest, aClearlyLateCameraIsReported) {
    const HomeCalibration calibration = calibrateAtHome(0.012, CamerasOptions());

    EXPECT_TRUE(hasWarningAbout(calibration.result, "Camera 0's frames look about")) << formatCamerasReport(calibration.result);
    EXPECT_TRUE(hasWarningAbout(calibration.result, "later"));
    EXPECT_FALSE(hasWarningAbout(calibration.result, "Camera 1's frames look about")) << formatCamerasReport(calibration.result);
    EXPECT_DOUBLE_EQ(0, calibration.result.cameras.at(0).timeOffsetSeconds);
}

/**
 * With time offsets estimated, the late camera's offset is applied and its residuals improve. From one tag the estimate falls short of the
 * truth, which is why it is not the default; the bound here records that limit.
 */
TEST(CamerasCalibrationTest, timeOffsetsCanBeEstimatedFromOneTag) {
    CamerasOptions options;
    options.shouldEstimateTimeOffsets = true;
    const HomeCalibration withOffsets = calibrateAtHome(0.012, options);
    const HomeCalibration withoutOffsets = calibrateAtHome(0.012, CamerasOptions());
    const CameraCalibration &lateCamera = withOffsets.result.cameras.at(0);
    std::printf("[cameras] camera 0's time offset: %.2f ms (true 12 ms), residuals %.3f px, %.3f px without time offsets\n",
                lateCamera.timeOffsetSeconds * 1000, lateCamera.finalRmsPixels, withoutOffsets.result.cameras.at(0).finalRmsPixels);

    EXPECT_GT(lateCamera.timeOffsetSeconds, 0.006);
    EXPECT_LT(lateCamera.timeOffsetSeconds, 0.018);
    EXPECT_LT(lateCamera.finalRmsPixels, withoutOffsets.result.cameras.at(0).finalRmsPixels);
}
