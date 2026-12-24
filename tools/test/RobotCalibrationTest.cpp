#include "RobotCalibration.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

#include <cmath>
#include <sstream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

/**
 * The usual home calibration, from two logs: spins in place and a drive in front of the trusted tag, with wheels 2% off and every mount a
 * centimeter or two and a degree or two off. One command gives both the wheel scale and the mounts.
 */
TEST(RobotCalibrationTest, oneCommandCalibratesTheWheelsThenTheCameras) {
    std::vector<LogSegment> segments;
    std::vector<LocalizerConfig> configs;
    simulator::ScenarioConfig homeScenario = createHomeScenario(60);
    for (simulator::ScenarioConfig scenario : {createSpinScenario(40), homeScenario}) {
        scenario.odometryScaleError = 0.02;
        LocalizerConfig config = createHomeRobotConfig(scenario);
        for (auto &[cameraID, camera] : config.cameras)
            camera.robotToCamera = camera.robotToCamera * gtsam::Pose3(gtsam::Rot3::Ypr((cameraID % 2 == 0 ? 1.5 : -1.5) * DEGREES, -DEGREES, 0),
                                                                       gtsam::Point3(0.015, -0.01, 0.01));
        segments.push_back(createSegment(simulator::Simulation::run(scenario, config), config, segments.empty() ? "spins" : "home"));
        configs.push_back(config);
    }
    std::ostringstream log;
    std::string errorMessage;

    const std::optional<RobotCalibrationResult> result = calibrateRobot(segments, configs, CamerasOptions(), CalibrationSettings(), log,
                                                                        errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage << "\n" << log.str();
    ASSERT_TRUE(result->odometry.has_value()) << result->odometryErrorMessage;
    EXPECT_LT(std::abs(result->odometry->odometryScale * 1.02 - 1), 0.001);
    for (const simulator::SimulatedCamera::Config &trueCamera : homeScenario.cameras) {
        const CameraCalibration &camera = result->cameras.cameras.at(trueCamera.cameraID);
        const gtsam::Pose3 error = trueCamera.robotToCamera.between(camera.mount);
        std::printf("[robot] camera %d: mount %.2f mm, %.3f deg\n", trueCamera.cameraID, error.translation().norm() * 1000,
                    gtsam::Rot3::Logmap(error.rotation()).norm() / DEGREES);
        EXPECT_LT(error.translation().norm(), 0.002);
        EXPECT_LT(gtsam::Rot3::Logmap(error.rotation()).norm(), 0.1 * DEGREES);
    }
    const nlohmann::json json = toJson(result.value());
    EXPECT_TRUE(json.contains("odometryScale") && json.contains("cameras")) << "--apply reads both from one file";
}
