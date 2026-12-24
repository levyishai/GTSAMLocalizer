#include "OdometryCalibration.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    LogSegment recordSpins(simulator::ScenarioConfig scenario, double odometryScaleError) {
        scenario.odometryScaleError = odometryScaleError;
        const LocalizerConfig config = createHomeRobotConfig(scenario);
        return createSegment(simulator::Simulation::run(scenario, config), config, "spins");
    }
}

/**
 * Wheels that report 2% more than the robot turns (a wheel radius 2% too large) give a scale of 1 / 1.02 from turning in place, to 0.1%,
 * the scale error that drifts 1 cm over 10 m.
 */
TEST(OdometryCalibrationTest, theWheelScaleComesFromTurningInPlace) {
    const LogSegment segment = recordSpins(createSpinScenario(60), 0.02);
    std::string errorMessage;

    const std::optional<OdometryCalibrationResult> result = calibrateOdometry({segment}, {segment.config}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    std::cout << formatOdometryReport(result.value());
    const double trueScale = 1 / 1.02;
    EXPECT_LT(std::abs(result->odometryScale / trueScale - 1), 0.001);
    EXPECT_LT(result->standardDeviation, 0.001);
    EXPECT_TRUE(result->isConfirmed) << result->confirmation;
    EXPECT_GT(result->leftTurns, 3);
    EXPECT_GT(result->rightTurns, 3);
    EXPECT_TRUE(result->warnings.empty());
}

TEST(OdometryCalibrationTest, turningOneWayIsNotConfirmed) {
    simulator::ScenarioConfig scenario = createSpinScenario(30);
    scenario.trajectory.headingAmplitudeRadians = 0;
    scenario.trajectory.spinRadiansPerSecond = 1.5;
    const LogSegment segment = recordSpins(scenario, 0.02);
    std::string errorMessage;

    const std::optional<OdometryCalibrationResult> result = calibrateOdometry({segment}, {segment.config}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    EXPECT_FALSE(result->isConfirmed);
    EXPECT_NE(std::string::npos, result->confirmation.find("one way")) << result->confirmation;
    EXPECT_LT(std::abs(result->odometryScale * 1.02 - 1), 0.001) << "the value is still right";
}

/**
 * Steps from robot code that does not fill the quality signals cannot calibrate the scale, and the reason says so.
 */
TEST(OdometryCalibrationTest, stepsWithoutQualitySignalsAreRefused) {
    LogSegment segment = recordSpins(createSpinScenario(20), 0.02);
    for (CycleBatch &batch : segment.batches)
        for (OdometryStep &step : batch.odometry)
            step.wheelYawChangeRadians = std::numeric_limits<double>::quiet_NaN();
    std::string errorMessage;

    EXPECT_FALSE(calibrateOdometry({segment}, {segment.config}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("quality signals")) << errorMessage;
}
