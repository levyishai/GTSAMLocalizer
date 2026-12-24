#include "OdometryCalibration.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    /**
     * Adds a stretch of turning in place, 20 ms steps at 2 rad/s, whose wheels report the gyro's yaw over the scale, and a pause after it.
     */
    void addStretch(LogSegment &segment, double &timeSeconds, double turns, double scale) {
        CycleBatch batch;
        batch.cycleTimeSeconds = timeSeconds;
        const double stepRadians = (turns > 0 ? 1 : -1) * 2 * 0.02;
        const int stepCount = static_cast<int>(std::round(std::abs(turns) * 2 * PI / std::abs(stepRadians)));
        for (int i = 0; i <= stepCount; i++) {
            const bool isPause = i == stepCount;
            OdometryStep step;
            step.startTimeSeconds = timeSeconds;
            step.endTimeSeconds = timeSeconds + 0.02;
            step.motion = gtsam::Pose3(gtsam::Rot3::Yaw(isPause ? 0 : stepRadians), gtsam::Point3());
            step.wheelYawChangeRadians = isPause ? 0 : stepRadians / scale;
            step.kinematicResidualMeters = 0;
            step.standardDeviations = {0.001, 0.001, 0.001, 0.001, 0.001, 0.001};
            batch.odometry.push_back(step);
            timeSeconds += 0.02;
        }
        segment.batches.push_back(batch);
    }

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
 * A lone stretch one way has no spread of its own, so it is judged by the other way's: two turns left that agree and one right 3% off are
 * not confirmed as agreeing.
 */
TEST(OdometryCalibrationTest, aLoneStretchOneWayMustAgreeWithTheOtherWay) {
    LogSegment segment;
    segment.name = "spins";
    double timeSeconds = 0;
    addStretch(segment, timeSeconds, 1.2, 1.000);
    addStretch(segment, timeSeconds, 1.2, 1.001);
    addStretch(segment, timeSeconds, -1.2, 1.03);
    std::string errorMessage;

    const std::optional<OdometryCalibrationResult> result = calibrateOdometry({segment}, {segment.config}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    ASSERT_EQ(3u, result->stretches.size());
    EXPECT_FALSE(result->isConfirmed) << result->confirmation;
    EXPECT_NE(std::string::npos, result->confirmation.find("disagree")) << result->confirmation;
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

TEST(OdometryCalibrationTest, closedLoopTranslationIsNotMistakenForSpinInPlace) {
    LogSegment segment;
    segment.name = "circle";
    CycleBatch batch;
    double timeSeconds = 0;
    const int stepCount = 100;
    const double dt = 0.02;
    const double stepYaw = 2 * PI / stepCount;
    // Driving in a circle at 0.14 m/s (above 0.1 m/s max stretch speed, while below single-step 0.15 m/s limit) returns to start.
    const double stepForwardMeters = 0.14 * dt;
    for (int i = 0; i < stepCount; i++) {
        OdometryStep step;
        step.startTimeSeconds = timeSeconds;
        step.endTimeSeconds = timeSeconds + dt;
        step.motion = gtsam::Pose3(gtsam::Rot3::Yaw(stepYaw), gtsam::Point3(stepForwardMeters, 0, 0));
        step.wheelYawChangeRadians = stepYaw;
        step.kinematicResidualMeters = 0;
        step.standardDeviations = {0.001, 0.001, 0.001, 0.001, 0.001, 0.001};
        batch.odometry.push_back(step);
        timeSeconds += dt;
    }
    segment.batches.push_back(batch);

    EXPECT_TRUE(findSpinStretches(segment).empty());
}
