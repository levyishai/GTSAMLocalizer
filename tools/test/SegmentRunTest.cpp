/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "SegmentRun.h"
#include "ToolScenarios.h"

#include "gtsamlocalizer/simulator/Trajectory.h"

#include <gtest/gtest.h>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    /** The home scenario's config with the true camera mounts, the trusted tag only, and the whole log in the smoother's window. */
    LocalizerConfig createTrustedTagConfig(const simulator::ScenarioConfig &scenario) {
        LocalizerConfig config = simulator::Simulation::createLocalizerConfig(scenario);
        const TagConfig trustedTag = config.tags.at(HOME_TRUSTED_TAG_ID);
        config.tags = {{HOME_TRUSTED_TAG_ID, trustedTag}};
        config.smootherLagSeconds = scenario.durationSeconds + 5;
        return config;
    }

    double calculateMaximumPathErrorMeters(const RunResult &result, const simulator::ScenarioConfig &scenario, double fromTimeSeconds) {
        const simulator::Trajectory trajectory(scenario.trajectory, scenario.shifts);
        double maximumErrorMeters = 0;
        for (const PathSample &sample : result.path)
            if (sample.timeSeconds >= fromTimeSeconds)
                maximumErrorMeters = std::max(maximumErrorMeters, (sample.fieldToRobot.translation() -
                                                                   trajectory.getTruePose(sample.timeSeconds).translation()).head<2>().norm());
        return maximumErrorMeters;
    }
}

/**
 * The live smoother relinearizes a variable only after it moved far, so a mount estimated from two centimeters and two degrees off stops
 * short of the optimum. The batch solve at the end of a tool's run converges further: here one camera alone, the others fixed, against
 * the one tag.
 */
TEST(SegmentRunTest, theBatchSolveAtTheEndConvergesWhereTheSmootherStopsShort) {
    const simulator::ScenarioConfig scenario = createHomeScenario(60);
    const int cameraID = 3;
    const gtsam::Pose3 trueMount = scenario.cameras[cameraID].robotToCamera;
    LocalizerConfig config = createTrustedTagConfig(scenario);
    config.cameras.at(cameraID).robotToCamera = trueMount * gtsam::Pose3(gtsam::Rot3::Ypr(2 * DEGREES, -2 * DEGREES, 1 * DEGREES),
                                                                         gtsam::Point3(0.02, -0.015, 0.01));
    config.cameras.at(cameraID).mountMode = EstimationMode::ESTIMATED;
    config.cameras.at(cameraID).mountPriorStandardDeviations = {0.05, 0.05, 0.05, 5 * DEGREES, 5 * DEGREES, 5 * DEGREES};
    const LogSegment segment = createSegment(simulator::Simulation::run(scenario, config), config, "home");
    RunOptions smootherOptions;
    smootherOptions.shouldRefine = false;

    const RunResult smootherRun = runSegment(segment, config, smootherOptions);
    const RunResult refinedRun = runSegment(segment, config, RunOptions());

    ASSERT_FALSE(smootherRun.isRefined);
    ASSERT_TRUE(refinedRun.isRefined);
    const gtsam::Pose3 smootherError = trueMount.between(smootherRun.map.cameras.at(cameraID).robotToCamera);
    const gtsam::Pose3 refinedError = trueMount.between(refinedRun.map.cameras.at(cameraID).robotToCamera);
    std::printf("[segment run] mount error: smoother %.2f mm, %.3f deg; batch solve %.2f mm, %.3f deg\n",
                smootherError.translation().norm() * 1000, gtsam::Rot3::Logmap(smootherError.rotation()).norm() / DEGREES,
                refinedError.translation().norm() * 1000, gtsam::Rot3::Logmap(refinedError.rotation()).norm() / DEGREES);
    EXPECT_LT(refinedError.translation().norm(), 0.7 * smootherError.translation().norm());
    EXPECT_LT(gtsam::Rot3::Logmap(refinedError.rotation()).norm(), gtsam::Rot3::Logmap(smootherError.rotation()).norm());
    EXPECT_GT(refinedRun.map.covariance.rows(), 0);
}

/**
 * An evaluation run gives the hindsight path at the sample period and every detected tag's residuals, against the robot's pose at the
 * frame's real capture time.
 */
TEST(SegmentRunTest, evaluationGivesTheHindsightPathAndEveryTagsResiduals) {
    const simulator::ScenarioConfig scenario = createHomeScenario(30);
    const LocalizerConfig config = createTrustedTagConfig(scenario);
    const LogSegment segment = createSegment(simulator::Simulation::run(scenario, config), config, "home");
    RunOptions options;
    options.shouldEvaluate = true;

    const RunResult result = runSegment(segment, config, options);

    ASSERT_TRUE(result.hasStarted);
    EXPECT_NEAR((scenario.durationSeconds - result.startTimeSeconds) / options.pathSamplePeriodSeconds, result.path.size(), 2);
    EXPECT_LT(calculateMaximumPathErrorMeters(result, scenario, result.startTimeSeconds + 1), 0.03);
    ASSERT_GT(result.residuals.size(), 500u);
    EXPECT_LT(calculateCappedRmsPixels(result.residuals), 0.7) << "the simulated corners' noise is 0.5 px";
    for (const TagResidual &residual : result.residuals)
        EXPECT_EQ(HOME_TRUSTED_TAG_ID, residual.tagID) << "only tags the config has";
}

/**
 * The robot code's resets are replaced by one loose start at a trustworthy candidate: here the robot code's reset is half a meter off and
 * confident, and the solve still follows the tags from the start.
 */
TEST(SegmentRunTest, aWrongRobotResetIsReplacedByAStartFromTheCandidates) {
    simulator::ScenarioConfig scenario = createHomeScenario(20);
    scenario.resets.front().error = gtsam::Pose3(gtsam::Rot3::Yaw(0.3), gtsam::Point3(0.5, -0.3, 0));
    const LocalizerConfig config = createTrustedTagConfig(scenario);
    const LogSegment segment = createSegment(simulator::Simulation::run(scenario, config), config, "home");
    RunOptions options;
    options.shouldEvaluate = true;

    const RunResult result = runSegment(segment, config, options);

    ASSERT_TRUE(result.hasStarted);
    EXPECT_LT(result.startTimeSeconds, 2.0);
    EXPECT_LT(calculateMaximumPathErrorMeters(result, scenario, result.startTimeSeconds + 1), 0.02);
}

/**
 * The robot code's request to freeze the map is dropped with its resets: a frozen map fixes every quantity, so the run would estimate
 * nothing after it, and its batch solve would have nothing to solve.
 */
TEST(SegmentRunTest, aLoggedFreezeOrReinitRequestIsDropped) {
    const simulator::ScenarioConfig scenario = createHomeScenario(20);
    LocalizerConfig config = createTrustedTagConfig(scenario);
    config.cameras.at(3).mountMode = EstimationMode::ESTIMATED;
    LogSegment segment = createSegment(simulator::Simulation::run(scenario, config), config, "home");
    for (size_t index = segment.batches.size() / 2; index < segment.batches.size(); index++) {
        segment.batches[index].shouldFreezeMap = true;
        segment.batches[index].shouldReinit = index % 50 == 0;
    }

    const RunResult result = runSegment(segment, config, RunOptions());

    ASSERT_FALSE(result.isFaulted) << result.faultMessage;
    EXPECT_TRUE(result.isRefined) << "a frozen map has nothing to refine";
    EXPECT_EQ(0, result.reinitCount);
    EXPECT_FALSE(result.map.estimatedQuantities.empty());
}

/**
 * The checks read each pose 2 s after it, once the smoother has corrected it, so a shorter window leaves nothing to read: the run says so
 * instead of giving no residuals.
 */
TEST(SegmentRunTest, anEvaluationNeedsAWindowLongerThanItsDelay) {
    const simulator::ScenarioConfig scenario = createHomeScenario(10);
    LocalizerConfig config = createTrustedTagConfig(scenario);
    const LogSegment segment = createSegment(simulator::Simulation::run(scenario, config), config, "home");
    config.smootherLagSeconds = 1.5;
    RunOptions options;
    options.shouldEvaluate = true;

    const RunResult result = runSegment(segment, config, options);

    EXPECT_TRUE(result.isFaulted);
    EXPECT_NE(std::string::npos, result.faultMessage.find("must be longer than")) << result.faultMessage;
}
