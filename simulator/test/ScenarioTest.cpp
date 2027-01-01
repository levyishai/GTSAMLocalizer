#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <string>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::simulator;

namespace {
    constexpr double PI = 3.14159265358979323846;

    SimulationResult runScenario(const ScenarioConfig &scenario) {
        return Simulation::run(scenario, Simulation::createLocalizerConfig(scenario));
    }

    /**
     * @return the scenario's config, with a recovery only once the localizer is LOST or asked to
     */
    LocalizerConfig createConfigWithoutQuickRecovery(const ScenarioConfig &scenario) {
        LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
        config.reinit.contradictionSeconds = config.lostAfterSeconds;
        return config;
    }

    int countDecisions(const SimulationResult &result, FrameDecision decision) {
        const auto entry = result.frameDecisionCounts.find(decision);
        return entry == result.frameDecisionCounts.end() ? 0 : entry->second;
    }

    void printSummary(const std::string &name, const SimulationResult &result, double fromTimeSeconds) {
        int totalFrames = 0;
        for (const auto &[decision, count] : result.frameDecisionCounts)
            totalFrames += count;
        std::printf("[%s] RMS %.4f m, max %.4f m, max heading %.3f deg (from %.1f s); odometry-only max %.3f m; frames %d, accepted %d, "
                    "chi-square rejected %d; reinits %zu\n",
                    name.c_str(), result.calculateRmsPositionErrorMeters(fromTimeSeconds), result.calculateMaximumPositionErrorMeters(fromTimeSeconds),
                    result.calculateMaximumHeadingErrorRadians(fromTimeSeconds) * 180 / PI, fromTimeSeconds,
                    result.calculateMaximumOdometryOnlyErrorMeters(fromTimeSeconds),
                    totalFrames, countDecisions(result, FrameDecision::ACCEPTED), countDecisions(result, FrameDecision::REJECTED_CHI_SQUARE),
                    result.reinitEvents.size());
    }

    /**
     * @return the largest change of the position error from one cycle to the next, from the given time on: how far the estimate jumps
     * beyond the robot's own motion
     */
    double calculateMaximumErrorJumpMeters(const SimulationResult &result, double fromTimeSeconds) {
        double maximumJumpMeters = 0;
        const CycleRecord *previous = nullptr;
        for (const CycleRecord &record : result.records) {
            if (!record.hasPose || record.timeSeconds < fromTimeSeconds) {
                previous = nullptr;
                continue;
            }
            if (previous != nullptr) {
                const gtsam::Point3 error = record.estimatedPose.translation() - record.truePose.translation();
                const gtsam::Point3 previousError = previous->estimatedPose.translation() - previous->truePose.translation();
                maximumJumpMeters = std::max(maximumJumpMeters, (error - previousError).head<2>().norm());
            }
            previous = &record;
        }
        return maximumJumpMeters;
    }

    /**
     * The main accuracy check: 30 seconds of fast driving and spinning across the field, from near one end like a match start, with a 2%
     * wheel radius error. Odometry alone must miss the maximum error limit by half again, so this test fails if vision does not do the work.
     */
    void expectAccurateTrackingWhileOdometryAloneDrifts(const std::string &name, ScenarioConfig scenario) {
        const double maximumErrorLimitMeters = 0.10;
        scenario.durationSeconds = 30;
        scenario.odometryScaleError = 0.02;
        scenario.trajectory.phaseXRadians = -PI / 2;

        const SimulationResult result = runScenario(scenario);
        printSummary(name, result, 1.0);

        EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.03);
        EXPECT_LT(result.calculateMaximumPositionErrorMeters(1.0), maximumErrorLimitMeters);
        EXPECT_LT(result.calculateMaximumHeadingErrorRadians(1.0), 1.5 * PI / 180);
        EXPECT_GT(result.calculateMaximumOdometryOnlyErrorMeters(1.0), 1.5 * maximumErrorLimitMeters);
        EXPECT_GT(countDecisions(result, FrameDecision::ACCEPTED), 0.9 * (countDecisions(result, FrameDecision::ACCEPTED) +
                                                                        countDecisions(result, FrameDecision::REJECTED_CHI_SQUARE)));
    }
}

TEST(ScenarioTest, tracksTheRobotWhileOdometryAloneDrifts) {
    expectAccurateTrackingWhileOdometryAloneDrifts("accuracy", Simulation::createDefaultScenario());
}

/**
 * The same check with a team's own cameras, from the simulator's local data folder, which is not committed. It skips without that file.
 */
TEST(ScenarioTest, localCameraRigTracksTheRobotWhileOdometryAloneDrifts) {
    const std::string rigPath = Simulation::getDataPath(Simulation::LOCAL_CAMERA_RIG_FILE_NAME);
    if (!std::filesystem::exists(rigPath))
        GTEST_SKIP() << "No local camera rig at " << rigPath;

    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.cameras = SimulatedCamera::loadRig(rigPath);
    expectAccurateTrackingWhileOdometryAloneDrifts("accuracy, local rig", scenario);
}

/**
 * A wheel slip that odometry cannot see, of a size that happens often in a match, must be pulled back by vision within about a second, without
 * the frame gate locking vision out and without a reinit.
 */
TEST(ScenarioTest, smallSlipIsCorrectedWithoutAReinit) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 15;
    scenario.shifts = {{10.0, 0.05, 0, 0}};

    const SimulationResult result = runScenario(scenario);
    printSummary("5 cm slip", result, 11.5);

    EXPECT_TRUE(result.reinitEvents.empty());
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(11.5), 0.015);
}

TEST(ScenarioTest, convergesFromAWrongButUncertainReset) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 10;
    scenario.resets[0].error = gtsam::Pose3(gtsam::Rot3::Yaw(15 * PI / 180), gtsam::Point3(0.5, -0.4, 0));
    scenario.resets[0].standardDeviations = {0.7, 0.7, 0.001, 0.001, 0.001, 0.3};

    const SimulationResult result = runScenario(scenario);
    printSummary("wrong uncertain reset", result, 3.0);

    EXPECT_LT(result.calculateMaximumPositionErrorMeters(3.0), 0.08);
    EXPECT_LT(result.calculateMaximumHeadingErrorRadians(3.0), 2 * PI / 180);
}

/**
 * Frames are attached to the pose at their capture time, so a long camera latency must cost almost no accuracy.
 * If frames were attached at their arrival time instead, 150 milliseconds of latency at about 3 meters per second would cost about 45 cm.
 */
TEST(ScenarioTest, lateFramesCorrectThePastWithoutLosingAccuracy) {
    ScenarioConfig shortLatencyScenario = Simulation::createDefaultScenario();
    ScenarioConfig longLatencyScenario = shortLatencyScenario;
    for (SimulatedCamera::Config &camera : longLatencyScenario.cameras)
        camera.meanLatencySeconds = 0.15;

    const SimulationResult shortLatencyResult = runScenario(shortLatencyScenario);
    const SimulationResult longLatencyResult = runScenario(longLatencyScenario);
    printSummary("latency 35 ms", shortLatencyResult, 1.0);
    printSummary("latency 150 ms", longLatencyResult, 1.0);

    EXPECT_LT(longLatencyResult.calculateRmsPositionErrorMeters(1.0), 0.04);
    EXPECT_LT(longLatencyResult.calculateRmsPositionErrorMeters(1.0), shortLatencyResult.calculateRmsPositionErrorMeters(1.0) + 0.015);
}

/**
 * Cameras whose timestamps have 8 ms of noise, seeing only the far wall's tags, 5 to 7 m away, on a robot that turns back and forth at up
 * to 1.2 rad/s. Each timing error moves a frame's corners as a sideways step would, which the gyro-pinned heading turns into a position
 * jump. With that noise in captureTimeStandardDeviationSeconds, the frames must be accepted and the pose must stay steady; with exact
 * timestamps assumed, the gate must reject many of them and the pose must jump more.
 */
TEST(ScenarioTest, framesWithTimingNoiseAreAcceptedAndThePoseStaysSteadyWhenTheNoiseIsModeled) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    std::map<int, TagConfig> wallTags;
    for (const int tagID : {29, 30, 31, 32})
        wallTags[tagID] = scenario.trueLayout.tags.at(tagID);
    scenario.trueLayout.tags = wallTags;
    scenario.durationSeconds = 30;
    scenario.trajectory.centerXMeters = 6.0;
    scenario.trajectory.centerYMeters = 2.4;
    scenario.trajectory.amplitudeXMeters = 0.6;
    scenario.trajectory.amplitudeYMeters = 1.2;
    scenario.trajectory.initialHeadingRadians = PI;
    scenario.trajectory.headingAmplitudeRadians = 0.6;
    scenario.trajectory.headingFrequencyRadiansPerSecond = 2.0;
    scenario.trajectory.spinRadiansPerSecond = 0;
    scenario.shouldGenerateCandidates = false;
    const double captureTimeStandardDeviationSeconds = 0.008;
    for (SimulatedCamera::Config &camera : scenario.cameras) {
        camera.captureTimeStandardDeviationSeconds = captureTimeStandardDeviationSeconds;
        camera.maximumTagDistanceMeters = 8;
    }
    const LocalizerConfig exactTimestampsConfig = Simulation::createLocalizerConfig(scenario);
    LocalizerConfig modeledConfig = exactTimestampsConfig;
    for (auto &[cameraID, camera] : modeledConfig.cameras)
        camera.captureTimeStandardDeviationSeconds = captureTimeStandardDeviationSeconds;

    const SimulationResult exactTimestampsResult = Simulation::run(scenario, exactTimestampsConfig);
    const SimulationResult modeledResult = Simulation::run(scenario, modeledConfig);
    printSummary("timing noise, exact timestamps assumed", exactTimestampsResult, 2.0);
    printSummary("timing noise, modeled", modeledResult, 2.0);
    std::printf("[timing noise] largest jump %.4f m assumed exact, %.4f m modeled\n",
                calculateMaximumErrorJumpMeters(exactTimestampsResult, 2.0), calculateMaximumErrorJumpMeters(modeledResult, 2.0));

    const int modeledFrames = countDecisions(modeledResult, FrameDecision::ACCEPTED) + countDecisions(modeledResult, FrameDecision::REJECTED_CHI_SQUARE);
    EXPECT_GT(countDecisions(modeledResult, FrameDecision::ACCEPTED), 0.99 * modeledFrames);
    EXPECT_GT(countDecisions(exactTimestampsResult, FrameDecision::REJECTED_CHI_SQUARE), 0.1 * modeledFrames);
    EXPECT_LT(modeledResult.calculateRmsPositionErrorMeters(2.0), 0.6 * exactTimestampsResult.calculateRmsPositionErrorMeters(2.0));
    EXPECT_LT(modeledResult.calculateMaximumPositionErrorMeters(2.0), 0.03);
    EXPECT_LT(calculateMaximumErrorJumpMeters(modeledResult, 2.0), 0.5 * calculateMaximumErrorJumpMeters(exactTimestampsResult, 2.0));
}

TEST(ScenarioTest, flippedDetectionsAreRejected) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.flippedFrameProbability = 0.2;

    const SimulationResult result = runScenario(scenario);
    printSummary("flipped frames", result, 1.0);

    ASSERT_GT(result.framesWithFlippedCorners, 50);
    EXPECT_GE(countDecisions(result, FrameDecision::REJECTED_CHI_SQUARE), 0.9 * result.framesWithFlippedCorners);
    EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.04);
}

TEST(ScenarioTest, outlierCornersDoNotDragThePose) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.outlierCornerProbability = 0.3;
    scenario.outlierCornerPixels = 8;

    const SimulationResult result = runScenario(scenario);
    printSummary("outlier corners", result, 1.0);

    ASSERT_GT(result.framesWithOutlierCorner, 100);
    EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.04);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(1.0), 0.12);
}

/**
 * Wheels cannot measure height, roll or pitch, so here odometry reports them only as noise, and the flat-floor factor must hold the pose on
 * the floor.
 */
TEST(ScenarioTest, poseStaysOnTheFloor) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.odometryOffPlaneNoise = 0.002;

    const SimulationResult result = runScenario(scenario);

    for (const CycleRecord &record : result.records) {
        if (!record.hasPose)
            continue;
        ASSERT_LT(std::abs(record.estimatedPose.z()), 0.005) << "at " << record.timeSeconds;
        ASSERT_LT(std::abs(record.estimatedPose.rotation().roll()), 0.005) << "at " << record.timeSeconds;
        ASSERT_LT(std::abs(record.estimatedPose.rotation().pitch()), 0.005) << "at " << record.timeSeconds;
    }
}

/**
 * The same inputs must give exactly the same outputs, bit for bit, which is what makes AdvantageKit replay of the solver possible.
 */
TEST(ScenarioTest, sameInputsGiveIdenticalResults) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 10;
    scenario.flippedFrameProbability = 0.1;
    scenario.resets[0].error = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2.0, 1.0, 0));
    scenario.reinitRequestTimesSeconds = {1.0};

    const SimulationResult first = runScenario(scenario);
    const SimulationResult second = runScenario(scenario);

    ASSERT_GE(first.reinitEvents.size(), 1u) << "the run must include a reinit, the most complex path";
    ASSERT_EQ(first.reinitEvents.size(), second.reinitEvents.size());
    EXPECT_TRUE(first.reinitEvents[0].newPose.matrix() == second.reinitEvents[0].newPose.matrix());

    ASSERT_EQ(first.cycleResults.size(), second.cycleResults.size());
    for (size_t i = 0; i < first.cycleResults.size(); i++) {
        const CycleResult &a = first.cycleResults[i], &b = second.cycleResults[i];
        ASSERT_EQ(a.hasPose, b.hasPose);
        ASSERT_TRUE(a.fieldToRobot.matrix() == b.fieldToRobot.matrix()) << "cycle " << a.cycleID;
        ASSERT_TRUE(a.covariance == b.covariance) << "cycle " << a.cycleID;
        ASSERT_EQ(a.frameReports.size(), b.frameReports.size());
        for (size_t j = 0; j < a.frameReports.size(); j++) {
            ASSERT_EQ(a.frameReports[j].decision, b.frameReports[j].decision);
            ASSERT_EQ(a.frameReports[j].chiSquare, b.frameReports[j].chiSquare);
        }
    }
}

/**
 * Corner outliers of a few pixels pass the frame gate, so only the robust loss limits their pull. Three runs see the same random draws:
 * without outliers (outliers of 0 pixels), and with 4 pixel outliers with and without the robust loss. The robust loss must remove at least
 * half of the extra error the outliers cause. (Measured: it removes about 80%.)
 */
TEST(ScenarioTest, robustLossLimitsOutliersThatPassTheGate) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.outlierCornerProbability = 0.5;
    scenario.outlierCornerPixels = 4;
    ScenarioConfig cleanScenario = scenario;
    cleanScenario.outlierCornerPixels = 0;
    const LocalizerConfig robustConfig = Simulation::createLocalizerConfig(scenario);
    LocalizerConfig nonRobustConfig = robustConfig;
    nonRobustConfig.huberThreshold = 1e9;

    const SimulationResult cleanResult = Simulation::run(cleanScenario, robustConfig);
    const SimulationResult robustResult = Simulation::run(scenario, robustConfig);
    const SimulationResult nonRobustResult = Simulation::run(scenario, nonRobustConfig);
    printSummary("no outliers", cleanResult, 1.0);
    printSummary("4 px outliers, robust", robustResult, 1.0);
    printSummary("4 px outliers, not robust", nonRobustResult, 1.0);

    ASSERT_LT(countDecisions(robustResult, FrameDecision::REJECTED_CHI_SQUARE), 0.3 * robustResult.framesWithOutlierCorner)
            << "most outlier frames must pass the gate, or the gate and not the robust loss is what is tested";
    const double cleanErrorMeters = cleanResult.calculateRmsPositionErrorMeters(1.0);
    const double robustExtraErrorMeters = robustResult.calculateRmsPositionErrorMeters(1.0) - cleanErrorMeters;
    const double nonRobustExtraErrorMeters = nonRobustResult.calculateRmsPositionErrorMeters(1.0) - cleanErrorMeters;
    ASSERT_GT(nonRobustExtraErrorMeters, 0.0002) << "without the robust loss the outliers must cost something, or this tests nothing";
    EXPECT_LT(robustExtraErrorMeters, 0.5 * nonRobustExtraErrorMeters);
}

/**
 * The reported uncertainty must match the real error. With every noise reported exactly, about 68% of the position errors along each field
 * axis should be inside one standard deviation, and about 95% inside two. A standard deviation off by a factor of 2 either way fails this.
 */
TEST(ScenarioTest, reportedUncertaintyMatchesTheRealError) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 120;
    scenario.reportedOdometryNoiseMultiplier = 1.0;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    for (const SimulatedCamera::Config &camera : scenario.cameras)
        config.cameras.at(camera.cameraID).pixelStandardDeviation = camera.pixelNoiseStandardDeviation;

    const SimulationResult result = Simulation::run(scenario, config);

    int count = 0, insideOne = 0, insideTwo = 0;
    for (const CycleRecord &record : result.records) {
        if (!record.hasPose || record.timeSeconds < 1.0)
            continue;
        const double errors[] = {(record.estimatedPose.x() - record.truePose.x()) / record.fieldXStandardDeviationMeters,
                                 (record.estimatedPose.y() - record.truePose.y()) / record.fieldYStandardDeviationMeters};
        for (const double normalizedError : errors) {
            count++;
            insideOne += std::abs(normalizedError) <= 1 ? 1 : 0;
            insideTwo += std::abs(normalizedError) <= 2 ? 1 : 0;
        }
    }
    const double insideOneFraction = static_cast<double>(insideOne) / count, insideTwoFraction = static_cast<double>(insideTwo) / count;
    std::printf("[uncertainty] inside 1 sigma %.3f, inside 2 sigma %.3f, of %d axis errors\n", insideOneFraction, insideTwoFraction, count);

    EXPECT_GT(insideOneFraction, 0.55);
    EXPECT_LT(insideOneFraction, 0.85);
    EXPECT_GT(insideTwoFraction, 0.85);
}

TEST(ReinitScenarioTest, kidnappedStartInitializesFromCandidates) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 10;
    scenario.resets.clear();

    const SimulationResult result = runScenario(scenario);
    printSummary("kidnapped start", result, 3.0);

    ASSERT_GE(result.reinitEvents.size(), 1u);
    EXPECT_FALSE(result.reinitEvents[0].hadPreviousPose);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(3.0), 0.08);
}

TEST(ReinitScenarioTest, wrongConfidentResetIsFixedByARequestedReinit) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 10;
    scenario.resets[0].error = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2.0, 1.0, 0));
    scenario.reinitRequestTimesSeconds = {1.0};

    const SimulationResult result = Simulation::run(scenario, createConfigWithoutQuickRecovery(scenario));
    printSummary("wrong reset, requested reinit", result, 3.0);

    ASSERT_GE(result.reinitEvents.size(), 1u);
    EXPECT_TRUE(result.reinitEvents[0].wasRequested);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(3.0), 0.08);

    // The event carries its evidence: a 2.2 m jump from a confident pose is many standard deviations, and the frames before it were
    // rejected, since they disagreed with the wrong pose.
    const ReinitEvent &event = result.reinitEvents[0];
    EXPECT_EQ(event.agreeingCandidates, static_cast<int>(event.candidates.size()));
    EXPECT_GT(event.distanceStandardDeviations, 10);
    EXPECT_GT(event.rejectedFramesSincePreviousReinit, 0);
    EXPECT_EQ(static_cast<int>(result.reinitEvents.size()), result.cycleResults.back().reinitCount);
}

TEST(ReinitScenarioTest, wrongConfidentResetIsFixedOnceLost) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 12;
    scenario.resets[0].error = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2.0, 1.0, 0));

    const SimulationResult result = Simulation::run(scenario, createConfigWithoutQuickRecovery(scenario));
    printSummary("wrong reset, lost", result, 8.0);

    ASSERT_GE(result.reinitEvents.size(), 1u);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(8.0), 0.08);
}

/**
 * A push the odometry did not see leaves a confident pose that every frame contradicts. The localizer recovers in about a second. With the
 * quick recovery off, it first waits until it is LOST.
 */
TEST(ReinitScenarioTest, recoversQuicklyFromAPushTheOdometryDidNotSee) {
    const double pushTimeSeconds = 8.0;
    for (const double pushMeters : {0.25, 0.5, 1.0}) {
        ScenarioConfig scenario = Simulation::createDefaultScenario();
        scenario.durationSeconds = 16;
        scenario.shifts = {{pushTimeSeconds, pushMeters, 0, 0}};

        const SimulationResult result = runScenario(scenario);
        const SimulationResult waitingResult = Simulation::run(scenario, createConfigWithoutQuickRecovery(scenario));
        printSummary("unseen push", result, pushTimeSeconds + 1.5);
        printSummary("unseen push, waiting", waitingResult, pushTimeSeconds + 1.5);

        ASSERT_EQ(1u, result.reinitEvents.size());
        EXPECT_LT(result.reinitEvents.front().timeSeconds, pushTimeSeconds + 1.5);
        EXPECT_LT(result.calculateMaximumPositionErrorMeters(pushTimeSeconds + 1.5), 0.08);
        EXPECT_GT(waitingResult.calculateMaximumPositionErrorMeters(pushTimeSeconds + 1.5), 0.8 * pushMeters);
    }
}

/**
 * The robot is held in place for a second while its wheels keep turning, as against a field element or another robot, and odometry reports
 * the whole drive. The pose must follow the cameras while it lasts, and be right as soon as it is over: what was seen before the wheels
 * slipped only repeats the wrong pose.
 */
TEST(ReinitScenarioTest, recoversWhileAndAfterTheWheelsTurnInPlace) {
    const double startSeconds = 8.0, endSeconds = 9.0, stepSeconds = 0.01;
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 14;
    const Trajectory smooth(scenario.trajectory, {});
    double hiddenMeters = 0;
    for (double timeSeconds = startSeconds; timeSeconds < endSeconds; timeSeconds += stepSeconds) {
        const gtsam::Point3 driven = smooth.getSmoothPose(timeSeconds + stepSeconds).translation() - smooth.getSmoothPose(timeSeconds).translation();
        scenario.shifts.push_back({timeSeconds + stepSeconds, -driven.x(), -driven.y(), 0});
        hiddenMeters += driven.norm();
    }

    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.reinit.cooldownSeconds = 0.2;
    const SimulationResult result = Simulation::run(scenario, config);
    const SimulationResult waitingResult = Simulation::run(scenario, createConfigWithoutQuickRecovery(scenario));
    printSummary("wheels turning in place", result, endSeconds + 0.75);
    printSummary("wheels turning in place, waiting", waitingResult, endSeconds + 0.75);

    ASSERT_GT(hiddenMeters, 1.0);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(startSeconds), 0.8 * hiddenMeters);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(endSeconds + 0.75), 0.08);
    EXPECT_GT(waitingResult.calculateMaximumPositionErrorMeters(endSeconds + 0.75), 0.8 * hiddenMeters);
}

/**
 * A confident reset to the other alliance's side has the cameras see tags where the pose puts them behind the robot. Those frames contradict
 * the pose as much as tags at the wrong place in the image do, so the localizer does not wait until it is LOST.
 */
TEST(ReinitScenarioTest, recoversQuicklyFromAResetToTheOtherAlliancesSide) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 8;
    const gtsam::Pose3 trueStartPose = Trajectory(scenario.trajectory, {}).getTruePose(scenario.resets[0].timeSeconds);
    const gtsam::Pose3 otherSide(gtsam::Rot3::Yaw(PI), gtsam::Point3(scenario.trueLayout.lengthMeters, scenario.trueLayout.widthMeters, 0));
    scenario.resets[0].error = trueStartPose.inverse() * otherSide * trueStartPose;

    const SimulationResult result = runScenario(scenario);
    printSummary("reset to the other side", result, 1.5);

    ASSERT_EQ(1u, result.reinitEvents.size());
    std::printf("[reset to the other side] recovered after %.2f s\n", result.reinitEvents.front().timeSeconds);
    EXPECT_LT(result.reinitEvents.front().timeSeconds, 1.0);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(1.5), 0.08);
}

/**
 * The robot stands in front of one tag that was moved by 40 cm, so every frame contradicts its pose, and the candidates solved from the tag
 * agree with each other. A robot that was pushed while it sees one tag looks just the same, and that is the common case in a match, so the
 * pose moves to where the tag says it is, once and quickly.
 */
TEST(ReinitScenarioTest, oneTagThatKeepsContradictingThePoseMovesIt) {
    const gtsam::Pose3 fieldToRobot(gtsam::Rot3::Yaw(PI), gtsam::Point3(2, 4, 0));
    const gtsam::Pose3 tagShift(gtsam::Rot3(), gtsam::Point3(0, 0.4, 0));
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 8;
    scenario.trajectory = Trajectory::Config();
    scenario.trajectory.centerXMeters = fieldToRobot.x();
    scenario.trajectory.centerYMeters = fieldToRobot.y();
    scenario.trajectory.amplitudeXMeters = scenario.trajectory.amplitudeYMeters = 0;
    scenario.trajectory.headingAmplitudeRadians = scenario.trajectory.spinRadiansPerSecond = 0;
    scenario.trajectory.initialHeadingRadians = PI;
    const gtsam::Pose3 layoutPose(gtsam::Rot3(), gtsam::Point3(0, 4, 0.6));
    scenario.trueLayout.tags = {{7, TagConfig()}};
    scenario.trueLayout.tags.at(7).fieldToTag = tagShift * layoutPose;
    scenario.areCandidatesSingleTag = true;
    scenario.candidateError = fieldToRobot.inverse() * tagShift.inverse() * fieldToRobot;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags.at(7).fieldToTag = layoutPose;

    const SimulationResult result = Simulation::run(scenario, config);
    printSummary("one moved tag", result, 1.0);

    ASSERT_EQ(1u, result.reinitEvents.size());
    EXPECT_LT(result.reinitEvents.front().timeSeconds, 1.0);
    EXPECT_NEAR(result.reinitEvents.front().distanceMeters, 0.4, 0.05);
}

TEST(ReinitScenarioTest, recoversAfterABlackoutWithDrift) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 25;
    scenario.odometryScaleError = 0.05;
    scenario.blackouts = {{4.0, 12.0}};

    const SimulationResult result = runScenario(scenario);
    printSummary("blackout with drift", result, 17.0);

    EXPECT_LT(result.calculateMaximumPositionErrorMeters(17.0), 0.08);
}

TEST(ReinitScenarioTest, recoversAfterACollisionMovesTheRobot) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 25;
    scenario.shifts = {{8.0, 0.5, 0.3, 0}};

    const SimulationResult result = runScenario(scenario);
    printSummary("collision", result, 16.0);

    ASSERT_GE(result.reinitEvents.size(), 1u);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(16.0), 0.08);
}

TEST(ReinitScenarioTest, oneWrongCandidateDoesNotTriggerAReinit) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 14;
    scenario.blackouts = {{2.0, 9.0}};
    scenario.shouldGenerateCandidates = false;
    scenario.wrongCandidates = {{8.5, gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(3, 3, 0))}};

    const SimulationResult result = runScenario(scenario);
    printSummary("one wrong candidate", result, 10.0);

    EXPECT_TRUE(result.reinitEvents.empty());
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(10.0), 0.08);
}

TEST(ReinitScenarioTest, flippedSingleTagCandidatesDoNotMisleadAKidnappedStart) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 10;
    scenario.resets.clear();
    scenario.flippedSingleTagCandidateProbability = 0.5;

    const SimulationResult result = runScenario(scenario);
    printSummary("flipped single-tag candidates", result, 3.0);

    ASSERT_GE(result.reinitEvents.size(), 1u);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(3.0), 0.08);
}

/**
 * A confident reset with a wrong heading, such as the wrong alliance or a gyro that was not zeroed: frames disagree with the graph and are
 * rejected, and the one reinit must take the candidates' heading, since they disagree with the gyro persistently.
 * With lens distortion, such a reset used to fault the localizer.
 */
TEST(ReinitScenarioTest, wrongHeadingResetIsCorrectedByAReinit) {
    for (const double headingErrorDegrees : {30.0, 90.0, 180.0}) {
        ScenarioConfig scenario = Simulation::createDefaultScenario();
        scenario.durationSeconds = 15;
        scenario.resets[0].error = gtsam::Pose3(gtsam::Rot3::Yaw(headingErrorDegrees * PI / 180), gtsam::Point3::Zero());

        const SimulationResult result = runScenario(scenario);
        printSummary("heading off by " + std::to_string(static_cast<int>(headingErrorDegrees)) + " deg", result, 9.0);

        ASSERT_FALSE(result.records.back().isFaulted) << headingErrorDegrees;
        ASSERT_EQ(1u, result.reinitEvents.size()) << headingErrorDegrees;
        EXPECT_TRUE(result.reinitEvents[0].isHeadingCorrected) << headingErrorDegrees;
        EXPECT_LT(result.calculateMaximumPositionErrorMeters(9.0), 0.08) << headingErrorDegrees;
        EXPECT_LT(result.calculateMaximumHeadingErrorRadians(9.0), 2 * PI / 180) << headingErrorDegrees;
    }
}

/**
 * With only single-tag candidates, and 95% of them the tag's other, flipped solution (which repeats frame after frame, so flipped candidates
 * agree with each other and outnumber the true ones), only the gyro heading tells them apart. The reinit after a wrong reset must use the
 * true ones.
 */
TEST(ReinitScenarioTest, flippedSingleTagCandidatesAreRejectedByTheGyroHeading) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 14;
    scenario.resets[0].error = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2.0, 1.0, 0));
    scenario.areCandidatesSingleTag = true;
    scenario.flippedSingleTagCandidateProbability = 0.95;

    const SimulationResult result = runScenario(scenario);
    printSummary("single-tag flips with a gyro heading", result, 9.0);

    ASSERT_GE(result.reinitEvents.size(), 1u);
    EXPECT_FALSE(result.reinitEvents[0].isHeadingCorrected);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(9.0), 0.08);
}

/**
 * Without a gyro heading nothing tells a single tag's two solutions apart, and flipped solutions repeat and agree with each other. Those of
 * different tags are in different places though, so single-tag candidates start the graph only once those of two tags agree, and at the
 * right pose.
 */
TEST(ReinitScenarioTest, singleTagCandidatesOfDifferentTagsStartAKidnappedRobot) {
    for (const double flippedProbability : {0.0, 0.5, 0.7}) {
        ScenarioConfig scenario = Simulation::createDefaultScenario();
        scenario.durationSeconds = 8;
        scenario.resets.clear();
        scenario.areCandidatesSingleTag = true;
        scenario.flippedSingleTagCandidateProbability = flippedProbability;

        const SimulationResult result = runScenario(scenario);

        ASSERT_EQ(1u, result.reinitEvents.size()) << flippedProbability;
        EXPECT_FALSE(result.reinitEvents.front().hadPreviousPose);
        EXPECT_LT(result.calculateMaximumPositionErrorMeters(result.reinitEvents.front().timeSeconds + 1), 0.08) << flippedProbability;
    }
}

/**
 * One tag's candidates agree with each other even when all of them are flipped, so a robot that has no pose and sees one tag stays LOST.
 */
TEST(ReinitScenarioTest, singleTagCandidatesOfOneTagCannotStartAKidnappedRobot) {
    const gtsam::Pose3 fieldToRobot(gtsam::Rot3::Yaw(PI), gtsam::Point3(2, 4, 0));
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 4;
    scenario.resets.clear();
    scenario.trajectory = Trajectory::Config();
    scenario.trajectory.centerXMeters = fieldToRobot.x();
    scenario.trajectory.centerYMeters = fieldToRobot.y();
    scenario.trajectory.amplitudeXMeters = scenario.trajectory.amplitudeYMeters = 0;
    scenario.trajectory.headingAmplitudeRadians = scenario.trajectory.spinRadiansPerSecond = 0;
    scenario.trajectory.initialHeadingRadians = PI;
    scenario.trueLayout.tags = {{7, TagConfig()}};
    scenario.trueLayout.tags.at(7).fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 4, 0.6));
    scenario.areCandidatesSingleTag = true;

    const SimulationResult result = runScenario(scenario);

    EXPECT_TRUE(result.reinitEvents.empty());
    EXPECT_FALSE(result.records.back().hasPose);
}

/**
 * Candidates from a solve with a consistent error agree with each other, so they would start a kidnapped robot with a wrong heading. Checked
 * against their own frames' corners, they are not trusted, and the robot stays LOST instead. (A heading error is used because the corners
 * always show it. A heading error combined with a sideways shift can cancel in the image for tags at one distance, and then no corner check
 * can see it.)
 */
TEST(ReinitScenarioTest, candidatesThatDisagreeWithTheirOwnCornersAreNotTrusted) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 8;
    scenario.resets.clear();
    scenario.candidateError = gtsam::Pose3(gtsam::Rot3::Yaw(8 * PI / 180), gtsam::Point3::Zero());
    LocalizerConfig uncheckedConfig = Simulation::createLocalizerConfig(scenario);
    uncheckedConfig.reinit.maximumCandidateReprojectionErrorPixels = INFINITY;

    const SimulationResult checkedResult = runScenario(scenario);
    const SimulationResult uncheckedResult = Simulation::run(scenario, uncheckedConfig);

    // The premise: without the check, the wrong candidates start the graph.
    ASSERT_GE(uncheckedResult.reinitEvents.size(), 1u);
    EXPECT_TRUE(checkedResult.reinitEvents.empty());
    EXPECT_FALSE(checkedResult.records.back().hasPose);
}

TEST(ReinitScenarioTest, candidatesFarFromTheirTagsAreNotTrusted) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 8;
    scenario.resets.clear();
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.reinit.maximumCandidateTagDistanceMeters = 0.5;

    const SimulationResult result = Simulation::run(scenario, config);

    EXPECT_TRUE(result.reinitEvents.empty());
}

TEST(ReinitScenarioTest, kidnappedStartStaysLostWithRewindAndReplayOff) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 8;
    scenario.resets.clear();
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.reinit.isEnabled = false;

    const SimulationResult result = Simulation::run(scenario, config);

    EXPECT_TRUE(result.reinitEvents.empty());
    EXPECT_FALSE(result.records.back().hasPose);
    EXPECT_EQ(Health::LOST, result.records.back().health);
}

/**
 * A two-minute run that checks the graph does not grow and the accuracy holds. The ten-minute version below runs on request:
 * --gtest_also_run_disabled_tests --gtest_filter=*LongSoak*
 */
TEST(SoakTest, graphSizeStaysBounded) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 120;
    scenario.odometryScaleError = 0.02;

    const SimulationResult result = runScenario(scenario);
    printSummary("soak 2 min", result, 1.0);

    uint64_t maximumFactorsEarly = 0, maximumFactorsLate = 0, maximumVariablesEarly = 0, maximumVariablesLate = 0;
    for (const CycleResult &cycleResult : result.cycleResults) {
        const bool isEarly = cycleResult.poseTimeSeconds > 10 && cycleResult.poseTimeSeconds < 40;
        const bool isLate = cycleResult.poseTimeSeconds > 90;
        if (isEarly) {
            maximumFactorsEarly = std::max(maximumFactorsEarly, cycleResult.factorCount);
            maximumVariablesEarly = std::max(maximumVariablesEarly, cycleResult.variableCount);
        }
        if (isLate) {
            maximumFactorsLate = std::max(maximumFactorsLate, cycleResult.factorCount);
            maximumVariablesLate = std::max(maximumVariablesLate, cycleResult.variableCount);
        }
    }
    std::printf("[soak 2 min] factors early %llu late %llu, variables early %llu late %llu\n",
                static_cast<unsigned long long>(maximumFactorsEarly), static_cast<unsigned long long>(maximumFactorsLate),
                static_cast<unsigned long long>(maximumVariablesEarly), static_cast<unsigned long long>(maximumVariablesLate));

    EXPECT_LE(maximumVariablesLate, maximumVariablesEarly * 1.1);
    EXPECT_LE(maximumFactorsLate, maximumFactorsEarly * 1.3);
    EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.03);
}

TEST(SoakTest, DISABLED_LongSoakTenMinutes) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 600;
    scenario.odometryScaleError = 0.02;

    const SimulationResult result = runScenario(scenario);
    printSummary("soak 10 min", result, 1.0);

    EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.03);
    EXPECT_LT(result.cycleResults.back().variableCount, 200u);
}

namespace {
    /**
     * @return a robot that drives over a bump every 3 s, each tilting it by up to 15 degrees along its heading and some across it, and
     * raising its center by 8 cm
     */
    ScenarioConfig createBumpScenario() {
        ScenarioConfig scenario = Simulation::createDefaultScenario();
        scenario.durationSeconds = 20;
        for (double startTimeSeconds = 3; startTimeSeconds < 19; startTimeSeconds += 3) {
            ScenarioConfig::Bump bump;
            bump.startTimeSeconds = startTimeSeconds;
            bump.durationSeconds = 0.8;
            bump.peakPitchRadians = 15 * PI / 180;
            bump.peakRollRadians = (scenario.bumps.size() % 2 == 0 ? 6 : -6) * PI / 180;
            bump.peakHeightMeters = 0.08;
            scenario.bumps.push_back(bump);
        }
        return scenario;
    }

    SimulationResult runWithGyroTilt(const ScenarioConfig &scenario, bool isGyroTiltEnabled) {
        LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
        config.gyroTilt.isEnabled = isGyroTiltEnabled;
        return Simulation::run(scenario, config);
    }
}

/**
 * On a bump the cameras tilt and rise with the robot. With the gyro's tilt every frame taken there fits the pose; without, they contradict
 * it, and the pose is left to the wheels.
 */
TEST(GyroTiltScenarioTest, framesOnBumpsAreUsedWithTheGyrosTilt) {
    const ScenarioConfig scenario = createBumpScenario();

    const SimulationResult withTilt = runWithGyroTilt(scenario, true);
    const SimulationResult withoutTilt = runWithGyroTilt(scenario, false);
    printSummary("bumps, gyro tilt", withTilt, 1.0);
    printSummary("bumps, no gyro tilt", withoutTilt, 1.0);

    EXPECT_LT(withTilt.calculateRmsPositionErrorMeters(1.0), 0.01);
    EXPECT_LT(withTilt.calculateMaximumPositionErrorMeters(1.0), 0.02);
    EXPECT_LT(countDecisions(withTilt, FrameDecision::REJECTED_CHI_SQUARE), 10);
    EXPECT_GT(countDecisions(withoutTilt, FrameDecision::REJECTED_CHI_SQUARE), 100);
    EXPECT_TRUE(withTilt.reinitEvents.empty());
    for (const CycleRecord &record : withTilt.records) {
        ASSERT_LT(std::abs(record.estimatedPose.z()), 0.15) << "the pose stays the one on the floor, at " << record.timeSeconds;
        ASSERT_LT(gtsam::Rot3::Logmap(gtsam::Rot3::Yaw(-record.estimatedPose.rotation().yaw()) * record.estimatedPose.rotation()).norm(), 3 * PI / 180);
    }
}

/**
 * The tilt sits between the robot's pose and the camera's mount, so it goes with everything that changes a camera's place or time: a time
 * offset and noisy timestamps, while the robot tilts at up to 120 degrees per second, and a camera whose pose comes with each frame.
 */
TEST(GyroTiltScenarioTest, theTiltGoesWithTimeOffsetsTimingNoiseAndMovingCameras) {
    ScenarioConfig scenario = createBumpScenario();
    scenario.shouldRecordBatches = true;
    for (SimulatedCamera::Config &camera : scenario.cameras) {
        camera.clockOffsetSeconds = 0.03;
        camera.captureTimeStandardDeviationSeconds = 0.004;
    }
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.gyroTilt.isEnabled = true;
    for (auto &[cameraID, camera] : config.cameras) {
        camera.timeOffsetSeconds = 0.03;
        camera.captureTimeStandardDeviationSeconds = 0.004;
    }

    const SimulationResult result = Simulation::run(scenario, config);
    printSummary("bumps, 30 ms offset, 4 ms timing noise", result, 1.0);

    EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.015);
    // The tilt changes at a steady rate over the offset only roughly, so a frame in a hundred taken in the middle of a bump does not fit.
    EXPECT_LT(countDecisions(result, FrameDecision::REJECTED_CHI_SQUARE), 30);

    // The same batches, with every camera's pose in its frames and a wrong mount in the config, give the same poses.
    LocalizerConfig movingConfig = config;
    for (auto &[cameraID, camera] : movingConfig.cameras)
        camera.robotToCamera = gtsam::Pose3();
    Localizer localizer(movingConfig);
    CycleResult last;
    for (CycleBatch batch : result.batches) {
        for (TagFrame &frame : batch.tagFrames)
            frame.robotToCamera = config.cameras.at(frame.cameraID).robotToCamera;
        last = localizer.process(batch);
    }
    EXPECT_TRUE(gtsam::assert_equal(result.cycleResults.back().fieldToRobot, last.fieldToRobot, 1e-9));
}

/**
 * A gyro whose level is off tilts the cameras by that on the flat floor too. The tags show it, since a pose's roll and pitch are held only
 * as tightly as the gyro's are trusted.
 */
TEST(GyroTiltScenarioTest, aGyroThatReadsHalfADegreeOffCostsLittle) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.gyroTiltErrorRadians = 0.5 * PI / 180;

    const SimulationResult result = runWithGyroTilt(scenario, true);
    printSummary("gyro tilt off by 0.5 deg", result, 1.0);

    EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.01);
    EXPECT_LT(countDecisions(result, FrameDecision::REJECTED_CHI_SQUARE), 10);
    EXPECT_TRUE(result.reinitEvents.empty());
}

/**
 * Steps that carry no tilt count as level, so the setting is safe with odometry that does not know it.
 */
TEST(GyroTiltScenarioTest, stepsWithoutATiltCountAsLevel) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.isGyroTiltReported = false;

    const SimulationResult result = runWithGyroTilt(scenario, true);
    printSummary("no tilt reported", result, 1.0);

    EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.01);
}

/**
 * The recovery checks each candidate against its own frame's corners from a pose on the floor, which must be tilted as the robot was: a
 * robot that loses its pose on a ramp is found while it still stands on it.
 */
TEST(GyroTiltScenarioTest, recoversWhileTheRobotStandsOnARamp) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 8;
    scenario.resets[0].error = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2, 1, 0));
    ScenarioConfig::Bump ramp;
    ramp.startTimeSeconds = -4;
    ramp.durationSeconds = 32;
    ramp.peakPitchRadians = 15 * PI / 180;
    ramp.peakHeightMeters = 0.15;
    scenario.bumps.push_back(ramp);

    const SimulationResult withTilt = runWithGyroTilt(scenario, true);
    const SimulationResult withoutTilt = runWithGyroTilt(scenario, false);
    printSummary("recovery on a ramp, gyro tilt", withTilt, 3.0);
    printSummary("recovery on a ramp, no gyro tilt", withoutTilt, 3.0);

    ASSERT_FALSE(withTilt.reinitEvents.empty());
    EXPECT_TRUE(withoutTilt.reinitEvents.empty());
    EXPECT_LT(withTilt.calculateMaximumPositionErrorMeters(3.0), 0.05);
}
