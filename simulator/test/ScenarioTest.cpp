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
 * Scenario A: Partial occlusion / glare or false-positive behind-camera tag in 40% of multi-tag frames.
 * Per-tag isolation drops only the corrupted or out-of-view tag and keeps the clean tag(s) in the same frame,
 * maintaining high frame acceptance and centimeter-level accuracy while odometry alone drifts.
 */
TEST(ScenarioTest, perTagIsolationRecoversMultiTagFramesWithOneCorruptedOrOutOfViewTag) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 30;
    scenario.odometryScaleError = 0.02;
    scenario.trajectory.phaseXRadians = -PI / 2;
    scenario.shouldRecordBatches = true;

    const LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    const SimulationResult cleanRun = Simulation::run(scenario, config);

    Localizer localizer(config);
    int totalFrames = 0, multiTagFrames = 0, injectedCorrupted = 0, injectedOutOfView = 0;
    int acceptedFrames = 0, rejectedChi2 = 0, rejectedOutOfView = 0;
    double squaredPosErrorSum = 0.0, maxPosError = 0.0;
    int errorCount = 0;

    for (size_t i = 0; i < cleanRun.batches.size(); i++) {
        CycleBatch batch = cleanRun.batches[i];
        const gtsam::Pose3 truePose = cleanRun.records[i].truePose;
        for (TagFrame &frame : batch.tagFrames) {
            totalFrames++;
            if (frame.tags.size() < 2)
                continue;
            multiTagFrames++;
            // Corrupt 40% of multi-tag frames deterministically: 20% get a 40 px corner occlusion on 1 tag,
            // 20% get an extra false-positive tag located behind the camera.
            const int bucket = multiTagFrames % 5;
            if (bucket == 0) {
                frame.tags.back().cornersPixels[0] += 40.0;
                frame.tags.back().cornersPixels[1] -= 30.0;
                injectedCorrupted++;
            } else if (bucket == 2) {
                const gtsam::Pose3 fieldToCam = truePose * config.cameras.at(frame.cameraID).robotToCamera;
                for (const auto &[tagID, tagConfig] : config.tags) {
                    const bool alreadyPresent = std::any_of(frame.tags.begin(), frame.tags.end(),
                                                            [tagID](const TagObservation &t) { return t.tagID == tagID; });
                    if (alreadyPresent)
                        continue;
                    const gtsam::Point3 tagInCam = fieldToCam.transformTo(tagConfig.fieldToTag.translation());
                    if (tagInCam.x() < -1.0) {
                        frame.tags.push_back({tagID, {600, 380, 680, 380, 680, 300, 600, 300}});
                        injectedOutOfView++;
                        break;
                    }
                }
            }
        }
        const CycleResult result = localizer.process(batch);
        ASSERT_FALSE(result.isFaulted) << result.faultMessage;
        for (const FrameReport &report : result.frameReports) {
            if (report.decision == FrameDecision::ACCEPTED)
                acceptedFrames++;
            else if (report.decision == FrameDecision::REJECTED_CHI_SQUARE)
                rejectedChi2++;
            else if (report.decision == FrameDecision::REJECTED_OUT_OF_VIEW)
                rejectedOutOfView++;
        }
        if (result.hasPose && result.poseTimeSeconds >= 1.0) {
            const double err = (result.fieldToRobot.translation() - truePose.translation()).head<2>().norm();
            squaredPosErrorSum += err * err;
            maxPosError = std::max(maxPosError, err);
            errorCount++;
        }
    }
    const double rmsPosError = std::sqrt(squaredPosErrorSum / errorCount);
    std::printf("[partial occlusion + OOV] frames %d (multi-tag %d, corrupted %d, OOV %d): accepted %d (%.1f%%), chi2-rej %d, oov-rej %d; "
                "RMS %.4f m, max %.4f m\n",
                totalFrames, multiTagFrames, injectedCorrupted, injectedOutOfView, acceptedFrames,
                100.0 * acceptedFrames / totalFrames, rejectedChi2, rejectedOutOfView, rmsPosError, maxPosError);

    ASSERT_GT(injectedCorrupted, 100);
    ASSERT_GT(injectedOutOfView, 100);
    EXPECT_EQ(0, rejectedOutOfView);
    EXPECT_GT(acceptedFrames, 0.98 * totalFrames);
    EXPECT_LT(rmsPosError, 0.01);
    EXPECT_LT(maxPosError, 0.04);
}

/**
 * Scenario B: A fixed-map match where one frequently seen field AprilTag was bumped 15 cm off the official layout.
 * Multi-tag frames that see the bumped tag alongside clean tags must isolate and drop the bumped tag while keeping
 * the clean tags, whereas single-tag frames seeing only the bumped tag must remain rejected.
 */
TEST(ScenarioTest, bumpedFieldTagIsIsolatedInMultiTagFrames) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 30;
    scenario.odometryScaleError = 0.02;
    scenario.trajectory.phaseXRadians = -PI / 2;

    const FieldLayout officialLayout = scenario.trueLayout;
    const LocalizerConfig officialConfig = Simulation::createLocalizerConfig(scenario);

    // Find the most-seen tag in a clean run, then bump it 15 cm in the real world while the robot keeps the official layout.
    const SimulationResult baseline = Simulation::run(scenario, officialConfig);
    std::map<int, int> tagCounts;
    for (const CycleResult &cr : baseline.cycleResults)
        for (const FrameReport &fr : cr.frameReports)
            if (fr.decision == FrameDecision::ACCEPTED)
                for (const int id : fr.tagIDs)
                    tagCounts[id]++;
    int bumpedTagID = -1, bestCount = -1;
    for (const auto &[id, count] : tagCounts) {
        if (count > bestCount) {
            bestCount = count;
            bumpedTagID = id;
        }
    }
    ASSERT_GT(bumpedTagID, 0);

    gtsam::Pose3 &trueBumpedTag = scenario.trueLayout.tags.at(bumpedTagID).fieldToTag;
    trueBumpedTag = trueBumpedTag * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.0, 0.15, 0.0));
    scenario.shouldRecordBatches = true;

    const SimulationResult result = Simulation::run(scenario, officialConfig);
    int totalFrames = 0, accepted = 0, rejectedChi2 = 0;
    int multiTagWithBumped = 0, multiTagRecoveredWithoutBumped = 0;
    for (size_t i = 0; i < result.batches.size(); i++) {
        for (const TagFrame &frame : result.batches[i].tagFrames) {
            totalFrames++;
            const bool hasBumped = std::any_of(frame.tags.begin(), frame.tags.end(),
                                               [bumpedTagID](const TagObservation &t) { return t.tagID == bumpedTagID; });
            if (hasBumped && frame.tags.size() >= 2)
                multiTagWithBumped++;
        }
        for (const FrameReport &report : result.cycleResults[i].frameReports) {
            if (report.decision == FrameDecision::ACCEPTED)
                accepted++;
            else if (report.decision == FrameDecision::REJECTED_CHI_SQUARE)
                rejectedChi2++;
        }
    }
    // Count how many accepted reports dropped the bumped tag from a multi-tag frame containing it.
    for (const CycleResult &cr : result.cycleResults) {
        for (const FrameReport &report : cr.frameReports) {
            if (report.decision != FrameDecision::ACCEPTED)
                continue;
            const bool keptBumped = std::find(report.tagIDs.begin(), report.tagIDs.end(), bumpedTagID) != report.tagIDs.end();
            if (!keptBumped) {
                // Match against original frame to check if bumpedTagID was in the raw frame.
                for (const CycleBatch &batch : result.batches) {
                    for (const TagFrame &frame : batch.tagFrames) {
                        if (frame.cameraID == report.cameraID && frame.captureTimeSeconds == report.captureTimeSeconds && frame.tags.size() >= 2) {
                            const bool hadBumped = std::any_of(frame.tags.begin(), frame.tags.end(),
                                                               [bumpedTagID](const TagObservation &t) { return t.tagID == bumpedTagID; });
                            if (hadBumped)
                                multiTagRecoveredWithoutBumped++;
                        }
                    }
                }
            }
        }
    }
    std::printf("[bumped tag %d (15 cm)] frames %d, accepted %d (%.1f%%), chi2-rej %d; multi-tag w/ bumped %d, recovered w/o bumped %d; "
                "RMS %.4f m, max %.4f m, reinits %zu\n",
                bumpedTagID, totalFrames, accepted, 100.0 * accepted / totalFrames, rejectedChi2,
                multiTagWithBumped, multiTagRecoveredWithoutBumped,
                result.calculateRmsPositionErrorMeters(1.0), result.calculateMaximumPositionErrorMeters(1.0),
                result.reinitEvents.size());

    ASSERT_GT(multiTagWithBumped, 50);
    EXPECT_GT(multiTagRecoveredWithoutBumped, 0.9 * multiTagWithBumped);
    EXPECT_TRUE(result.reinitEvents.empty());
    EXPECT_LT(result.calculateRmsPositionErrorMeters(1.0), 0.01);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(1.0), 0.04);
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

    ASSERT_EQ(1u, first.reinitEvents.size()) << "the run must include a reinit, the most complex path";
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

    const SimulationResult result = runScenario(scenario);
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

    const SimulationResult result = runScenario(scenario);
    printSummary("wrong reset, lost", result, 8.0);

    ASSERT_GE(result.reinitEvents.size(), 1u);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(8.0), 0.08);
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
 * rejected, so the localizer goes LOST, and the reinit must take the candidates' heading, since they disagree with the gyro persistently.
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
        ASSERT_GE(result.reinitEvents.size(), 1u) << headingErrorDegrees;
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
 * Without a gyro heading nothing tells a single tag's two solutions apart, and flipped solutions repeat and agree with each other, so single-tag
 * candidates alone must not start the graph: it stays LOST rather than lock onto a flipped pose.
 */
TEST(ReinitScenarioTest, singleTagCandidatesAloneCannotStartAKidnappedRobot) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 8;
    scenario.resets.clear();
    scenario.areCandidatesSingleTag = true;
    scenario.flippedSingleTagCandidateProbability = 0.7;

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
