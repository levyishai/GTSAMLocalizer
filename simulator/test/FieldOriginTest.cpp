#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::simulator;

namespace {
    constexpr double PI = 3.14159265358979323846;

    /**
     * @return the config with its tags and its field's center in the coordinates of another origin
     */
    LocalizerConfig moveOrigin(LocalizerConfig config, const gtsam::Pose2 &newOrigin) {
        for (auto &[tagID, tag] : config.tags)
            tag.fieldToTag = gtsam::Pose3(newOrigin).between(tag.fieldToTag);
        config.fieldCenter = newOrigin.between(config.fieldCenter);
        return config;
    }

    CycleBatch moveOrigin(CycleBatch batch, const gtsam::Pose2 &newOrigin) {
        for (PoseReset &reset : batch.resets)
            reset.fieldToRobot = gtsam::Pose3(newOrigin).between(reset.fieldToRobot);
        for (PoseCandidate &candidate : batch.poseCandidates)
            candidate.fieldToRobot = gtsam::Pose3(newOrigin).between(candidate.fieldToRobot);
        return batch;
    }

    struct OriginDifference {
        double positionMeters = 0;
        double rotationRadians = 0;
        double relativeCovariance = 0;
        double tagPositionMeters = 0;
        int poseCount = 0;
        int reinitCount = 0;
        int acceptedFrameCount = 0;
    };

    /**
     * Solves one run's batches twice, in the scenario's own coordinates and in another origin's, and compares every cycle's result, moved
     * back. Everything discrete must be the same: the health, every frame's decision and the reinitializations.
     */
    OriginDifference compareOrigins(ScenarioConfig scenario, const LocalizerConfig &config, const gtsam::Pose2 &newOrigin) {
        scenario.shouldRecordBatches = true;
        const SimulationResult run = Simulation::run(scenario, config);
        Localizer localizer(config), movedLocalizer(moveOrigin(config, newOrigin));
        OriginDifference difference;
        for (const CycleBatch &batch : run.batches) {
            const CycleResult expected = localizer.process(batch);
            const CycleResult actual = movedLocalizer.process(moveOrigin(batch, newOrigin));
            EXPECT_FALSE(actual.isFaulted) << actual.faultMessage;
            EXPECT_EQ(expected.hasPose, actual.hasPose) << batch.cycleID;
            EXPECT_EQ(expected.health, actual.health) << batch.cycleID;
            EXPECT_EQ(expected.reinitCount, actual.reinitCount) << batch.cycleID;
            EXPECT_EQ(expected.frameReports.size(), actual.frameReports.size()) << batch.cycleID;
            if (::testing::Test::HasFailure())
                return difference;
            for (size_t i = 0; i < expected.frameReports.size(); i++) {
                EXPECT_EQ(expected.frameReports[i].decision, actual.frameReports[i].decision) << batch.cycleID;
                difference.acceptedFrameCount += expected.frameReports[i].decision == FrameDecision::ACCEPTED;
            }
            difference.reinitCount = expected.reinitCount;
            if (!expected.hasPose)
                continue;
            difference.poseCount++;
            const gtsam::Pose3 error = expected.fieldToRobot.between(gtsam::Pose3(newOrigin) * actual.fieldToRobot);
            difference.positionMeters = std::max(difference.positionMeters, error.translation().norm());
            difference.rotationRadians = std::max(difference.rotationRadians, gtsam::Rot3::Logmap(error.rotation()).norm());
            if (expected.hasCovariance)
                difference.relativeCovariance = std::max(difference.relativeCovariance,
                                                         (expected.covariance - actual.covariance).norm() / expected.covariance.norm());
        }
        const MapState expectedMap = localizer.exportMap(), actualMap = movedLocalizer.exportMap();
        for (const auto &[tagID, tag] : expectedMap.tags) {
            const gtsam::Pose3 actualTag = gtsam::Pose3(newOrigin) * actualMap.tags.at(tagID).fieldToTag;
            difference.tagPositionMeters = std::max(difference.tagPositionMeters, (actualTag.translation() - tag.fieldToTag.translation()).norm());
        }
        std::printf("[field origin] %d poses, %d accepted frames, %d reinits: position %.2g m, rotation %.2g rad, covariance %.2g, tags %.2g m\n",
                    difference.poseCount, difference.acceptedFrameCount, difference.reinitCount, difference.positionMeters,
                    difference.rotationRadians, difference.relativeCovariance, difference.tagPositionMeters);
        return difference;
    }

    void expectSameResults(const OriginDifference &difference) {
        EXPECT_GT(difference.poseCount, 100);
        EXPECT_GT(difference.acceptedFrameCount, 100);
        EXPECT_LT(difference.positionMeters, 1e-9);
        EXPECT_LT(difference.rotationRadians, 1e-9);
        EXPECT_LT(difference.relativeCovariance, 1e-6);
        EXPECT_LT(difference.tagPositionMeters, 1e-9);
    }

    /** The origins WPILib offers, and one no field has, which no symmetry of the field can hide an error under. */
    std::vector<gtsam::Pose2> getOrigins(const LocalizerConfig &config) {
        return {config.fieldCenter, gtsam::Pose2(config.fieldLengthMeters, config.fieldWidthMeters, PI), gtsam::Pose2(3, -2, 0.7)};
    }
}

/**
 * Where the field's origin is only names the coordinates: from any origin, the same drive gives the same results, with a fixed map.
 */
TEST(FieldOriginTest, aFixedMapGivesTheSameResultsFromAnyOrigin) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    const LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    for (const gtsam::Pose2 &origin : getOrigins(config))
        expectSameResults(compareOrigins(scenario, config, origin));
}

/**
 * A robot with no start pose is found from the pose candidates, which are trusted only on the field: that check too is of the field, not of
 * the coordinates.
 */
TEST(FieldOriginTest, aKidnappedStartIsFoundFromAnyOrigin) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.resets.clear();
    const LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    for (const gtsam::Pose2 &origin : getOrigins(config)) {
        const OriginDifference difference = compareOrigins(scenario, config, origin);
        expectSameResults(difference);
        EXPECT_GT(difference.reinitCount, 0);
    }
}

/**
 * The learned tags are the same field too.
 */
TEST(FieldOriginTest, theLearnedTagsAreTheSameFromAnyOrigin) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 6;
    for (auto &[tagID, tag] : scenario.trueLayout.tags)
        tag.fieldToTag = tag.fieldToTag * gtsam::Pose3(gtsam::Rot3::Yaw(0.01 * (tagID % 3 - 1)), gtsam::Point3(0.01 * (tagID % 4), -0.02, 0));
    LocalizerConfig config = Simulation::createLocalizerConfig(Simulation::createDefaultScenario());
    config.tagEstimation.mode = EstimationMode::ESTIMATED;
    for (const gtsam::Pose2 &origin : getOrigins(config))
        expectSameResults(compareOrigins(scenario, config, origin));
}
