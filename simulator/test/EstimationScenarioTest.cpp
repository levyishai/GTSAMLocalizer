#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/MapFile.h"
#include "gtsamlocalizer/simulator/Random.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::simulator;

namespace {
    constexpr double PI = 3.14159265358979323846;
    constexpr double DEGREES = PI / 180;

    const QuantityEstimate *findEstimate(const EstimationReport &report, QuantityKind kind, int id) {
        for (const QuantityEstimate &estimate : report.quantities)
            if (estimate.kind == kind && estimate.id == id)
                return &estimate;
        return nullptr;
    }

    gtsam::Pose3 toPose(const std::vector<double> &value) {
        return gtsam::Pose3(gtsam::Rot3::Ypr(value[5], value[4], value[3]), gtsam::Point3(value[0], value[1], value[2]));
    }

    double calculateAngleDifferenceRadians(double first, double second) {
        return std::abs(std::remainder(first - second, 2 * PI));
    }

    /**
     * @return the tags in the order of how many accepted frames saw them, most first
     */
    std::vector<int> findMostSeenTags(const SimulationResult &result) {
        std::map<int, int> counts;
        for (const CycleResult &cycleResult : result.cycleResults)
            for (const FrameReport &report : cycleResult.frameReports)
                if (report.decision == FrameDecision::ACCEPTED)
                    for (const int tagID : report.tagIDs)
                        counts[tagID]++;
        std::vector<std::pair<int, int>> countedTags;
        for (const auto &[tagID, count] : counts)
            countedTags.emplace_back(count, tagID);
        std::sort(countedTags.rbegin(), countedTags.rend());
        std::vector<int> tagIDs;
        for (const auto &[count, tagID] : countedTags)
            tagIDs.push_back(tagID);
        return tagIDs;
    }

    /**
     * Runs the scenario, and fails the test if the localizer faulted, with the fault message.
     */
    SimulationResult runChecked(const ScenarioConfig &scenario, const LocalizerConfig &config) {
        SimulationResult result = Simulation::run(scenario, config);
        for (const CycleResult &cycleResult : result.cycleResults) {
            if (cycleResult.isFaulted) {
                ADD_FAILURE() << "The localizer faulted at cycle " << cycleResult.cycleID << ": " << cycleResult.faultMessage;
                break;
            }
        }
        return result;
    }

    ScenarioConfig createLearningScenario(double durationSeconds) {
        ScenarioConfig scenario = Simulation::createDefaultScenario();
        scenario.durationSeconds = durationSeconds;
        return scenario;
    }

    /**
     * A field whose tags are each moved by a random amount: up to the shift in x and y, a third of it in height, up to the angle in yaw,
     * and two thirds of the angle in roll and pitch.
     */
    FieldLayout perturbLayout(const FieldLayout &layout, double maximumShiftMeters, double maximumAngleRadians, std::uint64_t seed) {
        Random random(seed);
        FieldLayout perturbedLayout = layout;
        for (auto &[tagID, tag] : perturbedLayout.tags) {
            // One draw per statement, last argument first, so every compiler draws the same field (see the simulator's
            // createNoisyOdometryStep).
            const double zShift = random.uniform(-maximumShiftMeters, maximumShiftMeters) / 3;
            const double yShift = random.uniform(-maximumShiftMeters, maximumShiftMeters);
            const double xShift = random.uniform(-maximumShiftMeters, maximumShiftMeters);
            const gtsam::Point3 shift(xShift, yShift, zShift);
            const double roll = random.uniform(-maximumAngleRadians, maximumAngleRadians) * 2 / 3;
            const double pitch = random.uniform(-maximumAngleRadians, maximumAngleRadians) * 2 / 3;
            const double yaw = random.uniform(-maximumAngleRadians, maximumAngleRadians);
            const gtsam::Rot3 turn = gtsam::Rot3::Ypr(yaw, pitch, roll);
            tag.fieldToTag = gtsam::Pose3(turn * tag.fieldToTag.rotation(), tag.fieldToTag.translation() + shift);
        }
        return perturbedLayout;
    }

    struct MapError {
        int tagCount = 0;
        double rmsPositionErrorMeters = 0;
        double maximumPositionErrorMeters = 0;
        double rmsHeightErrorMeters = 0;
        double maximumYawErrorRadians = 0;
    };

    /**
     * Compares pairs of tag poses, {learned, true}, after removing the whole map's x, y and yaw (which the data cannot observe: the gauge
     * pins it). Heights are compared as they are, since they are observable.
     */
    MapError compareTagPoses(const std::vector<std::pair<gtsam::Pose3, gtsam::Pose3>> &pairs) {
        MapError error;
        error.tagCount = static_cast<int>(pairs.size());
        if (pairs.empty())
            return error;

        Eigen::Vector2d learnedCenter = Eigen::Vector2d::Zero(), trueCenter = Eigen::Vector2d::Zero();
        for (const auto &[learned, truth] : pairs) {
            learnedCenter += learned.translation().head<2>();
            trueCenter += truth.translation().head<2>();
        }
        learnedCenter /= pairs.size();
        trueCenter /= pairs.size();
        double sinSum = 0, cosSum = 0;
        for (const auto &[learned, truth] : pairs) {
            const Eigen::Vector2d l = learned.translation().head<2>() - learnedCenter, t = truth.translation().head<2>() - trueCenter;
            sinSum += l.x() * t.y() - l.y() * t.x();
            cosSum += l.x() * t.x() + l.y() * t.y();
        }
        const double alignmentYawRadians = std::atan2(sinSum, cosSum);
        const Eigen::Rotation2Dd alignment(alignmentYawRadians);

        double squaredPositionSum = 0, squaredHeightSum = 0;
        for (const auto &[learned, truth] : pairs) {
            const Eigen::Vector2d alignedPosition = alignment * (learned.translation().head<2>() - learnedCenter) + trueCenter;
            const double positionError = (alignedPosition - truth.translation().head<2>()).norm();
            const double heightError = learned.z() - truth.z();
            squaredPositionSum += positionError * positionError;
            squaredHeightSum += heightError * heightError;
            error.maximumPositionErrorMeters = std::max(error.maximumPositionErrorMeters, positionError);
            error.maximumYawErrorRadians = std::max(error.maximumYawErrorRadians,
                                                    calculateAngleDifferenceRadians(learned.rotation().yaw() + alignmentYawRadians, truth.rotation().yaw()));
        }
        error.rmsPositionErrorMeters = std::sqrt(squaredPositionSum / pairs.size());
        error.rmsHeightErrorMeters = std::sqrt(squaredHeightSum / pairs.size());
        return error;
    }

    /**
     * Compares the learned tags that tightened with the true ones, as compareTagPoses does.
     */
    MapError compareLearnedMap(const EstimationReport &report, const FieldLayout &trueLayout) {
        std::vector<std::pair<gtsam::Pose3, gtsam::Pose3>> pairs;
        for (const QuantityEstimate &estimate : report.quantities)
            if (estimate.kind == QuantityKind::TAG_POSE && estimate.isTightened)
                pairs.emplace_back(toPose(estimate.value), trueLayout.tags.at(estimate.id).fieldToTag);
        return compareTagPoses(pairs);
    }

    double calculateRmsShiftMeters(const FieldLayout &first, const FieldLayout &second) {
        double squaredSum = 0;
        for (const auto &[tagID, tag] : first.tags)
            squaredSum += (tag.fieldToTag.translation() - second.tags.at(tagID).fieldToTag.translation()).squaredNorm();
        return std::sqrt(squaredSum / first.tags.size());
    }

    void printMapError(const std::string &name, const MapError &error) {
        std::printf("[%s] %d tightened tags: position RMS %.4f m, max %.4f m, height RMS %.4f m, max yaw %.3f deg\n", name.c_str(),
                    error.tagCount, error.rmsPositionErrorMeters, error.maximumPositionErrorMeters, error.rmsHeightErrorMeters,
                    error.maximumYawErrorRadians / DEGREES);
    }
}

/**
 * LEARN on a field where one often seen tag is 5 cm and 2 degrees from the layout: the tag must be learned to within a centimeter. (One
 * wrong tag among many barely moves the robot either way, so the robot's accuracy is checked in the LEARN-FULL test.)
 */
TEST(EstimationScenarioTest, learnRecoversOneMisplacedTag) {
    const ScenarioConfig scenario = createLearningScenario(30);
    const int tagID = findMostSeenTags(Simulation::run(scenario, Simulation::createLocalizerConfig(scenario))).front();
    const gtsam::Pose3 trueFieldToTag = scenario.trueLayout.tags.at(tagID).fieldToTag;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags.at(tagID).fieldToTag = trueFieldToTag * gtsam::Pose3(gtsam::Rot3::Yaw(2 * DEGREES), gtsam::Point3(0, 0.05, 0));
    config.tagEstimation = TagEstimationConfig::createLearn();

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *estimate = findEstimate(result.finalEstimationReport, QuantityKind::TAG_POSE, tagID);
    ASSERT_NE(nullptr, estimate);
    const gtsam::Pose3 learnedFieldToTag = toPose(estimate->value);
    const double positionErrorMeters = (learnedFieldToTag.translation() - trueFieldToTag.translation()).norm();
    const double yawErrorRadians = calculateAngleDifferenceRadians(learnedFieldToTag.rotation().yaw(), trueFieldToTag.rotation().yaw());
    std::printf("[learn one tag] tag %d learned to %.4f m and %.3f deg\n", tagID, positionErrorMeters, yawErrorRadians / DEGREES);

    EXPECT_TRUE(estimate->isTightened);
    EXPECT_LT(positionErrorMeters, 0.01);
    EXPECT_LT(yawErrorRadians, 0.5 * DEGREES);
}

/**
 * LEARN-FULL on a field whose every tag is moved by up to 8 cm and 3 degrees (and a third and two thirds of that in height and tilt): the
 * learned map must match the true one to about a centimeter, after removing the whole map's x, y and yaw, and the heights must be right
 * as they are, since the cameras' known heights make them observable.
 */
TEST(EstimationScenarioTest, learnFullRecoversAShiftedAndTiltedField) {
    ScenarioConfig scenario = createLearningScenario(60);
    const FieldLayout officialLayout = scenario.trueLayout;
    scenario.trueLayout = perturbLayout(officialLayout, 0.08, 3 * DEGREES, 7);
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = officialLayout.tags;
    LocalizerConfig fixedConfig = config;
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    const SimulationResult result = runChecked(scenario, config);
    const SimulationResult fixedResult = runChecked(scenario, fixedConfig);
    const MapError error = compareLearnedMap(result.finalEstimationReport, scenario.trueLayout);
    printMapError("learn full", error);
    std::printf("[learn full] injected RMS shift %.4f m; robot RMS %.4f m learning, %.4f m fixed\n",
                calculateRmsShiftMeters(officialLayout, scenario.trueLayout), result.calculateRmsPositionErrorMeters(30),
                fixedResult.calculateRmsPositionErrorMeters(30));

    // The premise: the injected errors are far larger than the limits below.
    EXPECT_GT(calculateRmsShiftMeters(officialLayout, scenario.trueLayout), 0.05);
    EXPECT_GE(error.tagCount, 6);
    EXPECT_LT(error.rmsPositionErrorMeters, 0.015);
    EXPECT_LT(error.maximumPositionErrorMeters, 0.04);
    EXPECT_LT(error.rmsHeightErrorMeters, 0.015);
    EXPECT_LT(error.maximumYawErrorRadians, 1.5 * DEGREES);
    EXPECT_LT(result.calculateRmsPositionErrorMeters(30), fixedResult.calculateRmsPositionErrorMeters(30));
}

/**
 * LEARN-FULL with cameras whose timestamps have 8 ms of noise, which the config's captureTimeStandardDeviationSeconds says. The tags of
 * one frame are seen at one moment, so the frame's timing error must be eliminated from all of them together: the map is then learned
 * to under 3 mm. With a timing error of its own for each tag of a frame, the same run learns it to over 4 mm.
 */
TEST(EstimationScenarioTest, learnFullWithTimingNoiseKeepsTheTagsOfAFrameTogether) {
    ScenarioConfig scenario = createLearningScenario(40);
    scenario.seed = 2;
    const FieldLayout officialLayout = scenario.trueLayout;
    scenario.trueLayout = perturbLayout(officialLayout, 0.08, 3 * DEGREES, 9);
    const double captureTimeStandardDeviationSeconds = 0.008;
    for (SimulatedCamera::Config &camera : scenario.cameras)
        camera.captureTimeStandardDeviationSeconds = captureTimeStandardDeviationSeconds;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = officialLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();
    for (auto &[cameraID, camera] : config.cameras)
        camera.captureTimeStandardDeviationSeconds = captureTimeStandardDeviationSeconds;

    const SimulationResult result = runChecked(scenario, config);
    const MapError error = compareLearnedMap(result.finalEstimationReport, scenario.trueLayout);
    printMapError("learn full with timing noise", error);
    std::printf("[learn full with timing noise] robot RMS %.4f m from 20 s\n", result.calculateRmsPositionErrorMeters(20));

    EXPECT_GE(error.tagCount, 6);
    EXPECT_LT(error.rmsPositionErrorMeters, 0.0032);
    EXPECT_LT(error.maximumPositionErrorMeters, 0.006);
    EXPECT_LT(result.calculateRmsPositionErrorMeters(20), 0.012);
}

/**
 * A tag's corners do not move in proportion to its pose, so an estimate far from where the solver linearized it is off by more than the
 * noise explains. The solver therefore linearizes the learned tags again as they move, and a layout 10 cm and 5 degrees off is learned as
 * well as a nearly right one.
 */
TEST(EstimationScenarioTest, learnFullIsAsAccurateFromALayoutFarOff) {
    ScenarioConfig scenario = createLearningScenario(40);
    const FieldLayout officialLayout = scenario.trueLayout;
    scenario.trueLayout = perturbLayout(officialLayout, 0.10, 5 * DEGREES, 3);
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = officialLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    const MapError error = compareLearnedMap(runChecked(scenario, config).finalEstimationReport, scenario.trueLayout);
    printMapError("learn full, layout far off", error);

    EXPECT_GE(error.tagCount, 6);
    EXPECT_LT(error.rmsPositionErrorMeters, 0.0025);
}

/**
 * With the AVERAGE gauge, one tag 25 cm and 5 degrees from the layout is learned, and the rest of the map stays where it is.
 */
TEST(EstimationScenarioTest, oneBadlyPlacedTagIsLearnedWithoutMovingTheOthers) {
    ScenarioConfig scenario = createLearningScenario(40);
    const int tagID = findMostSeenTags(Simulation::run(scenario, Simulation::createLocalizerConfig(scenario))).front();
    const FieldLayout officialLayout = scenario.trueLayout;
    gtsam::Pose3 &trueFieldToTag = scenario.trueLayout.tags.at(tagID).fieldToTag;
    trueFieldToTag = trueFieldToTag * gtsam::Pose3(gtsam::Rot3::Yaw(5 * DEGREES), gtsam::Point3(0.1, 0.23, 0));
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = officialLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *badTag = findEstimate(result.finalEstimationReport, QuantityKind::TAG_POSE, tagID);
    ASSERT_NE(nullptr, badTag);
    const double badTagErrorMeters = (toPose(badTag->value).translation() - trueFieldToTag.translation()).norm();
    double maximumOtherErrorMeters = 0;
    int otherTagCount = 0;
    for (const QuantityEstimate &estimate : result.finalEstimationReport.quantities) {
        if (estimate.kind != QuantityKind::TAG_POSE || estimate.id == tagID || !estimate.isTightened)
            continue;
        otherTagCount++;
        maximumOtherErrorMeters = std::max(maximumOtherErrorMeters,
                                           (toPose(estimate.value).translation() - officialLayout.tags.at(estimate.id).fieldToTag.translation()).norm());
    }
    std::printf("[one bad tag] tag %d learned to %.4f m; %d other tightened tags moved at most %.4f m\n", tagID, badTagErrorMeters,
                otherTagCount, maximumOtherErrorMeters);

    EXPECT_LT(badTagErrorMeters, 0.02);
    EXPECT_GE(otherTagCount, 4);
    EXPECT_LT(maximumOtherErrorMeters, 0.02);
}

/**
 * LEARN-FULL with a reference tag whose layout height is 5 cm wrong: the reference holds only x, y and yaw, so the heights the cameras
 * observe win, and every learned height is right, the reference's too.
 */
TEST(EstimationScenarioTest, referenceTagWithAWrongHeightStillGivesTrueHeights) {
    const ScenarioConfig scenario = createLearningScenario(40);
    const int referenceTagID = findMostSeenTags(Simulation::run(scenario, Simulation::createLocalizerConfig(scenario))).front();
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    gtsam::Pose3 &configuredReference = config.tags.at(referenceTagID).fieldToTag;
    configuredReference = gtsam::Pose3(configuredReference.rotation(), configuredReference.translation() + gtsam::Point3(0, 0, 0.05));
    config.tagEstimation = TagEstimationConfig::createLearnFull();
    config.tagEstimation.gauge = TagGauge::REFERENCE_TAG;
    config.tagEstimation.referenceTagID = referenceTagID;

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *reference = findEstimate(result.finalEstimationReport, QuantityKind::TAG_POSE, referenceTagID);
    ASSERT_NE(nullptr, reference);
    const MapError error = compareLearnedMap(result.finalEstimationReport, scenario.trueLayout);
    const double referenceHeightErrorMeters = std::abs(toPose(reference->value).z() - scenario.trueLayout.tags.at(referenceTagID).fieldToTag.z());
    printMapError("reference with a wrong height", error);
    std::printf("[reference with a wrong height] reference tag %d height error %.4f m\n", referenceTagID, referenceHeightErrorMeters);

    EXPECT_LT(referenceHeightErrorMeters, 0.01);
    EXPECT_LT(error.rmsHeightErrorMeters, 0.01);
}

/**
 * Why AVERAGE is the default: a reference tag whose true position is 10 cm from the layout is held at the layout position, so the whole
 * learned map moves with it, about 10 cm away from the true field. (With AVERAGE, the same tag is simply learned, as the test above shows.)
 */
TEST(EstimationScenarioTest, misplacedReferenceTagMovesTheWholeMap) {
    ScenarioConfig scenario = createLearningScenario(40);
    const int referenceTagID = findMostSeenTags(Simulation::run(scenario, Simulation::createLocalizerConfig(scenario))).front();
    const FieldLayout officialLayout = scenario.trueLayout;
    gtsam::Pose3 &trueReference = scenario.trueLayout.tags.at(referenceTagID).fieldToTag;
    trueReference = gtsam::Pose3(trueReference.rotation(), trueReference.translation() + gtsam::Point3(0.1, 0, 0));
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = officialLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();
    config.tagEstimation.gauge = TagGauge::REFERENCE_TAG;
    config.tagEstimation.referenceTagID = referenceTagID;

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *reference = findEstimate(result.finalEstimationReport, QuantityKind::TAG_POSE, referenceTagID);
    ASSERT_NE(nullptr, reference);
    const double referenceHeldErrorMeters = (toPose(reference->value).translation() - officialLayout.tags.at(referenceTagID).fieldToTag.translation()).head<2>().norm();
    double shiftSumMeters = 0;
    int otherTagCount = 0;
    for (const QuantityEstimate &estimate : result.finalEstimationReport.quantities) {
        if (estimate.kind != QuantityKind::TAG_POSE || estimate.id == referenceTagID || !estimate.isTightened)
            continue;
        shiftSumMeters += toPose(estimate.value).x() - scenario.trueLayout.tags.at(estimate.id).fieldToTag.x();
        otherTagCount++;
    }
    const double meanOtherShiftMeters = otherTagCount == 0 ? 0 : shiftSumMeters / otherTagCount;
    std::printf("[misplaced reference] reference held within %.4f m of the layout; the other %d tags moved %.4f m in x on average\n",
                referenceHeldErrorMeters, otherTagCount, meanOtherShiftMeters);

    EXPECT_LT(referenceHeldErrorMeters, 0.003);
    EXPECT_GE(otherTagCount, 4);
    EXPECT_NEAR(-0.1, meanOtherShiftMeters, 0.02);
}

TEST(EstimationScenarioTest, mountErrorIsRecovered) {
    const ScenarioConfig scenario = createLearningScenario(30);
    const int cameraID = scenario.cameras.front().cameraID;
    const gtsam::Pose3 trueMount = scenario.cameras.front().robotToCamera;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.cameras.at(cameraID).robotToCamera = trueMount * gtsam::Pose3(gtsam::Rot3::Ypr(0, 1 * DEGREES, 0), gtsam::Point3(0.01, 0, 0));
    config.cameras.at(cameraID).mountMode = EstimationMode::ESTIMATED;

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *estimate = findEstimate(result.finalEstimationReport, QuantityKind::CAMERA_MOUNT, cameraID);
    ASSERT_NE(nullptr, estimate);
    const gtsam::Pose3 error = trueMount.between(toPose(estimate->value));
    std::printf("[mount] learned to %.4f m and %.3f deg\n", error.translation().norm(), gtsam::Rot3::Logmap(error.rotation()).norm() / DEGREES);

    EXPECT_TRUE(estimate->isTightened);
    EXPECT_LT(error.translation().norm(), 0.004);
    EXPECT_LT(gtsam::Rot3::Logmap(error.rotation()).norm(), 0.25 * DEGREES);
}

/**
 * The offline batch solve of a window shorter than the log keeps what the smoother marginalized out of it, as linear factors read at the
 * smoother's linearization point: so its mount agrees with the solve of the whole log, and it converges.
 */
TEST(EstimationScenarioTest, batchSolveOfAShortWindowAgreesWithTheWholeLog) {
    ScenarioConfig scenario = createLearningScenario(40);
    scenario.shouldRecordBatches = true;
    const int cameraID = scenario.cameras.front().cameraID;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.cameras.at(cameraID).robotToCamera = scenario.cameras.front().robotToCamera *
                                                gtsam::Pose3(gtsam::Rot3::Ypr(0, 1 * DEGREES, 0), gtsam::Point3(0.01, 0, 0));
    config.cameras.at(cameraID).mountMode = EstimationMode::ESTIMATED;
    const SimulationResult simulation = runChecked(scenario, config);

    std::map<double, std::pair<MapState, RefineSummary>> refinedByLag;
    for (const double lagSeconds : {5.0, 60.0}) {
        LocalizerConfig lagConfig = config;
        lagConfig.smootherLagSeconds = lagSeconds;
        Localizer localizer(lagConfig);
        for (const CycleBatch &batch : simulation.batches)
            localizer.process(batch);
        RefineSummary summary;
        const std::optional<MapState> map = localizer.refineMap(50, &summary);
        ASSERT_TRUE(map.has_value()) << "lag " << lagSeconds;
        ASSERT_FALSE(localizer.isFaulted()) << localizer.getFaultMessage();
        refinedByLag[lagSeconds] = {map.value(), summary};
    }
    const gtsam::Pose3 shortMount = refinedByLag.at(5.0).first.cameras.at(cameraID).robotToCamera;
    const gtsam::Pose3 wholeMount = refinedByLag.at(60.0).first.cameras.at(cameraID).robotToCamera;
    const gtsam::Pose3 difference = wholeMount.between(shortMount);
    std::printf("[refine] a 5 s window against the whole log: %.3f mm, %.4f deg; %d and %d iterations\n",
                difference.translation().norm() * 1000, gtsam::Rot3::Logmap(difference.rotation()).norm() / DEGREES,
                refinedByLag.at(5.0).second.iterations, refinedByLag.at(60.0).second.iterations);

    EXPECT_TRUE(refinedByLag.at(5.0).second.isConverged);
    EXPECT_TRUE(refinedByLag.at(60.0).second.isConverged);
    EXPECT_LT(difference.translation().norm(), 0.001);
    EXPECT_LT(gtsam::Rot3::Logmap(difference.rotation()).norm(), 0.05 * DEGREES);
}

TEST(EstimationScenarioTest, intrinsicsErrorIsRecovered) {
    const ScenarioConfig scenario = createLearningScenario(30);
    const int cameraID = scenario.cameras.front().cameraID;
    const double trueFocalLength = scenario.cameras.front().intrinsics[0];
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.cameras.at(cameraID).intrinsics[0] *= 1.01;
    config.cameras.at(cameraID).intrinsics[1] *= 1.01;
    config.cameras.at(cameraID).intrinsicsPriorStandardDeviations[0] = 20;
    config.cameras.at(cameraID).intrinsicsPriorStandardDeviations[1] = 20;
    config.cameras.at(cameraID).intrinsicsMode = EstimationMode::ESTIMATED;

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *estimate = findEstimate(result.finalEstimationReport, QuantityKind::CAMERA_INTRINSICS, cameraID);
    ASSERT_NE(nullptr, estimate);
    const double focalLengthError = estimate->value[0] / trueFocalLength - 1;
    std::printf("[intrinsics] focal length learned to %.4f%% (started 1%% off)\n", focalLengthError * 100);

    EXPECT_TRUE(estimate->isTightened);
    EXPECT_LT(std::abs(focalLengthError), 0.003);
}

TEST(EstimationScenarioTest, timeOffsetIsRecovered) {
    ScenarioConfig scenario = createLearningScenario(30);
    scenario.cameras.front().clockOffsetSeconds = 0.015;
    const int cameraID = scenario.cameras.front().cameraID;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.cameras.at(cameraID).timeOffsetMode = EstimationMode::ESTIMATED;
    config.cameras.at(cameraID).timeOffsetPriorStandardDeviationSeconds = 0.03;

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *estimate = findEstimate(result.finalEstimationReport, QuantityKind::CAMERA_TIME_OFFSET, cameraID);
    ASSERT_NE(nullptr, estimate);
    std::printf("[time offset] learned %.4f s (true 0.015 s)\n", estimate->value[0]);

    EXPECT_TRUE(estimate->isTightened);
    EXPECT_NEAR(0.015, estimate->value[0], 0.003);
}

TEST(EstimationScenarioTest, odometryScaleIsRecovered) {
    ScenarioConfig scenario = createLearningScenario(30);
    scenario.odometryScaleError = 0.03;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.odometryScaleMode = EstimationMode::ESTIMATED;
    config.odometryScalePriorStandardDeviation = 0.05;

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *estimate = findEstimate(result.finalEstimationReport, QuantityKind::ODOMETRY_SCALE, 0);
    ASSERT_NE(nullptr, estimate);
    std::printf("[odometry scale] learned %.5f (true %.5f)\n", estimate->value[0], 1 / 1.03);

    EXPECT_TRUE(estimate->isTightened);
    EXPECT_NEAR(1 / 1.03, estimate->value[0], 0.005);
}

/**
 * The main combination for a camera: its mount and its time offset at once, both wrong.
 */
TEST(EstimationScenarioTest, mountAndTimeOffsetAreRecoveredTogether) {
    ScenarioConfig scenario = createLearningScenario(40);
    scenario.cameras.front().clockOffsetSeconds = 0.015;
    const int cameraID = scenario.cameras.front().cameraID;
    const gtsam::Pose3 trueMount = scenario.cameras.front().robotToCamera;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    CameraConfig &camera = config.cameras.at(cameraID);
    camera.robotToCamera = trueMount * gtsam::Pose3(gtsam::Rot3::Ypr(1 * DEGREES, 0, 0), gtsam::Point3(0, 0.01, 0));
    camera.mountMode = EstimationMode::ESTIMATED;
    camera.timeOffsetMode = EstimationMode::ESTIMATED;
    camera.timeOffsetPriorStandardDeviationSeconds = 0.03;

    const SimulationResult result = runChecked(scenario, config);
    const QuantityEstimate *mount = findEstimate(result.finalEstimationReport, QuantityKind::CAMERA_MOUNT, cameraID);
    const QuantityEstimate *timeOffset = findEstimate(result.finalEstimationReport, QuantityKind::CAMERA_TIME_OFFSET, cameraID);
    ASSERT_NE(nullptr, mount);
    ASSERT_NE(nullptr, timeOffset);
    const gtsam::Pose3 mountError = trueMount.between(toPose(mount->value));
    std::printf("[mount and time offset] mount %.4f m and %.3f deg, offset %.4f s\n", mountError.translation().norm(),
                gtsam::Rot3::Logmap(mountError.rotation()).norm() / DEGREES, timeOffset->value[0]);

    EXPECT_LT(mountError.translation().norm(), 0.004);
    EXPECT_LT(gtsam::Rot3::Logmap(mountError.rotation()).norm(), 0.25 * DEGREES);
    EXPECT_NEAR(0.015, timeOffset->value[0], 0.003);
}

/**
 * A reset and a requested reinit in the middle of LEARN-FULL rebuild the graph. What was learned must carry over: the tags keep their
 * geometry, and their standard deviations do not jump back toward the prior. (The whole map may shift a little: a reset is a pose in the
 * field, and with the AVERAGE gauge the map's own position is only known to about the reset's uncertainty. So the tags are compared after
 * removing the whole map's x, y and yaw.)
 */
TEST(EstimationScenarioTest, learnedMapSurvivesAResetAndAReinit) {
    ScenarioConfig scenario = createLearningScenario(40);
    scenario.trueLayout = perturbLayout(scenario.trueLayout, 0.08, 3 * DEGREES, 11);
    ScenarioConfig::Reset secondReset;
    secondReset.timeSeconds = 20.0;
    scenario.resets.push_back(secondReset);
    scenario.reinitRequestTimesSeconds = {30.0};
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = Simulation::createDefaultScenario().trueLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    const SimulationResult result = runChecked(scenario, config);
    const auto findReportAfter = [&result](double timeSeconds) -> const EstimationReport * {
        for (const CycleResult &cycleResult : result.cycleResults)
            if (cycleResult.estimationReport.has_value() && cycleResult.estimationReport->timeSeconds > timeSeconds)
                return &cycleResult.estimationReport.value();
        return nullptr;
    };

    ASSERT_GE(result.reinitEvents.size(), 1u);
    for (const double eventTimeSeconds : {20.0, 30.0}) {
        const EstimationReport *before = findReportAfter(eventTimeSeconds - 1.5);
        const EstimationReport *after = findReportAfter(eventTimeSeconds + 0.05);
        ASSERT_NE(nullptr, before);
        ASSERT_NE(nullptr, after);
        ASSERT_LT(before->timeSeconds, eventTimeSeconds);
        double maximumStandardDeviationRatio = 0;
        std::vector<std::pair<gtsam::Pose3, gtsam::Pose3>> afterAndBefore;
        for (const QuantityEstimate &estimateBefore : before->quantities) {
            if (!estimateBefore.isTightened)
                continue;
            const QuantityEstimate *estimateAfter = findEstimate(*after, estimateBefore.kind, estimateBefore.id);
            ASSERT_NE(nullptr, estimateAfter);
            afterAndBefore.emplace_back(toPose(estimateAfter->value), toPose(estimateBefore.value));
            for (size_t i = 0; i < estimateBefore.standardDeviations.size(); i++)
                maximumStandardDeviationRatio = std::max(maximumStandardDeviationRatio,
                                                         estimateAfter->standardDeviations[i] / estimateBefore.standardDeviations[i]);
        }
        const MapError change = compareTagPoses(afterAndBefore);
        std::printf("[carry-over at %.0f s] %d tags kept their geometry to %.4f m (max), standard deviations grew by at most %.3fx\n",
                    eventTimeSeconds, change.tagCount, change.maximumPositionErrorMeters, maximumStandardDeviationRatio);

        EXPECT_GE(change.tagCount, 10) << eventTimeSeconds;
        EXPECT_LT(change.maximumPositionErrorMeters, 0.01) << eventTimeSeconds;
        EXPECT_LT(maximumStandardDeviationRatio, 1.2) << eventTimeSeconds;
    }
}

/**
 * The practice-to-match flow: learn a field whose tags are all moved, save the map to text and read it back, then play with it FIXED
 * (MATCH). The robot must be as accurate as with the true layout, and far more than with the official layout.
 */
TEST(EstimationScenarioTest, learnedMapLoadedAsFixedGivesAccurateMatches) {
    ScenarioConfig scenario = createLearningScenario(40);
    const FieldLayout officialLayout = scenario.trueLayout;
    scenario.trueLayout = perturbLayout(officialLayout, 0.08, 3 * DEGREES, 13);
    LocalizerConfig matchConfig = Simulation::createLocalizerConfig(scenario);
    matchConfig.tags = officialLayout.tags;
    LocalizerConfig learningConfig = matchConfig;
    learningConfig.tagEstimation = TagEstimationConfig::createLearnFull();

    const SimulationResult learningResult = runChecked(scenario, learningConfig);
    std::string errorMessage;
    const std::optional<MapState> savedMap = MapFile::parse(MapFile::serialize(learningResult.finalMap), errorMessage);
    ASSERT_TRUE(savedMap.has_value()) << errorMessage;
    ScenarioConfig matchScenario = scenario;
    matchScenario.seed = 99;
    LocalizerConfig trueLayoutConfig = matchConfig;
    trueLayoutConfig.tags = scenario.trueLayout.tags;
    const SimulationResult withMap = Simulation::run(matchScenario, matchConfig, savedMap);
    const SimulationResult withOfficialLayout = Simulation::run(matchScenario, matchConfig);
    const SimulationResult withTrueLayout = Simulation::run(matchScenario, trueLayoutConfig);
    std::printf("[match with a learned map] robot RMS %.4f m with the map, %.4f m with the true layout, %.4f m with the official layout\n",
                withMap.calculateRmsPositionErrorMeters(5), withTrueLayout.calculateRmsPositionErrorMeters(5),
                withOfficialLayout.calculateRmsPositionErrorMeters(5));

    EXPECT_TRUE(withMap.finalEstimationReport.quantities.empty());
    // Over these 40 + 40 seconds, differences in the last bits change which frames the gate accepts, so the numbers differ by platform:
    // the map was 3.5 mm behind the true layout on Windows and 5.4 mm on Linux ARM64 (and the official layout 104 against 72 mm).
    EXPECT_LT(withMap.calculateRmsPositionErrorMeters(5), withTrueLayout.calculateRmsPositionErrorMeters(5) + 0.008);
    EXPECT_GT(withOfficialLayout.calculateRmsPositionErrorMeters(5), 3 * withMap.calculateRmsPositionErrorMeters(5));
}

/**
 * A saved map loaded into LEARN again goes on from where it stopped: its tags start already tightened, at the learned values.
 */
TEST(EstimationScenarioTest, mapLoadedIntoLearningContinuesFromIt) {
    ScenarioConfig scenario = createLearningScenario(20);
    scenario.trueLayout = perturbLayout(scenario.trueLayout, 0.08, 3 * DEGREES, 17);
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = Simulation::createDefaultScenario().trueLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    const SimulationResult firstSession = runChecked(scenario, config);
    ScenarioConfig secondScenario = scenario;
    secondScenario.durationSeconds = 2;
    const SimulationResult secondSession = Simulation::run(secondScenario, config, firstSession.finalMap);
    const EstimationReport *firstReport = nullptr;
    for (const CycleResult &cycleResult : secondSession.cycleResults)
        if (firstReport == nullptr && cycleResult.estimationReport.has_value())
            firstReport = &cycleResult.estimationReport.value();
    ASSERT_NE(nullptr, firstReport);

    int tightenedCount = 0;
    double maximumDifferenceMeters = 0;
    for (const QuantityEstimate &estimate : firstReport->quantities) {
        if (!estimate.isTightened)
            continue;
        tightenedCount++;
        maximumDifferenceMeters = std::max(maximumDifferenceMeters, (toPose(estimate.startValue).translation() -
                                                                     firstSession.finalMap.tags.at(estimate.id).fieldToTag.translation()).norm());
    }
    std::printf("[map into learning] %d tags tightened from the start, start values off the saved map by at most %.6f m\n", tightenedCount,
                maximumDifferenceMeters);

    EXPECT_GE(tightenedCount, 20);
    EXPECT_LT(maximumDifferenceMeters, 1e-9);
}

/**
 * Freezing the map mid-run, as a driver would before a match: the learned values become constants, learning stops, and the pose does not
 * jump.
 */
TEST(EstimationScenarioTest, freezingKeepsTheLearnedMapAndThePose) {
    ScenarioConfig scenario = createLearningScenario(30);
    scenario.trueLayout = perturbLayout(scenario.trueLayout, 0.08, 3 * DEGREES, 19);
    scenario.freezeMapTimesSeconds = {20.0};
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = Simulation::createDefaultScenario().trueLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    const SimulationResult result = runChecked(scenario, config);
    const EstimationReport *lastLearningReport = nullptr;
    int reportsAfterFreeze = 0;
    for (const CycleResult &cycleResult : result.cycleResults) {
        if (!cycleResult.estimationReport.has_value())
            continue;
        if (cycleResult.estimationReport->timeSeconds < 20.0)
            lastLearningReport = &cycleResult.estimationReport.value();
        else
            reportsAfterFreeze++;
    }
    ASSERT_NE(nullptr, lastLearningReport);
    double maximumDifferenceMeters = 0;
    for (const QuantityEstimate &estimate : lastLearningReport->quantities)
        maximumDifferenceMeters = std::max(maximumDifferenceMeters, (toPose(estimate.value).translation() -
                                                                     result.finalMap.tags.at(estimate.id).fieldToTag.translation()).norm());
    int cyclesWithoutPose = 0;
    for (const CycleRecord &record : result.records)
        if (record.timeSeconds > 19.0 && !record.hasPose)
            cyclesWithoutPose++;
    std::printf("[freeze] frozen tags within %.4f m of the last learned values; robot max error after the freeze %.4f m\n",
                maximumDifferenceMeters, result.calculateMaximumPositionErrorMeters(20.0));

    EXPECT_EQ(0, reportsAfterFreeze);
    EXPECT_EQ(0, cyclesWithoutPose);
    // After a freeze, the map to save is the one that was frozen, with what was learned.
    EXPECT_FALSE(result.finalMap.estimatedQuantities.empty());
    EXPECT_LT(maximumDifferenceMeters, 0.003);
    EXPECT_LT(result.calculateMaximumPositionErrorMeters(20.0), 0.03);
}

/**
 * The report tells which quantities the data pinned down: tags the robot saw often tighten, and tags it never saw keep their prior.
 */
TEST(EstimationScenarioTest, reportFlagsTagsTheDataDidNotTighten) {
    // The robot stays near one end of the field, so the far end's tags are out of the cameras' range.
    ScenarioConfig scenario = createLearningScenario(20);
    scenario.trajectory.centerXMeters = 3.0;
    scenario.trajectory.amplitudeXMeters = 1.5;
    scenario.trajectory.amplitudeYMeters = 1.5;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tagEstimation = TagEstimationConfig::createLearn();

    const SimulationResult result = runChecked(scenario, config);
    int tightenedCount = 0, unseenCount = 0, unseenTightenedCount = 0;
    for (const QuantityEstimate &estimate : result.finalEstimationReport.quantities) {
        if (estimate.kind != QuantityKind::TAG_POSE)
            continue;
        const bool wasSeen = result.finalEstimationReport.tagStatistics.count(estimate.id) > 0;
        tightenedCount += estimate.isTightened ? 1 : 0;
        unseenCount += wasSeen ? 0 : 1;
        unseenTightenedCount += !wasSeen && estimate.isTightened ? 1 : 0;
    }
    std::printf("[observability] %d tightened, %d never seen\n", tightenedCount, unseenCount);

    EXPECT_GE(tightenedCount, 4);
    EXPECT_GE(unseenCount, 1);
    EXPECT_EQ(0, unseenTightenedCount);
}

TEST(EstimationScenarioTest, sameInputsGiveIdenticalEstimates) {
    ScenarioConfig scenario = createLearningScenario(15);
    scenario.trueLayout = perturbLayout(scenario.trueLayout, 0.05, 2 * DEGREES, 3);
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = Simulation::createDefaultScenario().trueLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();
    config.cameras.begin()->second.timeOffsetMode = EstimationMode::ESTIMATED;

    const SimulationResult first = runChecked(scenario, config);
    const SimulationResult second = runChecked(scenario, config);
    // Exact, in hexadecimal, to compare between separate runs of the test program too.
    std::printf("[determinism] final pose x %a, y %a; first estimate %a\n", first.records.back().estimatedPose.x(),
                first.records.back().estimatedPose.y(), first.finalEstimationReport.quantities.front().value.front());

    ASSERT_EQ(first.finalEstimationReport.quantities.size(), second.finalEstimationReport.quantities.size());
    for (size_t i = 0; i < first.finalEstimationReport.quantities.size(); i++)
        EXPECT_EQ(first.finalEstimationReport.quantities[i].value, second.finalEstimationReport.quantities[i].value);
    EXPECT_EQ(first.records.back().estimatedPose.translation(), second.records.back().estimatedPose.translation());
}

/**
 * Ten minutes of LEARN-FULL, on request (--gtest_also_run_disabled_tests --gtest_filter=*LongLearningSoak*), for the memory check.
 */
TEST(EstimationScenarioTest, DISABLED_LongLearningSoakTenMinutes) {
    ScenarioConfig scenario = createLearningScenario(600);
    scenario.odometryScaleError = 0.02;
    scenario.trueLayout = perturbLayout(scenario.trueLayout, 0.05, 2 * DEGREES, 23);
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = Simulation::createDefaultScenario().trueLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    const SimulationResult result = runChecked(scenario, config);

    EXPECT_LT(result.calculateRmsPositionErrorMeters(30), 0.03);
    EXPECT_LT(result.cycleResults.back().variableCount, 250u);
}

/**
 * Two minutes of LEARN-FULL: the tags stay in the graph for good, but the graph must not grow, and learning must not cost accuracy.
 */
TEST(EstimationScenarioTest, learningGraphStaysBounded) {
    ScenarioConfig scenario = createLearningScenario(120);
    scenario.trueLayout = perturbLayout(scenario.trueLayout, 0.05, 2 * DEGREES, 5);
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tags = Simulation::createDefaultScenario().trueLayout.tags;
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    const SimulationResult result = runChecked(scenario, config);
    uint64_t maximumVariablesEarly = 0, maximumVariablesLate = 0, maximumFactorsEarly = 0, maximumFactorsLate = 0;
    for (const CycleResult &cycleResult : result.cycleResults) {
        if (cycleResult.poseTimeSeconds > 10 && cycleResult.poseTimeSeconds < 40) {
            maximumVariablesEarly = std::max(maximumVariablesEarly, cycleResult.variableCount);
            maximumFactorsEarly = std::max(maximumFactorsEarly, cycleResult.factorCount);
        }
        if (cycleResult.poseTimeSeconds > 90) {
            maximumVariablesLate = std::max(maximumVariablesLate, cycleResult.variableCount);
            maximumFactorsLate = std::max(maximumFactorsLate, cycleResult.factorCount);
        }
    }
    std::printf("[learning soak] variables early %llu late %llu, factors early %llu late %llu, robot RMS %.4f m\n",
                static_cast<unsigned long long>(maximumVariablesEarly), static_cast<unsigned long long>(maximumVariablesLate),
                static_cast<unsigned long long>(maximumFactorsEarly), static_cast<unsigned long long>(maximumFactorsLate),
                result.calculateRmsPositionErrorMeters(30));

    EXPECT_LE(maximumVariablesLate, maximumVariablesEarly + 1);
    EXPECT_LE(maximumFactorsLate, maximumFactorsEarly * 1.3);
    EXPECT_LT(result.calculateRmsPositionErrorMeters(30), 0.03);
}
