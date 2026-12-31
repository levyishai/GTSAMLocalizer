#include "TagsCalibration.h"
#include "ToolScenarios.h"

#include "gtsamlocalizer/MapFile.h"

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <sstream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    struct FieldCalibration {
        simulator::ScenarioConfig scenario;
        TagsCalibrationResult result;
    };

    /**
     * Drives a minute and a half on a field whose tags are a few centimeters and degrees off the official layout, with calibrated cameras,
     * and learns the tags.
     */
    FieldCalibration learnField(const TagsOptions &options) {
        FieldCalibration calibration;
        calibration.scenario = createFieldScenario(90);
        const LocalizerConfig robotConfig = simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario());
        // A reference tag is one whose pose was measured: the layout has it where it really is.
        if (options.gauge == TagGauge::REFERENCE_TAG)
            calibration.scenario.trueLayout.tags.at(options.referenceTagID.value()) = robotConfig.tags.at(options.referenceTagID.value());
        const LogSegment segment = createSegment(simulator::Simulation::run(calibration.scenario, robotConfig), robotConfig, "field");
        std::ostringstream log;
        std::string errorMessage;
        const std::optional<TagsCalibrationResult> result = calibrateTags({segment}, {robotConfig}, options, CalibrationSettings(), log,
                                                                          errorMessage);
        EXPECT_TRUE(result.has_value()) << errorMessage << "\n" << log.str();
        if (result.has_value())
            calibration.result = result.value();
        return calibration;
    }

    /**
     * @return the RMS distance of the tightened tags from the real ones, after moving the learned map by the planar transform that fits it
     * to the real field best, since the average gauge pins the map to the layout's average, not to the real field
     */
    double calculateAlignedRmsMeters(const FieldCalibration &calibration, bool shouldAlign) {
        std::vector<int> tagIDs;
        for (const auto &[tagID, tag] : calibration.result.tags)
            if (tag.isTightened)
                tagIDs.push_back(tagID);
        double meanX = 0, meanY = 0, trueMeanX = 0, trueMeanY = 0;
        for (const int tagID : tagIDs) {
            meanX += calibration.result.tags.at(tagID).value.x() / tagIDs.size();
            meanY += calibration.result.tags.at(tagID).value.y() / tagIDs.size();
            trueMeanX += calibration.scenario.trueLayout.tags.at(tagID).fieldToTag.x() / tagIDs.size();
            trueMeanY += calibration.scenario.trueLayout.tags.at(tagID).fieldToTag.y() / tagIDs.size();
        }
        double crossSum = 0, dotSum = 0;
        for (const int tagID : tagIDs) {
            const double x = calibration.result.tags.at(tagID).value.x() - meanX, y = calibration.result.tags.at(tagID).value.y() - meanY;
            const double trueX = calibration.scenario.trueLayout.tags.at(tagID).fieldToTag.x() - trueMeanX;
            const double trueY = calibration.scenario.trueLayout.tags.at(tagID).fieldToTag.y() - trueMeanY;
            crossSum += x * trueY - y * trueX;
            dotSum += x * trueX + y * trueY;
        }
        const double yaw = shouldAlign ? std::atan2(crossSum, dotSum) : 0;
        double squaredErrorSum = 0;
        for (const int tagID : tagIDs) {
            gtsam::Point3 learned = calibration.result.tags.at(tagID).value.translation();
            if (shouldAlign) {
                const double x = learned.x() - meanX, y = learned.y() - meanY;
                learned = gtsam::Point3(std::cos(yaw) * x - std::sin(yaw) * y + trueMeanX, std::sin(yaw) * x + std::cos(yaw) * y + trueMeanY,
                                        learned.z());
            }
            squaredErrorSum += (learned - calibration.scenario.trueLayout.tags.at(tagID).fieldToTag.translation()).squaredNorm();
        }
        return std::sqrt(squaredErrorSum / tagIDs.size());
    }

    double calculateLayoutRmsMeters(const FieldCalibration &calibration) {
        double squaredErrorSum = 0;
        int count = 0;
        for (const auto &[tagID, tag] : calibration.result.tags) {
            if (!tag.isTightened)
                continue;
            squaredErrorSum += (tag.start.translation() - calibration.scenario.trueLayout.tags.at(tagID).fieldToTag.translation()).squaredNorm();
            count++;
        }
        return std::sqrt(squaredErrorSum / count);
    }
}

/**
 * The map of one log holds the solve's joint covariance: the tags' errors go together, since what the gauge leaves uncertain moves them all,
 * so the distance between two tags is known better than their own standard deviations say. Each tag's own part is unchanged. Estimates of
 * several segments are combined tag by tag, which leaves nothing between two tags.
 */
TEST(TagsCalibrationTest, theMapOfOneSegmentHoldsTheJointCovariance) {
    const LocalizerConfig config = simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario());
    // The solve's map: a mount, which the learned map leaves out, between two tags that are in the opposite order to the layout's.
    MapState baseMap;
    baseMap.tags = config.tags;
    baseMap.cameras[0].robotToCamera = config.cameras.at(0).robotToCamera;
    baseMap.cameras[0].intrinsics = config.cameras.at(0).intrinsics;
    baseMap.estimatedQuantities = {{QuantityKind::TAG_POSE, 7}, {QuantityKind::CAMERA_MOUNT, 0}, {QuantityKind::TAG_POSE, 3}};
    // One standard deviation all eighteen values share, and a smaller one of their own.
    baseMap.covariance = gtsam::Matrix::Constant(18, 18, 1e-4) + gtsam::Matrix(gtsam::Vector::LinSpaced(18, 1e-5, 2e-5).asDiagonal());
    baseMap.priorStandardDeviations = gtsam::Vector::Constant(18, 0.1);
    std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> estimates;
    for (const auto &quantity : collectQuantityEstimates(baseMap, config))
        if (quantity.kind == QuantityKind::TAG_POSE)
            estimates[quantity.id].emplace_back(quantity.pose, quantity.estimate);
    TagsCalibrationResult result;
    result.usedSegments = {"field"};

    fillTagsResult(config, estimates, {}, baseMap, TagsOptions(), std::nullopt, result);

    const std::vector<std::pair<QuantityKind, int>> tagsInOrder = {{QuantityKind::TAG_POSE, 3}, {QuantityKind::TAG_POSE, 7}};
    ASSERT_EQ(tagsInOrder, result.map.estimatedQuantities);
    EXPECT_EQ("", result.map.findError());
    EXPECT_TRUE((result.map.covariance.block<6, 6>(0, 0) == baseMap.covariance.block<6, 6>(12, 12)));
    EXPECT_TRUE((result.map.covariance.block<6, 6>(6, 6) == baseMap.covariance.block<6, 6>(0, 0)));
    EXPECT_TRUE((result.map.covariance.block<6, 6>(0, 6) == baseMap.covariance.block<6, 6>(12, 0)));

    result.usedSegments = {"first", "second"};
    for (auto &[tagID, tagEstimates] : estimates)
        tagEstimates.push_back(tagEstimates.front());
    fillTagsResult(config, estimates, {}, baseMap, TagsOptions(), std::nullopt, result);
    EXPECT_EQ("", result.map.findError());
    EXPECT_EQ(0, result.map.covariance.block(0, 6, 6, 6).cwiseAbs().maxCoeff());
}

/**
 * A tag the logs hardly saw goes back to its layout pose, in the result and in the map, which no longer has it as estimated. One that is
 * well placed keeps its estimate, and so does one that is clearly away from the layout.
 */
TEST(TagsCalibrationTest, aHardlySeenTagKeepsItsLayoutPose) {
    const LocalizerConfig config = simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario());
    constexpr int GOOD_TAG = 3, HARDLY_SEEN_TAG = 7, MOVED_TAG = 9, FAR_TAG = 32;
    // Every tag shares 25 mm and 0.18 degrees through the gauge, and the angle is another 35 mm at the far tag, 11 m away.
    const std::map<int, std::pair<double, double>> errorsAndStandardDeviations = {{GOOD_TAG, {0.004, 0.026}}, {HARDLY_SEEN_TAG, {0.078, 0.065}},
                                                                                  {MOVED_TAG, {0.3, 0.06}}, {FAR_TAG, {0.02, 0.044}}};
    MapState baseMap;
    baseMap.tags = config.tags;
    baseMap.covariance = gtsam::Matrix::Zero(24, 24);
    baseMap.priorStandardDeviations = gtsam::Vector::Constant(24, 0.1);
    for (const auto &[tagID, values] : errorsAndStandardDeviations) {
        const Eigen::Index offset = static_cast<Eigen::Index>(baseMap.estimatedQuantities.size()) * 6;
        baseMap.covariance.block<3, 3>(offset, offset).diagonal().setConstant(1e-5);
        baseMap.covariance.block<3, 3>(offset + 3, offset + 3).diagonal().setConstant(values.second * values.second);
        baseMap.estimatedQuantities.emplace_back(QuantityKind::TAG_POSE, tagID);
        baseMap.tags.at(tagID).fieldToTag = config.tags.at(tagID).fieldToTag * gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(values.first, 0, 0));
    }
    std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> estimates;
    for (const auto &quantity : collectQuantityEstimates(baseMap, config))
        estimates[quantity.id].emplace_back(quantity.pose, quantity.estimate);
    TagsCalibrationResult result;
    result.usedSegments = {"field"};
    fillTagsResult(config, estimates, {}, baseMap, TagsOptions(), std::nullopt, result);

    keepUncertainTagsAtLayout(result);

    EXPECT_TRUE(result.tags.at(HARDLY_SEEN_TAG).isKeptAtLayout);
    EXPECT_TRUE(result.tags.at(HARDLY_SEEN_TAG).value.equals(config.tags.at(HARDLY_SEEN_TAG).fieldToTag));
    EXPECT_TRUE(result.map.tags.at(HARDLY_SEEN_TAG).fieldToTag.equals(config.tags.at(HARDLY_SEEN_TAG).fieldToTag));
    EXPECT_NEAR(0.078, result.tags.at(HARDLY_SEEN_TAG).deviationMeters, 1e-9) << "the report still says where the logs put it";
    for (const int tagID : {GOOD_TAG, MOVED_TAG, FAR_TAG}) {
        EXPECT_FALSE(result.tags.at(tagID).isKeptAtLayout) << tagID;
        EXPECT_TRUE(result.map.tags.at(tagID).fieldToTag.equals(baseMap.tags.at(tagID).fieldToTag, 1e-9)) << tagID;
    }
    const std::vector<std::pair<QuantityKind, int>> estimated = {{QuantityKind::TAG_POSE, GOOD_TAG}, {QuantityKind::TAG_POSE, MOVED_TAG},
                                                                {QuantityKind::TAG_POSE, FAR_TAG}};
    EXPECT_EQ(estimated, result.map.estimatedQuantities);
    EXPECT_EQ("", result.map.findError());
}

/**
 * With the average gauge, the learned field matches the real one to 5 mm RMS once the whole map is moved onto it (the gauge pins the map
 * to the layout's average, which is off by the average of the tags' errors).
 */
TEST(TagsCalibrationTest, theFieldIsLearnedWithTheAverageGauge) {
    const FieldCalibration calibration = learnField(TagsOptions());
    std::cout << formatTagsReport(calibration.result);
    const double layoutRmsMeters = calculateLayoutRmsMeters(calibration);
    const double learnedRmsMeters = calculateAlignedRmsMeters(calibration, true);
    std::printf("[tags] average gauge: layout %.1f mm RMS off, learned %.1f mm RMS off (aligned)\n", layoutRmsMeters * 1000, learnedRmsMeters * 1000);

    ASSERT_GT(layoutRmsMeters, 3 * 0.005) << "premise: the layout is off";
    EXPECT_LT(learnedRmsMeters, 0.005);
    int tightenedCount = 0;
    for (const auto &[tagID, tag] : calibration.result.tags)
        tightenedCount += tag.isTightened ? 1 : 0;
    EXPECT_GE(tightenedCount, 10);
    std::string errorMessage;
    const std::optional<MapState> map = MapFile::parse(MapFile::serialize(calibration.result.map), errorMessage);
    ASSERT_TRUE(map.has_value()) << errorMessage;
    EXPECT_GT(map->covariance.topRightCorner(6, map->covariance.cols() - 6).cwiseAbs().maxCoeff(), 0) << "how the tags' errors go together";
    EXPECT_FALSE(MapFile::exportLayoutJson(calibration.result.map, 16.541, 8.069).empty());
    // One log: checked on its two halves, each learned alone and held out in turn.
    ASSERT_TRUE(calibration.result.validation.has_value());
    EXPECT_TRUE(calibration.result.validation->isConfirmed) << calibration.result.validation->confirmation;
    EXPECT_LT(calibration.result.validation->heldOutRmsPixels, calibration.result.validation->startHeldOutRmsPixels);
}

/**
 * With a reference tag whose layout pose is the real one, the learned field matches the real one to 5 mm RMS as it is, with no moving.
 */
TEST(TagsCalibrationTest, theFieldIsLearnedWithAReferenceTag) {
    TagsOptions options;
    options.gauge = TagGauge::REFERENCE_TAG;
    options.referenceTagID = 19;
    options.referenceTagHold = ReferenceTagHold::FULL_POSE;
    const FieldCalibration calibration = learnField(options);
    const double layoutRmsMeters = calculateLayoutRmsMeters(calibration);
    const double learnedRmsMeters = calculateAlignedRmsMeters(calibration, false);
    std::printf("[tags] reference tag: layout %.1f mm RMS off, learned %.1f mm RMS off (as it is)\n", layoutRmsMeters * 1000,
                learnedRmsMeters * 1000);

    ASSERT_GT(layoutRmsMeters, 3 * 0.005) << "premise: the layout is off";
    EXPECT_LT(learnedRmsMeters, 0.005);
}
