/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
    EXPECT_TRUE(MapFile::parse(MapFile::serialize(calibration.result.map), errorMessage).has_value()) << errorMessage;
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
