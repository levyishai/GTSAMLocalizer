#include "ConfigOverrides.h"

#include <gtest/gtest.h>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    LocalizerConfig createConfig() {
        LocalizerConfig config;
        config.cameras[0] = CameraConfig();
        config.cameras[3] = CameraConfig();
        return config;
    }
}

TEST(ConfigOverridesTest, fieldsAreSetByTheJavaConfigsNames) {
    LocalizerConfig config = createConfig();
    const nlohmann::json overrides = nlohmann::json::parse(R"({
        "odometryScalePriorStandardDeviation": 0.02,
        "smootherLagSeconds": 12,
        "relinearizeSkip": 3,
        "tagEstimation": {"gauge": "REFERENCE_TAG", "referenceTagID": 31, "referenceTagHold": "PLANAR_POSE",
                          "priorPositionStandardDeviationMeters": 0.05},
        "cameras": {
            "all": {"mountPriorStandardDeviations": {"x": 0.03, "yaw": 0.07}, "timeOffsetPriorStandardDeviationSeconds": 0.01},
            "3": {"timeOffsetPriorStandardDeviationSeconds": 0.02, "pixelStandardDeviation": 0.5,
                  "intrinsicsPriorStandardDeviations": [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]}
        }
    })");
    std::string errorMessage;

    ASSERT_TRUE(applyConfigOverrides(overrides, config, errorMessage)) << errorMessage;

    EXPECT_DOUBLE_EQ(0.02, config.odometryScalePriorStandardDeviation);
    EXPECT_DOUBLE_EQ(12, config.smootherLagSeconds);
    EXPECT_EQ(3, config.relinearizeSkip);
    EXPECT_EQ(TagGauge::REFERENCE_TAG, config.tagEstimation.gauge);
    EXPECT_EQ(31, config.tagEstimation.referenceTagID);
    EXPECT_EQ(ReferenceTagHold::PLANAR_POSE, config.tagEstimation.referenceTagHold);
    EXPECT_DOUBLE_EQ(0.05, config.tagEstimation.priorPositionStandardDeviationMeters);
    for (const int cameraID : {0, 3}) {
        EXPECT_DOUBLE_EQ(0.03, config.cameras.at(cameraID).mountPriorStandardDeviations.x);
        EXPECT_DOUBLE_EQ(0.07, config.cameras.at(cameraID).mountPriorStandardDeviations.yaw);
        EXPECT_DOUBLE_EQ(CameraConfig().mountPriorStandardDeviations.y, config.cameras.at(cameraID).mountPriorStandardDeviations.y);
    }
    EXPECT_DOUBLE_EQ(0.01, config.cameras.at(0).timeOffsetPriorStandardDeviationSeconds);
    EXPECT_DOUBLE_EQ(0.02, config.cameras.at(3).timeOffsetPriorStandardDeviationSeconds) << "a named camera comes after all";
    EXPECT_DOUBLE_EQ(0.5, config.cameras.at(3).pixelStandardDeviation);
    EXPECT_DOUBLE_EQ(12, config.cameras.at(3).intrinsicsPriorStandardDeviations(11));
    EXPECT_DOUBLE_EQ(CameraConfig().pixelStandardDeviation, config.cameras.at(0).pixelStandardDeviation);
}

/**
 * A mistake anywhere names the field and changes nothing, so a typo cannot pass as a prior that was set.
 */
TEST(ConfigOverridesTest, mistakesAreRefusedAndChangeNothing) {
    const std::vector<std::pair<std::string, std::string>> cases = {
            {R"({"smootherLagSecond": 3})", "smootherLagSecond"},
            {R"({"smootherLagSeconds": "3"})", "smootherLagSeconds must be a number"},
            {R"({"relinearizeSkip": 2.5})", "relinearizeSkip must be an integer"},
            {R"({"tagEstimation": {"mode": "ESTIMATE"}})", "tagEstimation.mode"},
            {R"({"tagEstimation": {"gauge": "MIDDLE"}})", "AVERAGE, REFERENCE_TAG"},
            {R"({"cameras": {"7": {}}})", "cameras.7 is not a camera"},
            {R"({"cameras": {"front": {}}})", "cameras.front must be"},
            {R"({"cameras": {"all": {"robotToCamera": {}}}})", "cameras.all.robotToCamera"},
            {R"({"cameras": {"0": {"intrinsicsPriorStandardDeviations": [1, 2]}}})", "an array of 12"},
            {R"({"cameras": {"0": {"mountPriorStandardDeviations": {"w": 1}}}})", "mountPriorStandardDeviations.w"},
            {R"([1, 2])", "must be a JSON object"}
    };
    for (const auto &[text, expectedMessage] : cases) {
        LocalizerConfig config = createConfig();
        std::string errorMessage;
        const nlohmann::json mistake = nlohmann::json::parse(text);
        nlohmann::json withMistake = mistake;
        if (mistake.is_object()) {
            withMistake = nlohmann::json::parse(R"({"smootherLagSeconds": 99, "huberThreshold": 9})");
            withMistake.merge_patch(mistake);
        }

        EXPECT_FALSE(applyConfigOverrides(withMistake, config, errorMessage)) << text;
        EXPECT_NE(std::string::npos, errorMessage.find(expectedMessage)) << text << ": " << errorMessage;
        EXPECT_DOUBLE_EQ(LocalizerConfig().smootherLagSeconds, config.smootherLagSeconds) << text;
        EXPECT_DOUBLE_EQ(LocalizerConfig().huberThreshold, config.huberThreshold) << text;
    }
}
