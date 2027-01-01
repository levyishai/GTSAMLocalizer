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

/**
 * The Java config has the settings a team leaves alone under advanced, and each camera's noise under noiseValues.
 */
TEST(ConfigOverridesTest, groupedFieldsAreReadWhereTheJavaConfigHasThem) {
    LocalizerConfig config = createConfig();
    const nlohmann::json overrides = nlohmann::json::parse(R"({
        "advanced": {"relinearizeSkip": 3, "gyroTilt": {"isEnabled": false}},
        "cameras": {"all": {"noiseValues": {"pixelStandardDeviation": 2}}}
    })");
    std::string errorMessage;

    ASSERT_TRUE(applyConfigOverrides(overrides, config, errorMessage, OverrideScope::BENCHMARK)) << errorMessage;

    EXPECT_EQ(3, config.relinearizeSkip);
    EXPECT_FALSE(config.gyroTilt.isEnabled);
    EXPECT_DOUBLE_EQ(2, config.cameras.at(0).pixelStandardDeviation);
    EXPECT_FALSE(applyConfigOverrides(nlohmann::json::parse(R"({"advanced": {"smootherLagSeconds": 5}})"), config, errorMessage, OverrideScope::CALIBRATION))
            << "a field the command's flags set is refused there too";
}

/**
 * The benchmark compares settings, so it may change how the solve is set up too: the smoother's window and the gauge.
 */
TEST(ConfigOverridesTest, fieldsAreSetByTheJavaConfigsNames) {
    LocalizerConfig config = createConfig();
    const nlohmann::json overrides = nlohmann::json::parse(R"({
        "odometryScalePriorStandardDeviation": 0.02,
        "smootherLagSeconds": 12,
        "relinearizeSkip": 3,
        "gyroTilt": {"isEnabled": true, "heightStandardDeviationMeters": 0.1},
        "tagEstimation": {"gauge": "REFERENCE_TAG", "referenceTagID": 31, "referenceTagHold": "PLANAR_POSE",
                          "priorPositionStandardDeviationMeters": 0.05},
        "cameras": {
            "all": {"mountPriorStandardDeviations": {"x": 0.03, "yaw": 0.07}, "timeOffsetPriorStandardDeviationSeconds": 0.01,
                    "captureTimeStandardDeviationSeconds": 0.004},
            "3": {"timeOffsetPriorStandardDeviationSeconds": 0.02, "pixelStandardDeviation": 0.5, "tagShiftStandardDeviationPixels": 6, "captureTimeStandardDeviationSeconds": 0,
                  "intrinsicsPriorStandardDeviations": [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]}
        }
    })");
    std::string errorMessage;

    ASSERT_TRUE(applyConfigOverrides(overrides, config, errorMessage, OverrideScope::BENCHMARK)) << errorMessage;

    EXPECT_DOUBLE_EQ(0.02, config.odometryScalePriorStandardDeviation);
    EXPECT_DOUBLE_EQ(12, config.smootherLagSeconds);
    EXPECT_EQ(3, config.relinearizeSkip);
    EXPECT_TRUE(config.gyroTilt.isEnabled);
    EXPECT_DOUBLE_EQ(0.1, config.gyroTilt.heightStandardDeviationMeters);
    EXPECT_DOUBLE_EQ(LocalizerConfig().gyroTilt.tiltStandardDeviationRadians, config.gyroTilt.tiltStandardDeviationRadians);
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
    EXPECT_DOUBLE_EQ(6, config.cameras.at(3).tagShiftStandardDeviationPixels);
    EXPECT_DOUBLE_EQ(CameraConfig().tagShiftStandardDeviationPixels, config.cameras.at(0).tagShiftStandardDeviationPixels);
    EXPECT_DOUBLE_EQ(0.004, config.cameras.at(0).captureTimeStandardDeviationSeconds);
    EXPECT_DOUBLE_EQ(0, config.cameras.at(3).captureTimeStandardDeviationSeconds) << "zero, for exact timestamps, is a value";
    EXPECT_DOUBLE_EQ(12, config.cameras.at(3).intrinsicsPriorStandardDeviations(11));
    EXPECT_DOUBLE_EQ(CameraConfig().pixelStandardDeviation, config.cameras.at(0).pixelStandardDeviation);
}

/**
 * A mistake anywhere names the field and changes nothing, so a typo cannot pass as a prior that was set. A calibration's setup is its
 * command's and its flags', so a --priors file that tries to change it is refused, naming the flag; and an impossible value (a standard
 * deviation of zero or below, say) is refused before the long run, not reported after it.
 */
TEST(ConfigOverridesTest, mistakesAreRefusedAndChangeNothing) {
    const std::vector<std::pair<std::string, std::string>> cases = {
            {R"({"smootherLagSecond": 3})", "smootherLagSecond"},
            {R"({"huberThreshold": "3"})", "huberThreshold must be a number"},
            {R"({"relinearizeSkip": 2.5})", "relinearizeSkip must be an integer"},
            {R"({"relinearizeSkip": 0})", "relinearizeSkip must be 1 or more"},
            {R"({"gyroTilt": {"isEnabled": 1}})", "gyroTilt.isEnabled must be true or false"},
            {R"({"gyroTilt": {"tiltStandardDeviationRadians": 0}})", "gyroTilt.tiltStandardDeviationRadians must be above zero"},
            {R"({"tagEstimation": {"mode": "ESTIMATE"}})", "tagEstimation.mode"},
            {R"({"smootherLagSeconds": 3})", "use --lag"},
            {R"({"tagEstimation": {"gauge": "AVERAGE"}})", "use --gauge"},
            {R"({"tagEstimation": {"referenceTagID": 8}})", "use --tag"},
            {R"({"tagEstimation": {"referenceTagHold": "FULL_POSE"}})", "use --hold"},
            {R"({"tagEstimation": {"priorAngleStandardDeviationRadians": 0}})", "must be above zero"},
            {R"({"cameras": {"all": {"mountPriorStandardDeviations": {"x": -0.01}}}})", "mountPriorStandardDeviations.x must be above zero"},
            {R"({"cameras": {"0": {"pixelStandardDeviation": 0}}})", "pixelStandardDeviation must be above zero"},
            {R"({"cameras": {"0": {"captureTimeStandardDeviationSeconds": -0.001}}})",
             "captureTimeStandardDeviationSeconds must be zero or more"},
            {R"({"frameGateProbability": 1.5})", "must be below 1"},
            {R"({"covarianceIntervalSeconds": -1})", "must be zero or more"},
            {R"({"degradedAfterSeconds": 20})", "below lostAfterSeconds"},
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
            withMistake = nlohmann::json::parse(R"({"poseKeyRateHertz": 7, "huberThreshold": 9})");
            withMistake.merge_patch(mistake);
        }

        EXPECT_FALSE(applyConfigOverrides(withMistake, config, errorMessage)) << text;
        EXPECT_NE(std::string::npos, errorMessage.find(expectedMessage)) << text << ": " << errorMessage;
        EXPECT_DOUBLE_EQ(LocalizerConfig().poseKeyRateHertz, config.poseKeyRateHertz) << text;
        EXPECT_DOUBLE_EQ(LocalizerConfig().huberThreshold, config.huberThreshold) << text;
    }
    LocalizerConfig config = createConfig();
    std::string errorMessage;
    EXPECT_FALSE(applyConfigOverrides(nlohmann::json::parse(R"({"tagEstimation": {"gauge": "MIDDLE"}})"), config, errorMessage,
                                      OverrideScope::BENCHMARK));
    EXPECT_NE(std::string::npos, errorMessage.find("AVERAGE, REFERENCE_TAG")) << errorMessage;
}
