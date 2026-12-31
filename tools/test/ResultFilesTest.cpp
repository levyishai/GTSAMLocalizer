#include "ResultFiles.h"

#include "Calibration.h"

#include <gtest/gtest.h>

#include <algorithm>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    LocalizerConfig createConfig() {
        LocalizerConfig config;
        for (const int cameraID : {0, 1}) {
            CameraConfig camera;
            camera.robotToCamera = gtsam::Pose3(gtsam::Rot3::Yaw(0.1 * cameraID), gtsam::Point3(0.3, 0.2 * cameraID, 0.4));
            camera.intrinsics << 900, 900, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
            config.cameras[cameraID] = camera;
        }
        config.tags[8].fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 2, 0.5));
        return config;
    }

    bool hasNote(const std::vector<std::string> &notes, const std::string &text) {
        return std::any_of(notes.begin(), notes.end(), [&](const std::string &note) { return note.find(text) != std::string::npos; });
    }
}

/**
 * A result's cameras, odometry scale, tags and noise formula are applied; a cameras result's other tags, placed at home, are not.
 */
TEST(ResultFilesTest, aResultsValuesAreApplied) {
    LocalizerConfig config = createConfig();
    const gtsam::Pose3 newMount(gtsam::Rot3::Ypr(0.2, -0.3, 0.01), gtsam::Point3(0.31, 0.19, 0.42));
    const nlohmann::json result = {
            {"cameras", {
                    {{"id", 1}, {"isCalibrated", true}, {"robotToCamera", {{"value", toJson(newMount)}}}, {"timeOffsetSeconds", {{"value", 0.004}}},
                     {"intrinsics", {{"value", {{"cameraMatrix", {910, 0, 641, 0, 905, 401, 0, 0, 1}},
                                                {"distortionCoefficients", {0.1, -0.2, 0.001, 0.002, 0.05, 0, 0, 0}}}}}}},
                    {{"id", 7}, {"timeOffsetSeconds", {{"value", 0.5}}}}
            }},
            {"odometryScale", {{"value", 0.98}}},
            {"tags", {{{"id", 8}, {"value", toJson(gtsam::Pose3(gtsam::Rot3::Yaw(0.5), gtsam::Point3(1.1, 2.2, 0.55)))}}}},
            {"otherTags", {{{"id", 8}, {"value", toJson(gtsam::Pose3())}}}},
            {"odometryNoise", {{"kinematicResidualSpeedGainSquareRootSeconds", 3.5}}},
            {"createdBy", {{"tool", "gtsamcalibrator"}}}
    };
    std::optional<OdometryNoiseModel> odometryNoise;
    std::vector<std::string> notes;
    std::string errorMessage;

    ASSERT_TRUE(applyResult(result, config, odometryNoise, notes, errorMessage)) << errorMessage;

    EXPECT_TRUE(config.cameras.at(1).robotToCamera.equals(newMount, 1e-12));
    EXPECT_DOUBLE_EQ(0.004, config.cameras.at(1).timeOffsetSeconds);
    EXPECT_DOUBLE_EQ(910, config.cameras.at(1).intrinsics(0));
    EXPECT_DOUBLE_EQ(905, config.cameras.at(1).intrinsics(1));
    EXPECT_DOUBLE_EQ(-0.2, config.cameras.at(1).intrinsics(5));
    EXPECT_TRUE(config.cameras.at(0).robotToCamera.equals(createConfig().cameras.at(0).robotToCamera)) << "a camera not in the result stays";
    EXPECT_DOUBLE_EQ(0.98, config.odometryScale);
    EXPECT_NEAR(1.1, config.tags.at(8).fieldToTag.x(), 1e-12) << "the tags, not the other tags";
    ASSERT_TRUE(odometryNoise.has_value());
    EXPECT_DOUBLE_EQ(3.5, odometryNoise->kinematicResidualSpeedGainSquareRootSeconds);
    // What was skipped is said, not passed over.
    EXPECT_TRUE(hasNote(notes, "camera 7 is not in the batch file's config")) << ::testing::PrintToString(notes);
    EXPECT_TRUE(hasNote(notes, "odometryNoise has no translationStandardDeviationMetersPerSquareRootMeter, so it stays")) << ::testing::PrintToString(notes);
    EXPECT_FALSE(hasNote(notes, "not written by gtsamcalibrator")) << ::testing::PrintToString(notes);
}

/**
 * An odometry scale the calibration did not confirm is not applied, with a note.
 */
TEST(ResultFilesTest, anUnconfirmedOdometryScaleIsNotApplied) {
    for (const bool isConfirmed : {true, false}) {
        LocalizerConfig config = createConfig();
        const double ownScale = config.odometryScale;
        std::optional<OdometryNoiseModel> odometryNoise;
        std::vector<std::string> notes;
        std::string errorMessage;

        ASSERT_TRUE(applyResult({{"odometryScale", {{"value", 0.98}, {"confirmed", isConfirmed}}}}, config, odometryNoise, notes, errorMessage))
                << errorMessage;

        EXPECT_DOUBLE_EQ(isConfirmed ? 0.98 : ownScale, config.odometryScale);
        EXPECT_NE(isConfirmed, hasNote(notes, "odometryScale is not confirmed")) << ::testing::PrintToString(notes);
    }
}

/**
 * A noise fit the calibration did not confirm is not applied, with a note. Values without a fit, which a person wrote, are.
 */
TEST(ResultFilesTest, anUnconfirmedNoiseFitIsNotApplied) {
    const nlohmann::json values = OdometryNoiseModel().toJson();
    const auto isApplied = [&](const nlohmann::json &result, std::vector<std::string> &notes) {
        LocalizerConfig config = createConfig();
        std::optional<OdometryNoiseModel> odometryNoise;
        std::string errorMessage;
        EXPECT_TRUE(applyResult(result, config, odometryNoise, notes, errorMessage)) << errorMessage;
        return odometryNoise.has_value();
    };
    std::vector<std::string> notes;

    EXPECT_TRUE(isApplied({{"odometryNoise", values}}, notes));
    EXPECT_TRUE(isApplied({{"odometryNoise", values}, {"noiseFit", {{"confirmed", true}}}}, notes));
    EXPECT_FALSE(hasNote(notes, "odometryNoise is not confirmed"));
    EXPECT_FALSE(isApplied({{"odometryNoise", values}, {"noiseFit", {{"confirmed", false}}}}, notes));
    EXPECT_TRUE(hasNote(notes, "odometryNoise is not confirmed")) << ::testing::PrintToString(notes);
}

/**
 * A result also holds the time offset and the lens calibration its solve took as given. The batch file's may be newer, so they stay, with a
 * note where they differ.
 */
TEST(ResultFilesTest, onlyWhatWasEstimatedIsApplied) {
    LocalizerConfig config = createConfig();
    config.cameras.at(0).timeOffsetSeconds = 0.004;
    const LocalizerConfig before = config;
    const nlohmann::json oldLens = {{"cameraMatrix", {880, 0, 641, 0, 885, 401, 0, 0, 1}}, {"distortionCoefficients", {0, 0, 0, 0, 0, 0, 0, 0}}};
    const gtsam::Pose3 newMount(gtsam::Rot3::Yaw(0.2), gtsam::Point3(0.31, 0.19, 0.42));
    const nlohmann::json result = {{"cameras", {{{"id", 0}, {"isCalibrated", true}, {"robotToCamera", {{"value", toJson(newMount)}}},
                                                 {"timeOffsetSeconds", {{"value", 0.004}, {"estimated", false}}},
                                                 {"intrinsics", {{"value", oldLens}, {"estimated", false}}}}}}};
    std::optional<OdometryNoiseModel> odometryNoise;
    std::vector<std::string> notes;
    std::string errorMessage;

    ASSERT_TRUE(applyResult(result, config, odometryNoise, notes, errorMessage)) << errorMessage;

    EXPECT_TRUE(config.cameras.at(0).robotToCamera.equals(newMount, 1e-9));
    EXPECT_EQ(before.cameras.at(0).intrinsics, config.cameras.at(0).intrinsics);
    EXPECT_TRUE(hasNote(notes, "camera 0's lens calibration was not estimated")) << ::testing::PrintToString(notes);
    EXPECT_FALSE(hasNote(notes, "time offset")) << "it is the same: " << ::testing::PrintToString(notes);
}

/**
 * A camera the result did not calibrate (too few frames, say) keeps the config's values, with a note: its estimate rests on too little.
 */
TEST(ResultFilesTest, aCameraThatWasNotCalibratedIsNotApplied) {
    LocalizerConfig config = createConfig();
    const nlohmann::json result = {
            {"cameras", {{{"id", 0}, {"isCalibrated", false}, {"notCalibratedReason", "only 27 accepted frames of tag 8"},
                          {"robotToCamera", {{"value", toJson(gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.5, 0, 0.4)))}}}}}}
    };
    std::optional<OdometryNoiseModel> odometryNoise;
    std::vector<std::string> notes;
    std::string errorMessage;

    ASSERT_TRUE(applyResult(result, config, odometryNoise, notes, errorMessage)) << errorMessage;

    EXPECT_TRUE(config.cameras.at(0).robotToCamera.equals(createConfig().cameras.at(0).robotToCamera));
    EXPECT_TRUE(hasNote(notes, "camera 0 was not calibrated (only 27 accepted frames of tag 8)")) << ::testing::PrintToString(notes);
    EXPECT_TRUE(hasNote(notes, "not written by gtsamcalibrator")) << ::testing::PrintToString(notes);
}

TEST(ResultFilesTest, somethingElseIsRefusedAndChangesNothing) {
    const std::vector<std::pair<nlohmann::json, std::string>> cases = {
            {nlohmann::json{{"smootherLagSeconds", 3}}, "none of cameras"},
            {nlohmann::json{{"modules", nlohmann::json::array()}, {"kinematicResidualMeters", {{"start", 0.001}}}},
             "the swerve command's result, which --apply does not take"},
            {nlohmann::json{{"odometryScale", {{"value", 0.9}}}, {"cameras", {{{"id", 0}, {"robotToCamera", {{"value", 3}}}}}}},
             "camera 0.robotToCamera.value"},
            {nlohmann::json{{"cameras", {{{"id", 0}, {"robotToCam", {{"value", toJson(gtsam::Pose3())}}}}}}}, "a field robotToCam"},
            {nlohmann::json{{"tags", {{{"id", 8}, {"valeu", toJson(gtsam::Pose3())}}}}}, "a field valeu"},
            {nlohmann::json{{"odometryScale", {{"value", -1}}}}, "odometryScale.value must be above zero"},
            {nlohmann::json{{"odometryNoise", {{"translationStandardDeviationFloorMetersPerSquareRootSecond", 0}}}}, "must be above zero"},
            {nlohmann::json{{"odometryNoise", {{"kinematicResidualSpeedGainSquareRootSeconds", -2}}}}, "must be zero or more"},
            {nlohmann::json{{"cameras", {{{"id", 1}, {"intrinsics", {{"value", {{"cameraMatrix", {0, 0, 641, 0, 905, 401, 0, 0, 1}},
                                                                                 {"distortionCoefficients", {0, 0, 0, 0, 0, 0, 0, 0}}}}}}}}}},
             "positive focal lengths"}
    };
    for (const auto &[result, expectedMessage] : cases) {
        LocalizerConfig config = createConfig();
        std::optional<OdometryNoiseModel> odometryNoise;
        std::vector<std::string> notes;
        std::string errorMessage;

        EXPECT_FALSE(applyResult(result, config, odometryNoise, notes, errorMessage)) << result.dump();
        EXPECT_NE(std::string::npos, errorMessage.find(expectedMessage)) << result.dump() << ": " << errorMessage;
        EXPECT_DOUBLE_EQ(1.0, config.odometryScale) << "a refused result changes nothing";
        EXPECT_FALSE(odometryNoise.has_value());
    }
}

/**
 * A path in another code page than UTF-8 (a Hebrew folder on a computer set to Hebrew, say) goes into a result's createdBy; it must not
 * stop the result from being written.
 */
TEST(ResultFilesTest, textThatIsNotUtf8IsWrittenAnyway) {
    const nlohmann::json json = {{"batchFiles", {std::string("C:\\\xE0\xE1\\log.batches")}}};
    std::string text;
    ASSERT_NO_THROW(text = dumpJson(json));
    EXPECT_NE(std::string::npos, text.find("log.batches"));
}

TEST(ResultFilesTest, nonStringCreatedByToolDoesNotThrow) {
    LocalizerConfig config = createConfig();
    std::optional<OdometryNoiseModel> odometryNoise;
    std::vector<std::string> notes;
    std::string errorMessage;
    const nlohmann::json result = {{"createdBy", {{"tool", 123}}}, {"odometryScale", {{"value", 1.01}}}};

    ASSERT_NO_THROW(EXPECT_TRUE(applyResult(result, config, odometryNoise, notes, errorMessage)));
    EXPECT_DOUBLE_EQ(1.01, config.odometryScale);
    EXPECT_TRUE(hasNote(notes, "not written by gtsamcalibrator"));
}
