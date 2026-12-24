#include "ResultFiles.h"

#include "Calibration.h"

#include <gtest/gtest.h>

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
}

/**
 * A result's cameras, odometry scale, tags and noise formula are applied; a cameras result's other tags, placed at home, are not.
 */
TEST(ResultFilesTest, aResultsValuesAreApplied) {
    LocalizerConfig config = createConfig();
    const gtsam::Pose3 newMount(gtsam::Rot3::Ypr(0.2, -0.3, 0.01), gtsam::Point3(0.31, 0.19, 0.42));
    const nlohmann::json result = {
            {"cameras", {
                    {{"id", 1}, {"robotToCamera", {{"value", toJson(newMount)}}}, {"timeOffsetSeconds", {{"value", 0.004}}},
                     {"intrinsics", {{"value", {{"cameraMatrix", {910, 0, 641, 0, 905, 401, 0, 0, 1}},
                                                {"distortionCoefficients", {0.1, -0.2, 0.001, 0.002, 0.05, 0, 0, 0}}}}}}},
                    {{"id", 7}, {"timeOffsetSeconds", {{"value", 0.5}}}}
            }},
            {"odometryScale", {{"value", 0.98}}},
            {"tags", {{{"id", 8}, {"value", toJson(gtsam::Pose3(gtsam::Rot3::Yaw(0.5), gtsam::Point3(1.1, 2.2, 0.55)))}}}},
            {"otherTags", {{{"id", 8}, {"value", toJson(gtsam::Pose3())}}}},
            {"odometryNoise", {{"kinematicResidualGain", 3.5}}}
    };
    std::optional<OdometryNoiseModel> odometryNoise;
    std::string errorMessage;

    ASSERT_TRUE(applyResult(result, config, odometryNoise, errorMessage)) << errorMessage;

    EXPECT_TRUE(config.cameras.at(1).robotToCamera.equals(newMount, 1e-12));
    EXPECT_DOUBLE_EQ(0.004, config.cameras.at(1).timeOffsetSeconds);
    EXPECT_DOUBLE_EQ(910, config.cameras.at(1).intrinsics(0));
    EXPECT_DOUBLE_EQ(905, config.cameras.at(1).intrinsics(1));
    EXPECT_DOUBLE_EQ(-0.2, config.cameras.at(1).intrinsics(5));
    EXPECT_TRUE(config.cameras.at(0).robotToCamera.equals(createConfig().cameras.at(0).robotToCamera)) << "a camera not in the result stays";
    EXPECT_DOUBLE_EQ(0.98, config.odometryScale);
    EXPECT_NEAR(1.1, config.tags.at(8).fieldToTag.x(), 1e-12) << "the tags, not the other tags";
    ASSERT_TRUE(odometryNoise.has_value());
    EXPECT_DOUBLE_EQ(3.5, odometryNoise->kinematicResidualGain);
}

TEST(ResultFilesTest, somethingElseIsRefusedAndChangesNothing) {
    LocalizerConfig config = createConfig();
    std::optional<OdometryNoiseModel> odometryNoise;
    std::string errorMessage;

    EXPECT_FALSE(applyResult(nlohmann::json{{"smootherLagSeconds", 3}}, config, odometryNoise, errorMessage));
    EXPECT_FALSE(applyResult(nlohmann::json{{"odometryScale", {{"value", 0.9}}}, {"cameras", {{{"id", 0}, {"robotToCamera", {{"value", 3}}}}}}},
                             config, odometryNoise, errorMessage));
    EXPECT_NE(std::string::npos, errorMessage.find("camera 0.robotToCamera.value")) << errorMessage;
    EXPECT_DOUBLE_EQ(1.0, config.odometryScale) << "a refused result changes nothing";
}
