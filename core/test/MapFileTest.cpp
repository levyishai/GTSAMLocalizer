#include "gtsamlocalizer/MapFile.h"

#include <gtest/gtest.h>

#include <string>

using namespace gtsamlocalizer;

namespace {
    constexpr double PI = 3.14159265358979323846;

    MapState createMap() {
        MapState map;
        map.tags[3] = {gtsam::Pose3(gtsam::Rot3::Ypr(1.2345678901234567, 0.01, -0.02), gtsam::Point3(1.0 / 3, 2.5, 1.1)), 0.1651};
        map.tags[8] = {gtsam::Pose3(gtsam::Rot3::Yaw(-1.5707963267948966), gtsam::Point3(12.27, 3.43, 1.12)), 0.1651};
        MapState::Camera camera;
        camera.robotToCamera = gtsam::Pose3(gtsam::Rot3::Ypr(0.1, -0.3, 0.02), gtsam::Point3(0.3, -0.25, 0.4));
        camera.intrinsics << 910.25, 909.75, 640.5, 400.25, 0.05, -0.1, 0.001, -0.002, 0.03, 0.04, -0.05, 0.06;
        camera.timeOffsetSeconds = 0.0123;
        map.cameras[0] = camera;
        map.odometryScale = 0.98765;
        map.tagEstimation = TagEstimationConfig::createLearnFull();
        map.startTimeSeconds = 1.5;
        map.endTimeSeconds = 61.25;

        map.estimatedQuantities = {{QuantityKind::TAG_POSE, 3}, {QuantityKind::CAMERA_TIME_OFFSET, 0}};
        gtsam::Matrix square = gtsam::Matrix::Random(7, 7);
        const gtsam::Matrix product = square * square.transpose() / 1000 + gtsam::Matrix::Identity(7, 7) * 1e-6;
        // Symmetric to the last bit, as the file holds one half only: a product's two halves can differ by a rounding where the
        // processor fuses multiplications and additions.
        map.covariance = (product + product.transpose()) / 2;
        map.priorStandardDeviations = (gtsam::Vector(7) << 0.087, 0.087, 0.087, 0.1, 0.1, 0.1, 0.005).finished();
        return map;
    }
}

/**
 * A map must read back exactly: a map saved after practice is what the robot plays matches with.
 */
TEST(MapFileTest, mapReadsBackExactly) {
    const MapState map = createMap();
    std::string errorMessage;

    const std::optional<MapState> parsedMap = MapFile::parse(MapFile::serialize(map), errorMessage);

    ASSERT_TRUE(parsedMap.has_value()) << errorMessage;
    ASSERT_EQ(map.tags.size(), parsedMap->tags.size());
    for (const auto &[tagID, tag] : map.tags) {
        EXPECT_TRUE(gtsam::assert_equal(tag.fieldToTag, parsedMap->tags.at(tagID).fieldToTag, 1e-15));
        EXPECT_EQ(tag.sizeMeters, parsedMap->tags.at(tagID).sizeMeters);
    }
    const MapState::Camera &camera = parsedMap->cameras.at(0);
    EXPECT_TRUE(gtsam::assert_equal(map.cameras.at(0).robotToCamera, camera.robotToCamera, 1e-15));
    EXPECT_EQ(map.cameras.at(0).intrinsics, camera.intrinsics);
    EXPECT_EQ(map.cameras.at(0).timeOffsetSeconds, camera.timeOffsetSeconds);
    EXPECT_EQ(map.odometryScale, parsedMap->odometryScale);
    EXPECT_EQ(map.estimatedQuantities, parsedMap->estimatedQuantities);
    EXPECT_EQ(map.covariance, parsedMap->covariance);
    EXPECT_EQ(map.priorStandardDeviations, parsedMap->priorStandardDeviations);
    EXPECT_EQ(map.tagEstimation.referenceTagHold, parsedMap->tagEstimation.referenceTagHold);
    EXPECT_EQ(map.tagEstimation.priorPositionStandardDeviationMeters, parsedMap->tagEstimation.priorPositionStandardDeviationMeters);
    EXPECT_EQ(map.endTimeSeconds, parsedMap->endTimeSeconds);
}

TEST(MapFileTest, badMapsAreRejectedWithAReason) {
    const std::string text = MapFile::serialize(createMap());
    const auto expectRejected = [](const std::string &badText, const std::string &reasonPart) {
        std::string errorMessage;
        EXPECT_FALSE(MapFile::parse(badText, errorMessage).has_value()) << reasonPart;
        EXPECT_NE(std::string::npos, errorMessage.find(reasonPart)) << errorMessage;
    };

    expectRejected("not a map\n", "not a map file");
    std::string otherVersion = text;
    otherVersion.replace(otherVersion.find("version 1"), 9, "version 2");
    expectRejected(otherVersion, "not map version");
    expectRejected(text.substr(0, text.find("end")), "ends without");
    std::string unknownLine = text;
    unknownLine.insert(unknownLine.find("odometryScale"), "color red\n");
    expectRejected(unknownLine, "unknown line type");

    MapState notPositiveDefinite = createMap();
    notPositiveDefinite.covariance(0, 0) = -1;
    expectRejected(MapFile::serialize(notPositiveDefinite), "not positive definite");
    MapState missingTag = createMap();
    missingTag.estimatedQuantities[0].second = 99;
    expectRejected(MapFile::serialize(missingTag), "not in the map");
}

/**
 * A map checked out with Windows line ends (git's autocrlf) must still load, or the robot would fall back to the official layout.
 */
TEST(MapFileTest, windowsLineEndsAreRead) {
    std::string text = MapFile::serialize(createMap());
    std::string windowsText;
    for (const char character : text)
        windowsText += character == '\n' ? std::string("\r\n") : std::string(1, character);
    std::string errorMessage;

    EXPECT_TRUE(MapFile::parse(windowsText, errorMessage).has_value()) << errorMessage;
}

/**
 * A corrupt or hostile file must give nothing and a reason, never an exception or a huge allocation.
 */
TEST(MapFileTest, hostileMapsAreRejectedWithoutThrowing) {
    std::string huge = "GTSAMLocalizer map\nversion 1\ncamera 0 0 0 0 1 0 0 0 900 900 640 400 0 0 0 0 0 0 0 0 0\n";
    for (int i = 0; i < 400; i++)
        huge += "estimated intrinsics 0 1 1 1 1 1 1 1 1 1 1 1 1\n";
    huge += "covariance 4800\n";
    const std::string text = MapFile::serialize(createMap());
    std::string negativeID = text;
    negativeID.replace(negativeID.find("tag 3 "), 6, "tag -3 ");
    std::string zeroQuaternion = text;
    const size_t cameraLine = zeroQuaternion.find("camera 0 ");
    const size_t lineEnd = zeroQuaternion.find('\n', cameraLine);
    zeroQuaternion.replace(cameraLine, lineEnd - cameraLine, "camera 0 0.3 -0.25 0.4 0 0 0 0 910.25 909.75 640.5 400.25 0.05 -0.1 0.001 -0.002 0.03 0.04 -0.05 0.06 0.0123");

    for (const std::string &badText : {huge, negativeID, zeroQuaternion}) {
        std::string errorMessage;
        std::optional<MapState> map;
        EXPECT_NO_THROW(map = MapFile::parse(badText, errorMessage));
        EXPECT_FALSE(map.has_value());
        EXPECT_FALSE(errorMessage.empty());
    }
}

/**
 * Loading a tag map learned at an event must not undo a mount or a wheel scale calibrated later: only what the map estimated is applied.
 */
TEST(MapFileTest, applyMapReplacesOnlyWhatTheMapEstimated) {
    LocalizerConfig config;
    config.tags[3].fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 1, 1));
    config.tags[8].fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2, 2, 2));
    const gtsam::Pose3 calibratedMount(gtsam::Rot3(), gtsam::Point3(0.1, 0.2, 0.3));
    config.cameras[0].robotToCamera = calibratedMount;
    config.cameras[0].intrinsics << 900, 900, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
    const MapState map = createMap();

    const LocalizerConfig mappedConfig = applyMap(config, map);

    EXPECT_TRUE(gtsam::assert_equal(map.tags.at(3).fieldToTag, mappedConfig.tags.at(3).fieldToTag));
    EXPECT_TRUE(gtsam::assert_equal(config.tags.at(8).fieldToTag, mappedConfig.tags.at(8).fieldToTag));
    EXPECT_TRUE(gtsam::assert_equal(calibratedMount, mappedConfig.cameras.at(0).robotToCamera));
    EXPECT_EQ(config.cameras.at(0).intrinsics, mappedConfig.cameras.at(0).intrinsics);
    EXPECT_EQ(map.cameras.at(0).timeOffsetSeconds, mappedConfig.cameras.at(0).timeOffsetSeconds);
    EXPECT_EQ(1.0, mappedConfig.odometryScale);
}

TEST(MapFileTest, layoutExportIsWpilibFieldJson) {
    const std::string json = MapFile::exportLayoutJson(createMap(), 16.541, 8.069, gtsam::Pose2());

    EXPECT_NE(std::string::npos, json.find("\"ID\": 3"));
    EXPECT_NE(std::string::npos, json.find("\"ID\": 8, \"pose\": {\"translation\": {\"x\": 12.27, \"y\": 3.43, \"z\": 1.12}"));
    EXPECT_NE(std::string::npos, json.find("\"quaternion\": {\"W\": "));
    EXPECT_NE(std::string::npos, json.find("\"field-dimensions\": {\"length\": 16.541, \"width\": 8.069}"));
    for (const std::string key : {"name", "season", "game", "program", "field-tags"})
        EXPECT_NE(std::string::npos, json.find("\"" + key + "\": ")) << key;
}

/**
 * A map in coordinates that start at the blue alliance wall's right corner, as every map before 2027 is, is exported relative to the
 * field's center with x toward the blue alliance, which is where WPILib reads a layout file's poses from.
 */
TEST(MapFileTest, layoutExportIsRelativeToTheFieldsCenter) {
    const MapState map = createMap();
    const double lengthMeters = 16.541, widthMeters = 8.069;
    const gtsam::Pose3 fieldToTag = map.tags.at(8).fieldToTag;

    const std::string json = MapFile::exportLayoutJson(map, lengthMeters, widthMeters, gtsam::Pose2(lengthMeters / 2, widthMeters / 2, PI));

    const size_t tag = json.find("\"ID\": 8,");
    ASSERT_NE(std::string::npos, tag);
    const auto readNumber = [&](const std::string &key) {
        return std::stod(json.substr(json.find("\"" + key + "\": ", tag) + key.size() + 4));
    };
    EXPECT_NEAR(lengthMeters / 2 - fieldToTag.x(), readNumber("x"), 1e-9);
    EXPECT_NEAR(widthMeters / 2 - fieldToTag.y(), readNumber("y"), 1e-9);
    EXPECT_NEAR(fieldToTag.z(), readNumber("z"), 1e-9);
    const gtsam::Rot3 rotation = gtsam::Rot3::Quaternion(readNumber("W"), readNumber("X"), readNumber("Y"), readNumber("Z"));
    EXPECT_TRUE(rotation.equals(gtsam::Rot3::Yaw(PI) * fieldToTag.rotation(), 1e-9));
}

TEST(MapFileTest, calibrationExportMarksEstimatedAndFixedQuantities) {
    const MapState map = createMap();
    const std::string json = MapFile::exportCalibrationJson(map, map);

    EXPECT_NE(std::string::npos, json.find("\"timeOffsetSeconds\": {\"value\": 0.0123, \"start\": 0.0123, \"estimated\": true"));
    EXPECT_NE(std::string::npos, json.find("\"robotToCamera\": {\"value\": "));
    EXPECT_NE(std::string::npos, json.find("\"cameraMatrix\": [910.25, 0, 640.5, 0, 909.75, 400.25, 0, 0, 1]"));
    EXPECT_NE(std::string::npos, json.find("\"odometryScale\": {\"value\": 0.98765, \"start\": 0.98765, \"estimated\": false}"));
}
