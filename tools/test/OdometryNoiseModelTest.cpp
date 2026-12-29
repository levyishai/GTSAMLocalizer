#include "OdometryNoiseModel.h"

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <sstream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    std::vector<std::vector<std::string>> readSharedTable(const std::string &fileName) {
        std::ifstream file(std::string(GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY) + "/" + fileName);
        std::vector<std::vector<std::string>> rows;
        std::string line;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#')
                continue;
            std::vector<std::string> values;
            std::stringstream stream(line);
            std::string value;
            while (std::getline(stream, value, ','))
                values.push_back(value);
            rows.push_back(values);
        }
        return rows;
    }
}

/**
 * The formula matches the table the Java library's formula is checked against too, so a fitted value means the same in robot code.
 */
TEST(OdometryNoiseModelTest, formulaMatchesTheTableTheJavaLibraryShares) {
    const OdometryNoiseModel model;
    const std::vector<std::vector<std::string>> rows = readSharedTable("odometry-noise-formula.csv");
    ASSERT_GT(rows.size(), 2u);
    for (size_t i = 1; i < rows.size(); i++) {
        const std::vector<std::string> &row = rows[i];
        ASSERT_EQ(9u, row.size());
        const double durationSeconds = std::stod(row[0]), lengthMeters = std::stod(row[1]), rotationRadians = std::stod(row[2]),
                kinematicResidualMeters = std::stod(row[3]), yawMismatchRadians = std::stod(row[4]);
        const bool isGyroJump = row[5] == "1", isCollision = row[6] == "1";

        EXPECT_NEAR(std::stod(row[7]), model.calculateTranslationStandardDeviationMeters(durationSeconds, lengthMeters, kinematicResidualMeters,
                                                                                        yawMismatchRadians, isCollision), 1e-15) << i;
        EXPECT_NEAR(std::stod(row[8]), model.calculateRotationStandardDeviationRadians(durationSeconds, rotationRadians, isGyroJump, isCollision),
                    1e-15) << i;
    }
}

/**
 * The same second of driving, slipping at a steady speed, gets the same uncertainty at every odometry rate: the steps' variances add up to
 * the same sum.
 */
TEST(OdometryNoiseModelTest, theSameDriveHasTheSameNoiseAtEveryOdometryRate) {
    const OdometryNoiseModel model;
    const auto calculateDriveVariances = [&](int rateHertz, bool isCollision) {
        const double durationSeconds = 1.0 / rateHertz;
        double translationVariance = 0, rotationVariance = 0;
        for (int step = 0; step < rateHertz; step++) {
            const double translationMeters = model.calculateTranslationStandardDeviationMeters(
                    durationSeconds, 2.5 * durationSeconds, 0.3 * durationSeconds, 0.8 * durationSeconds, isCollision);
            const double rotationRadians = model.calculateRotationStandardDeviationRadians(durationSeconds, 3 * durationSeconds, false, isCollision);
            translationVariance += translationMeters * translationMeters;
            rotationVariance += rotationRadians * rotationRadians;
        }
        return std::make_pair(translationVariance, rotationVariance);
    };

    for (const bool isCollision : {false, true}) {
        const auto [translationVariance, rotationVariance] = calculateDriveVariances(50, isCollision);
        for (const int rateHertz : {100, 250, 1000}) {
            const auto [otherTranslationVariance, otherRotationVariance] = calculateDriveVariances(rateHertz, isCollision);
            EXPECT_NEAR(translationVariance, otherTranslationVariance, 1e-9 * translationVariance) << rateHertz << " Hz";
            EXPECT_NEAR(rotationVariance, otherRotationVariance, 1e-9 * rotationVariance) << rateHertz << " Hz";
        }
    }
}

/**
 * Two samples with almost the same time do not turn the sensors' ordinary noise into a very fast slip, and a step without a duration still
 * has a finite value.
 */
TEST(OdometryNoiseModelTest, aStepOfAlmostNoDurationIsNotAFastSlip) {
    const OdometryNoiseModel model;
    const double millisecondStep = model.calculateTranslationStandardDeviationMeters(0.001, 0, 0.0005, 0.001, false);

    for (const double durationSeconds : {1e-5, 0.0})
        EXPECT_NEAR(model.calculateTranslationStandardDeviationMeters(durationSeconds, 0, 0.0005, 0.001, false), millisecondStep,
                    0.01 * millisecondStep) << durationSeconds;
}

/**
 * A step's standard deviations come back from its signals as the step builder made them: the mismatch is the wheels' yaw minus the step's.
 */
TEST(OdometryNoiseModelTest, stepStandardDeviationsComeFromItsSignals) {
    const OdometryNoiseModel model;
    OdometryStep step;
    step.startTimeSeconds = 1;
    step.endTimeSeconds = 1.02;
    step.motion = gtsam::Pose3(gtsam::Rot3::Yaw(0.05), gtsam::Point3(0.03, 0.04, 0));
    step.wheelYawChangeRadians = 0.08;
    step.kinematicResidualMeters = 0.002;

    const std::optional<PoseStandardDeviations> standardDeviations = model.calculateStandardDeviations(step);

    ASSERT_TRUE(standardDeviations.has_value());
    EXPECT_NEAR(model.calculateTranslationStandardDeviationMeters(0.02, 0.05, 0.002, 0.03, false), standardDeviations->x, 1e-12);
    EXPECT_DOUBLE_EQ(standardDeviations->x, standardDeviations->z);
    EXPECT_NEAR(model.calculateRotationStandardDeviationRadians(0.02, 0.05, false, false), standardDeviations->yaw, 1e-12);

    step.isGyroJump = true;
    EXPECT_NEAR(model.calculateTranslationStandardDeviationMeters(0.02, 0.05, 0.002, 0, false), model.calculateStandardDeviations(step)->x, 1e-12)
            << "a gyro jump's mismatch is the jump itself, not slip";

    step.kinematicResidualMeters = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(model.calculateStandardDeviations(step).has_value()) << "a step without signals";
}

TEST(OdometryNoiseModelTest, jsonUsesTheJavaConfigsNames) {
    OdometryNoiseModel model;
    model.kinematicResidualSpeedGainSquareRootSeconds = 0.25;
    std::string errorMessage;

    OdometryNoiseModel read;
    ASSERT_TRUE(read.readJson(model.toJson(), errorMessage)) << errorMessage;
    EXPECT_EQ(model.toJson(), read.toJson());
    EXPECT_DOUBLE_EQ(0.25, model.toJson().at("kinematicResidualSpeedGainSquareRootSeconds").get<double>());

    ASSERT_TRUE(read.readJson(nlohmann::json{{"collisionHoldSeconds", 1}, {"yawMismatchSpeedGainMeterSquareRootSecondsPerRadian", 0.3}}, errorMessage)) << errorMessage;
    EXPECT_DOUBLE_EQ(0.3, read.yawMismatchSpeedGainMeterSquareRootSecondsPerRadian) << "the step builder's thresholds are skipped, the formula's fields read";

    EXPECT_FALSE(read.readJson(nlohmann::json{{"yawMismatchSpeedGainMeterSquareRootSecondsPerRadian", 9}, {"kinematicGain", 1}}, errorMessage));
    EXPECT_NE(std::string::npos, errorMessage.find("kinematicGain"));
    EXPECT_DOUBLE_EQ(0.3, read.yawMismatchSpeedGainMeterSquareRootSecondsPerRadian) << "a refused JSON changes nothing";
}

/**
 * A file with values of the earlier formula is refused with the field's new name, since the value would mean something else in it.
 */
TEST(OdometryNoiseModelTest, jsonWithTheEarlierFormulasFieldsIsRefusedWithTheirNewNames) {
    const std::pair<const char *, const char *> replacedFields[] = {
            {"translationStandardDeviationPerMeter", "translationStandardDeviationMetersPerSquareRootMeter"},
            {"kinematicResidualGain", "kinematicResidualSpeedGainSquareRootSeconds"},
            {"yawMismatchGainMetersPerRadian", "yawMismatchSpeedGainMeterSquareRootSecondsPerRadian"},
            {"rotationStandardDeviationPerRadian", "rotationStandardDeviationRadiansPerSquareRootRadian"}
    };
    for (const auto &[earlierName, name] : replacedFields) {
        OdometryNoiseModel read;
        std::string errorMessage;

        EXPECT_FALSE(read.readJson(nlohmann::json{{earlierName, 0.02}}, errorMessage)) << earlierName;

        EXPECT_NE(std::string::npos, errorMessage.find(earlierName)) << errorMessage;
        EXPECT_NE(std::string::npos, errorMessage.find(std::string(name) + " took its place")) << errorMessage;
        EXPECT_EQ(OdometryNoiseModel().toJson(), read.toJson()) << "a refused JSON changes nothing";
    }
}

/**
 * A file with every field of the Java OdometryStepConfig is read: the formula's fields are taken, and the step builder's thresholds and
 * options, whatever their type, are skipped. The names come from the list the Java test checks against the class.
 */
TEST(OdometryNoiseModelTest, jsonWithEveryFieldOfTheJavaConfigIsRead) {
    nlohmann::json json = nlohmann::json::object();
    for (const std::vector<std::string> &row : readSharedTable("odometry-step-config-fields.csv"))
        json[row.at(0)] = 0.5;
    json["isMidpointSteeringAngleEnabled"] = true;
    json["shouldRecordModuleReadings"] = false;
    ASSERT_GT(json.size(), 10u);
    OdometryNoiseModel read;
    std::string errorMessage;

    ASSERT_TRUE(read.readJson(json, errorMessage)) << errorMessage;

    EXPECT_DOUBLE_EQ(0.5, read.kinematicResidualSpeedGainSquareRootSeconds);
    EXPECT_DOUBLE_EQ(0.5, read.collisionStandardDeviationFactor);
}
