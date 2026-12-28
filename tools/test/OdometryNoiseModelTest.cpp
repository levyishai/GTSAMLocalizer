/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
    model.kinematicResidualGain = 2.5;
    std::string errorMessage;

    OdometryNoiseModel read;
    ASSERT_TRUE(read.readJson(model.toJson(), errorMessage)) << errorMessage;
    EXPECT_EQ(model.toJson(), read.toJson());
    EXPECT_DOUBLE_EQ(2.5, model.toJson().at("kinematicResidualGain").get<double>());

    ASSERT_TRUE(read.readJson(nlohmann::json{{"collisionHoldSeconds", 1}, {"yawMismatchGainMetersPerRadian", 0.3}}, errorMessage)) << errorMessage;
    EXPECT_DOUBLE_EQ(0.3, read.yawMismatchGainMetersPerRadian) << "the step builder's thresholds are skipped, the formula's fields read";

    EXPECT_FALSE(read.readJson(nlohmann::json{{"yawMismatchGainMetersPerRadian", 9}, {"kinematicGain", 1}}, errorMessage));
    EXPECT_NE(std::string::npos, errorMessage.find("kinematicGain"));
    EXPECT_DOUBLE_EQ(0.3, read.yawMismatchGainMetersPerRadian) << "a refused JSON changes nothing";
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

    EXPECT_DOUBLE_EQ(0.5, read.kinematicResidualGain);
    EXPECT_DOUBLE_EQ(0.5, read.collisionStandardDeviationFactor);
}
