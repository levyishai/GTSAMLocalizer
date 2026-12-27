#include "CommandLine.h"
#include "Commands.h"
#include "ConfigOverrides.h"
#include "OdometryRebuild.h"
#include "ToolScenarios.h"

#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <sstream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    const std::vector<SwerveModuleLocation> MODULE_LOCATIONS = {{0.3, 0.25}, {0.3, -0.25}, {-0.3, 0.25}, {-0.3, -0.25}};
    constexpr int STEPS_PER_BATCH = 5;

    /**
     * @return a segment of a swerve drive that steers while it drives forward, as the step builder made its steps with the default
     * settings: every step carries its readings, and the config the module locations
     */
    LogSegment createSwerveSegment(int batchCount) {
        LogSegment segment;
        segment.name = "swerve.batches";
        segment.config.swerveModuleLocations = MODULE_LOCATIONS;
        SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig());
        SwerveOdometrySample sample;
        sample.timeSeconds = 1;
        sample.setGyroYaw(0);
        sample.modulePositions.assign(MODULE_LOCATIONS.size(), {0, PlanarRotation::fromRadians(0)});
        std::vector<OdometryStep> ignoredSteps;
        builder.addSamples({sample}, ignoredSteps);
        for (int batchIndex = 0; batchIndex < batchCount; batchIndex++) {
            CycleBatch batch;
            batch.cycleID = batchIndex;
            std::vector<SwerveOdometrySample> samples;
            for (int i = 0; i < STEPS_PER_BATCH; i++) {
                sample.timeSeconds += 0.004;
                for (SwerveModulePosition &position : sample.modulePositions)
                    position = {position.distanceMeters + 0.01, PlanarRotation::fromRadians(position.steeringAngle.radians + 0.02)};
                samples.push_back(sample);
            }
            builder.addSamples(samples, batch.odometry);
            batch.cycleTimeSeconds = sample.timeSeconds;
            segment.batches.push_back(batch);
        }
        return segment;
    }

    std::vector<std::string> readSharedLines(const std::string &fileName) {
        std::ifstream file(std::string(GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY) + "/" + fileName);
        std::vector<std::string> lines;
        std::string line;
        while (std::getline(file, line)) {
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            if (!line.empty() && line[0] != '#')
                lines.push_back(line);
        }
        return lines;
    }

    std::string writeTextFile(const std::string &fileName, const std::string &text) {
        std::filesystem::create_directories(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY);
        const std::string path = std::string(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) + "/" + fileName;
        std::ofstream(path, std::ios::binary) << text;
        return path;
    }
}

/**
 * With the settings the robot code built its steps with, building them again changes nothing.
 */
TEST(OdometryRebuildTest, theSameSettingsGiveTheSameSteps) {
    LogSegment segment = createSwerveSegment(4);
    const LogSegment logged = segment;
    std::string errorMessage;

    const std::optional<OdometryRebuildSummary> summary = rebuildOdometry(segment, OdometryStepConfig(), errorMessage);

    ASSERT_TRUE(summary.has_value()) << errorMessage;
    EXPECT_EQ(4u * STEPS_PER_BATCH, summary->rebuiltStepCount);
    EXPECT_EQ(0u, summary->keptStepCount);
    for (size_t batchIndex = 0; batchIndex < segment.batches.size(); batchIndex++) {
        for (size_t i = 0; i < segment.batches[batchIndex].odometry.size(); i++) {
            const OdometryStep &rebuilt = segment.batches[batchIndex].odometry[i], &before = logged.batches[batchIndex].odometry[i];
            EXPECT_EQ(before.motion.x(), rebuilt.motion.x());
            EXPECT_EQ(before.motion.y(), rebuilt.motion.y());
            EXPECT_EQ(before.standardDeviations.x, rebuilt.standardDeviations.x);
            EXPECT_EQ(before.standardDeviations.yaw, rebuilt.standardDeviations.yaw);
            EXPECT_EQ(before.kinematicResidualMeters, rebuilt.kinematicResidualMeters);
        }
    }
}

TEST(OdometryRebuildTest, otherSettingsChangeTheStepsThatCarryReadings) {
    LogSegment segment = createSwerveSegment(2);
    OdometryStep handMadeStep;
    handMadeStep.startTimeSeconds = 5;
    handMadeStep.endTimeSeconds = 5.02;
    handMadeStep.motion = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.03, 0, 0));
    segment.batches[1].odometry.push_back(handMadeStep);
    const double loggedXMeters = segment.batches[0].odometry[0].motion.x();
    OdometryStepConfig config;
    config.isMidpointSteeringAngleEnabled = true;
    std::string errorMessage;

    const std::optional<OdometryRebuildSummary> summary = rebuildOdometry(segment, config, errorMessage);

    ASSERT_TRUE(summary.has_value()) << errorMessage;
    EXPECT_EQ(2u * STEPS_PER_BATCH, summary->rebuiltStepCount);
    EXPECT_EQ(1u, summary->keptStepCount);
    // The first step steers from 0 to 0.02 rad: along the end angle it moved 0.01 * cos(0.02), along the arc's chord a little more.
    EXPECT_NEAR(0.01 * std::cos(0.02), loggedXMeters, 1e-15);
    EXPECT_NEAR(0.01 * std::sin(0.01) / 0.01 * std::cos(0.01), segment.batches[0].odometry[0].motion.x(), 1e-15);
    EXPECT_DOUBLE_EQ(0.03, segment.batches[1].odometry.back().motion.x()) << "a step without readings is kept";
    EXPECT_NE(std::string::npos, describeRebuild(segment, summary.value()).find("10 odometry steps built again"));
    EXPECT_NE(std::string::npos, describeRebuild(segment, summary.value()).find("1 without readings kept"));
}

TEST(OdometryRebuildTest, aLogWithoutModuleLocationsOrReadingsIsRefused) {
    LogSegment withoutLocations = createSwerveSegment(1);
    withoutLocations.config.swerveModuleLocations.clear();
    std::string errorMessage;
    EXPECT_FALSE(rebuildOdometry(withoutLocations, OdometryStepConfig(), errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("swerveModuleLocations")) << errorMessage;

    LogSegment withoutReadings = createSwerveSegment(1);
    for (OdometryStep &step : withoutReadings.batches[0].odometry)
        step.moduleReadings.clear();
    const double loggedXMeters = withoutReadings.batches[0].odometry[0].motion.x();
    OdometryStepConfig config;
    config.isMidpointSteeringAngleEnabled = true;
    EXPECT_FALSE(rebuildOdometry(withoutReadings, config, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("readings")) << errorMessage;
    EXPECT_EQ(loggedXMeters, withoutReadings.batches[0].odometry[0].motion.x());
}

/**
 * A file with every field of the Java OdometryStepConfig is read, by the list the Java test checks against the class.
 */
TEST(OdometryRebuildTest, settingsAreReadByTheJavaConfigsNames) {
    nlohmann::json json = nlohmann::json::object();
    for (const std::string &name : readSharedLines("odometry-step-config-fields.csv"))
        json[name] = 0.5;
    json["isMidpointSteeringAngleEnabled"] = true;
    ASSERT_EQ(OdometryStepConfig::FIELD_COUNT, json.size());
    OdometryStepConfig config;
    std::string errorMessage;

    ASSERT_TRUE(applyOdometryStepOverrides(json, config, errorMessage)) << errorMessage;

    for (size_t i = 0; i < OdometryStepConfig::FIELD_COUNT; i++)
        EXPECT_DOUBLE_EQ(OdometryStepConfig::isFlag(i) ? 1 : 0.5, config.toValues()[i]) << OdometryStepConfig::getFieldNames()[i];
}

TEST(OdometryRebuildTest, settingsThatCannotBeUsedAreRefusedAndChangeNothing) {
    OdometryStepConfig config;
    std::string errorMessage;

    EXPECT_FALSE(applyOdometryStepOverrides(nlohmann::json{{"kinematicResidualGain", 3}, {"slipRejection", 1}}, config, errorMessage));
    EXPECT_NE(std::string::npos, errorMessage.find("slipRejection")) << errorMessage;
    EXPECT_FALSE(applyOdometryStepOverrides(nlohmann::json{{"isMidpointSteeringAngleEnabled", 1}}, config, errorMessage));
    EXPECT_NE(std::string::npos, errorMessage.find("true or false")) << errorMessage;
    EXPECT_FALSE(applyOdometryStepOverrides(nlohmann::json{{"kinematicResidualGain", "high"}}, config, errorMessage));
    EXPECT_FALSE(applyOdometryStepOverrides(nlohmann::json{{"moduleSlipRejectionSpeedMetersPerSecond", -0.5}}, config, errorMessage));
    EXPECT_NE(std::string::npos, errorMessage.find("zero or more")) << errorMessage;
    EXPECT_FALSE(applyOdometryStepOverrides(nlohmann::json::array(), config, errorMessage));

    EXPECT_DOUBLE_EQ(OdometryStepConfig().kinematicResidualGain, config.kinematicResidualGain);
    EXPECT_FALSE(config.isMidpointSteeringAngleEnabled);
}

/**
 * A --priors file may hold the step builder's settings next to the localizer's: they are checked with the rest, and the localizer's
 * config is not changed by them.
 */
TEST(OdometryRebuildTest, aPriorsFileMayHoldTheStepBuildersSettings) {
    LocalizerConfig config;
    std::string errorMessage;
    const nlohmann::json overrides = {{"huberThreshold", 2.5}, {"odometrySteps", {{"moduleSlipRejectionSpeedMetersPerSecond", 0.5}}}};

    ASSERT_TRUE(applyConfigOverrides(overrides, config, errorMessage)) << errorMessage;
    EXPECT_DOUBLE_EQ(2.5, config.huberThreshold);
    const std::optional<OdometryStepConfig> stepConfig = readOdometryStepConfig(overrides, errorMessage);
    ASSERT_TRUE(stepConfig.has_value()) << errorMessage;
    EXPECT_DOUBLE_EQ(0.5, stepConfig->moduleSlipRejectionSpeedMetersPerSecond);
    EXPECT_FALSE(readOdometryStepConfig(std::nullopt, errorMessage)->isMidpointSteeringAngleEnabled) << "the defaults without a file";

    EXPECT_FALSE(applyConfigOverrides(nlohmann::json{{"odometrySteps", {{"collisionHoldSecond", 1}}}}, config, errorMessage));
    EXPECT_NE(std::string::npos, errorMessage.find("collisionHoldSecond")) << errorMessage;
}

/**
 * The benchmark runs a log's own steps built again with the default settings, and then each --priors file's, and the step builder's
 * settings are refused where nothing would use them.
 */
TEST(OdometryRebuildTest, theBenchmarkBuildsTheStepsAgainForEachSetting) {
    LogSegment segment = createSwerveSegment(40);
    segment.config.poseKeyRateHertz = 50;
    PoseReset reset;
    reset.timeSeconds = segment.batches[0].odometry[0].startTimeSeconds;
    reset.standardDeviations = {0.1, 0.1, 0.01, 0.01, 0.01, 0.1};
    segment.batches[0].resets.push_back(reset);
    const std::string batchFile = test::writeBatchFile(segment, "rebuild-odometry.batches");
    const std::string priorsFile = writeTextFile("rebuild-odometry-priors.json",
                                                 R"({"odometrySteps": {"isMidpointSteeringAngleEnabled": true}})");
    const std::string outputDirectory = std::string(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) + "/rebuild-odometry-output";
    std::vector<std::string> writtenFiles;

    EXPECT_EQ(0, runCommandLine({"benchmark", batchFile, "--rebuild-odometry", "--priors", priorsFile, "--output", outputDirectory}, writtenFiles));
    ASSERT_FALSE(writtenFiles.empty());
    std::stringstream report;
    report << std::ifstream(writtenFiles.front()).rdbuf();
    EXPECT_NE(std::string::npos, report.str().find("200 odometry steps built again from their module readings")) << report.str();

    EXPECT_EQ(1, runCommandLine({"benchmark", batchFile, "--priors", priorsFile, "--output", outputDirectory}, writtenFiles))
                        << "the step builder's settings without --rebuild-odometry";
    segment.config.swerveModuleLocations.clear();
    const std::string batchFileWithoutLocations = test::writeBatchFile(segment, "rebuild-odometry-no-locations.batches");
    EXPECT_EQ(1, runCommandLine({"benchmark", batchFileWithoutLocations, "--rebuild-odometry", "--output", outputDirectory}, writtenFiles));
}

TEST(OdometryRebuildTest, theOptionIsOneOfTheSolvingCommands) {
    std::string errorMessage;
    for (const char *command : {"odometry", "cameras", "robot", "tags", "all", "benchmark"}) {
        const std::optional<Options> options = parseCommandLine({command, "log.batches", "--rebuild-odometry"}, errorMessage);
        ASSERT_TRUE(options.has_value()) << command << ": " << errorMessage;
        EXPECT_TRUE(options->shouldRebuildOdometry);
    }
    EXPECT_FALSE(parseCommandLine({"odometry", "log.batches"}, errorMessage)->shouldRebuildOdometry);
    EXPECT_FALSE(parseCommandLine({"inspect", "log.batches", "--rebuild-odometry"}, errorMessage).has_value());
}
