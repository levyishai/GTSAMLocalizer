#include "gtsamlocalizer/FdlibmMath.h"
#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"
#include "gtsamlocalizer/SwerveStepArrays.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gtsamlocalizer;

namespace {
    constexpr double PI = 3.14159265358979323846;
    const std::vector<SwerveModuleLocation> MODULE_LOCATIONS = {{0.3, 0.25}, {0.3, -0.25}, {-0.3, 0.25}, {-0.3, -0.25}};

    /** A sample whose modules all read the same distance and angle. */
    SwerveOdometrySample createSample(double timeSeconds, double gyroYawRadians, double distanceMeters, double angleRadians) {
        SwerveOdometrySample sample;
        sample.timeSeconds = timeSeconds;
        sample.setGyroYaw(gyroYawRadians);
        sample.modulePositions.assign(MODULE_LOCATIONS.size(), {distanceMeters, PlanarRotation::fromRadians(angleRadians)});
        return sample;
    }

    /** A sample of the robot turning in place: every module steers along its circle, and has driven the arc of the given yaw. */
    SwerveOdometrySample createSpinSample(double timeSeconds, double gyroYawRadians, double wheelYawRadians) {
        SwerveOdometrySample sample = createSample(timeSeconds, gyroYawRadians, 0, 0);
        for (size_t i = 0; i < MODULE_LOCATIONS.size(); i++) {
            const SwerveModuleLocation &location = MODULE_LOCATIONS[i];
            sample.modulePositions[i] = {wheelYawRadians * std::hypot(location.xMeters, location.yMeters),
                                         PlanarRotation::fromRadians(std::atan2(location.xMeters, -location.yMeters))};
        }
        return sample;
    }

    std::vector<OdometryStep> buildSteps(SwerveOdometryStepBuilder &builder, const std::vector<SwerveOdometrySample> &samples) {
        std::vector<OdometryStep> steps;
        builder.addSamples(samples, steps);
        return steps;
    }

    /** A step's values, in the order of the shared table's step lines. */
    std::vector<double> toValues(const OdometryStep &step) {
        return {step.startTimeSeconds, step.endTimeSeconds, step.motion.x(), step.motion.y(), step.motion.rotation().yaw(),
                step.standardDeviations.x, step.standardDeviations.yaw, step.wheelYawChangeRadians, step.kinematicResidualMeters,
                step.isCollisionDetected ? 1.0 : 0.0, step.isGyroJump ? 1.0 : 0.0, step.gyroYawChangeRadians};
    }

    bool hasSameBits(const std::vector<double> &first, const std::vector<double> &second) {
        return first.size() == second.size() && std::memcmp(first.data(), second.data(), first.size() * sizeof(double)) == 0;
    }

    std::vector<std::string> split(const std::string &text, char separator) {
        std::vector<std::string> parts;
        std::stringstream stream(text);
        std::string part;
        while (std::getline(stream, part, separator))
            parts.push_back(part);
        return parts;
    }

    /**
     * @return the lines of a table in the core's test data that the Java tests read too, without its comment lines. The folder is the
     * source tree's, or the one the environment names, for a test program that runs on another machine than the one that built it.
     */
    std::vector<std::string> readSharedLines(const std::string &fileName) {
        const char *overridingDirectory = std::getenv("GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY");
        const std::string directory = overridingDirectory != nullptr && *overridingDirectory != '\0' ? overridingDirectory
                                                                                                      : GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY;
        std::ifstream file(directory + "/" + fileName);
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

    double parseNumber(const std::string &text) {
        return text == "NaN" ? std::numeric_limits<double>::quiet_NaN() : std::strtod(text.c_str(), nullptr);
    }

    /** One scenario of the shared table as it is replayed: its builder, the samples waiting for the next call, and what was compared. */
    struct TableScenario {
        std::string name;
        std::unique_ptr<SwerveOdometryStepBuilder> builder;
        std::vector<SwerveOdometrySample> waitingSamples;
        std::vector<OdometryStep> steps;
        size_t comparedStepCount = 0;

        void flush() {
            if (builder != nullptr && !waitingSamples.empty())
                builder->addSamples(waitingSamples, steps);
            waitingSamples.clear();
        }
    };

    /** A scenario line is "scenario,<name>,<field=value;...>,<x:y;x:y;...>": the config's changed fields and the module locations. */
    TableScenario startScenario(const std::vector<std::string> &fields) {
        std::array<double, OdometryStepConfig::FIELD_COUNT> values = OdometryStepConfig().toValues();
        for (const std::string &assignment : split(fields.at(2), ';')) {
            const std::vector<std::string> nameAndValue = split(assignment, '=');
            for (size_t i = 0; i < OdometryStepConfig::FIELD_COUNT; i++)
                if (nameAndValue.at(0) == OdometryStepConfig::getFieldNames()[i])
                    values[i] = nameAndValue.at(1) == "true" ? 1 : parseNumber(nameAndValue.at(1));
        }
        std::vector<SwerveModuleLocation> moduleLocations;
        for (const std::string &location : split(fields.at(3), ';')) {
            const std::vector<std::string> coordinates = split(location, ':');
            moduleLocations.push_back({parseNumber(coordinates.at(0)), parseNumber(coordinates.at(1))});
        }
        TableScenario scenario;
        scenario.name = fields.at(1);
        scenario.builder = std::make_unique<SwerveOdometryStepBuilder>(moduleLocations, OdometryStepConfig::fromValues(values));
        return scenario;
    }

    /** A sample line is "sample,<time>,<gyro yaw>,<pitch>,<roll>,<acceleration>,<distance>,<angle>,...", a distance and an angle per module. */
    SwerveOdometrySample parseSample(const std::vector<std::string> &fields) {
        SwerveOdometrySample sample;
        sample.timeSeconds = parseNumber(fields.at(1));
        sample.setGyroYaw(parseNumber(fields.at(2)));
        sample.pitchDegrees = parseNumber(fields.at(3));
        sample.rollDegrees = parseNumber(fields.at(4));
        sample.horizontalAccelerationG = parseNumber(fields.at(5));
        for (size_t i = 6; i + 1 < fields.size(); i += 2)
            sample.modulePositions.push_back({parseNumber(fields[i]), PlanarRotation::fromRadians(parseNumber(fields[i + 1]))});
        return sample;
    }
}

TEST(SwerveOdometryStepBuilderTest, straightDriveGivesTheModulesDisplacementAndTheFormulasNoise) {
    const OdometryStepConfig config;
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, config);
    const std::vector<OdometryStep> steps = buildSteps(builder, {createSample(1, 0.2, 0, 0.5), createSample(1.004, 0.2, 0.01, 0.5)});

    ASSERT_EQ(1u, steps.size());
    EXPECT_DOUBLE_EQ(1, steps[0].startTimeSeconds);
    EXPECT_DOUBLE_EQ(1.004, steps[0].endTimeSeconds);
    EXPECT_NEAR(0.01 * std::cos(0.5), steps[0].motion.x(), 1e-15);
    EXPECT_NEAR(0.01 * std::sin(0.5), steps[0].motion.y(), 1e-15);
    EXPECT_NEAR(0, steps[0].motion.rotation().yaw(), 1e-15);
    EXPECT_NEAR(0, steps[0].wheelYawChangeRadians, 1e-15);
    EXPECT_NEAR(0, steps[0].kinematicResidualMeters, 1e-15);
    EXPECT_NEAR(config.calculateTranslationStandardDeviationMeters(0.004, 0.01, 0, 0, false), steps[0].standardDeviations.x, 1e-12);
    EXPECT_NEAR(config.calculateRotationStandardDeviationRadians(0.004, 0, false, false), steps[0].standardDeviations.yaw, 1e-12);
    EXPECT_FALSE(steps[0].isGyroJump);
    EXPECT_FALSE(steps[0].isCollisionDetected);
}

TEST(SwerveOdometryStepBuilderTest, rotationIsTheGyrosAndTheWheelsYawIsReported) {
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig());
    const std::vector<OdometryStep> steps = buildSteps(builder, {createSpinSample(1, 3.1, 0), createSpinSample(1.004, -3.1, 0.09)});

    ASSERT_EQ(1u, steps.size());
    EXPECT_NEAR(2 * PI - 6.2, steps[0].motion.rotation().yaw(), 1e-12);
    EXPECT_NEAR(0.09, steps[0].wheelYawChangeRadians, 1e-12);
    EXPECT_NEAR(0, std::hypot(steps[0].motion.x(), steps[0].motion.y()), 1e-12);
    EXPECT_NEAR(std::abs(0.09 - (2 * PI - 6.2)), builder.getLatestYawMismatchRadians(), 1e-12);
}

TEST(SwerveOdometryStepBuilderTest, everyStepCarriesWhatTheGyroAndEachModuleRead) {
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig());
    const std::vector<OdometryStep> steps = buildSteps(builder, {createSample(1, 0.2, 0.5, 0.1), createSample(1.004, 0.23, 0.51, 0.4)});

    ASSERT_EQ(1u, steps.size());
    EXPECT_NEAR(0.03, steps[0].gyroYawChangeRadians, 1e-12);
    ASSERT_EQ(MODULE_LOCATIONS.size(), steps[0].moduleReadings.size());
    for (const SwerveModuleReading &reading : steps[0].moduleReadings) {
        EXPECT_DOUBLE_EQ(0.51 - 0.5, reading.driveDistanceChangeMeters);
        EXPECT_DOUBLE_EQ(0.1, reading.startSteeringAngleRadians);
        EXPECT_DOUBLE_EQ(0.4, reading.endSteeringAngleRadians);
    }
}

TEST(SwerveOdometryStepBuilderTest, unusableSamplesAreSkippedAndTheNextStepSpansThem) {
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig());
    SwerveOdometrySample notFinite = createSample(1.002, 0, 0.005, 0);
    notFinite.modulePositions[2].distanceMeters = std::numeric_limits<double>::quiet_NaN();
    SwerveOdometrySample missingModule = createSample(1.003, 0, 0.005, 0);
    missingModule.modulePositions.pop_back();
    const std::vector<OdometryStep> steps = buildSteps(builder, {
            createSample(1, 0, 0, 0), notFinite, missingModule, createSample(1, 0, 0.007, 0), createSample(1.004, 0, 0.01, 0)});

    ASSERT_EQ(1u, steps.size());
    EXPECT_DOUBLE_EQ(1, steps[0].startTimeSeconds);
    EXPECT_DOUBLE_EQ(1.004, steps[0].endTimeSeconds);
    EXPECT_NEAR(0.01, steps[0].motion.x(), 1e-15);
    EXPECT_EQ(3, builder.getDroppedSampleCount());
}

TEST(SwerveOdometryStepBuilderTest, stepSpansTwoCalls) {
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig());
    EXPECT_TRUE(buildSteps(builder, {createSample(1, 0, 0, 0)}).empty());
    const std::vector<OdometryStep> steps = buildSteps(builder, {createSample(1.004, 0, 0.01, 0)});
    ASSERT_EQ(1u, steps.size());
    EXPECT_NEAR(0.01, steps[0].motion.x(), 1e-15);
}

TEST(SwerveOdometryStepBuilderTest, gyroJumpTakesTheWheelsRotation) {
    const OdometryStepConfig config;
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, config);
    builder.expectGyroJump(1.004);
    const std::vector<OdometryStep> steps = buildSteps(builder, {
            createSpinSample(1, 0, 0), createSpinSample(1.004, 0.1, 0.001), createSpinSample(1.008, 0.2, 0.002)});

    ASSERT_EQ(2u, steps.size());
    EXPECT_TRUE(steps[0].isGyroJump);
    EXPECT_NEAR(0.001, steps[0].motion.rotation().yaw(), 1e-12);
    EXPECT_NEAR(0.1, steps[0].gyroYawChangeRadians, 1e-12) << "the gyro's own change holds the jump";
    EXPECT_NEAR(config.calculateRotationStandardDeviationRadians(0.004, 0.001, true, false), steps[0].standardDeviations.yaw, 1e-9);
    // The expected jump was used up, and the second step's mismatch is under the unexpected jump's threshold.
    EXPECT_FALSE(steps[1].isGyroJump);
    EXPECT_NEAR(0.1, steps[1].motion.rotation().yaw(), 1e-12);
    EXPECT_EQ(1, builder.getGyroJumpCount());
}

TEST(SwerveOdometryStepBuilderTest, collisionIsHeldAndMultipliesTheNoise) {
    const OdometryStepConfig config;
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, config);
    SwerveOdometrySample tilted = createSample(1.004, 0, 0, 0);
    tilted.pitchDegrees = 9;
    const std::vector<OdometryStep> steps = buildSteps(builder, {
            createSample(1, 0, 0, 0), tilted, createSample(1.2, 0, 0, 0), createSample(1.3, 0, 0, 0)});

    ASSERT_EQ(3u, steps.size());
    EXPECT_TRUE(steps[0].isCollisionDetected);
    EXPECT_TRUE(steps[1].isCollisionDetected);
    EXPECT_FALSE(steps[2].isCollisionDetected);
    EXPECT_NEAR(config.calculateTranslationStandardDeviationMeters(0.004, 0, 0, 0, true), steps[0].standardDeviations.x, 1e-12);
    EXPECT_TRUE(builder.wasCollisionDetected());
}

TEST(SwerveOdometryStepBuilderTest, midpointAngleGivesTheChordOfTheArcAModuleDrove) {
    OdometryStepConfig config;
    config.isMidpointSteeringAngleEnabled = true;
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, config);
    // The steering angle crosses the wrap, so the midpoint is on the shorter way around: at pi.
    const std::vector<OdometryStep> steps = buildSteps(builder, {createSample(1, 0, 0, PI - 0.1), createSample(1.004, 0, 0.01, -PI + 0.1)});

    ASSERT_EQ(1u, steps.size());
    EXPECT_NEAR(-0.01 * std::sin(0.1) / 0.1, steps[0].motion.x(), 1e-12);
    EXPECT_NEAR(0, steps[0].motion.y(), 1e-12);
}

TEST(SwerveOdometryStepBuilderTest, aSteeringJumpPastAQuarterTurnIsTakenAlongTheEndAngle) {
    OdometryStepConfig config;
    config.isMidpointSteeringAngleEnabled = true;
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, config);
    const std::vector<OdometryStep> steps = buildSteps(builder, {createSample(1, 0, 0, 0), createSample(1.004, 0, 0.01, 2)});

    ASSERT_EQ(1u, steps.size());
    EXPECT_NEAR(0.01 * std::cos(2), steps[0].motion.x(), 1e-15);
    EXPECT_NEAR(0.01 * std::sin(2), steps[0].motion.y(), 1e-15);
}

TEST(SwerveOdometryStepBuilderTest, slipRejectionKeepsASpinningWheelOutOfTheTranslation) {
    OdometryStepConfig config;
    SwerveOdometrySample end = createSample(1.004, 0, 0.01, 0);
    end.modulePositions[1].distanceMeters = 0.05;

    SwerveOdometryStepBuilder plainBuilder(MODULE_LOCATIONS, config);
    const std::vector<OdometryStep> plainSteps = buildSteps(plainBuilder, {createSample(1, 0, 0, 0), end});
    config.moduleSlipRejectionSpeedMetersPerSecond = 0.5;
    SwerveOdometryStepBuilder rejectingBuilder(MODULE_LOCATIONS, config);
    const std::vector<OdometryStep> rejectingSteps = buildSteps(rejectingBuilder, {createSample(1, 0, 0, 0), end});

    ASSERT_EQ(1u, plainSteps.size());
    ASSERT_EQ(1u, rejectingSteps.size());
    EXPECT_NEAR(0.02, plainSteps[0].motion.x(), 1e-12);
    EXPECT_NEAR(0.01, rejectingSteps[0].motion.x(), 1e-4);
    // The signals the offline tools read, and the noise that follows from them, stay those of the fit of all modules.
    EXPECT_DOUBLE_EQ(plainSteps[0].kinematicResidualMeters, rejectingSteps[0].kinematicResidualMeters);
    EXPECT_DOUBLE_EQ(plainSteps[0].wheelYawChangeRadians, rejectingSteps[0].wheelYawChangeRadians);
}

TEST(SwerveOdometryStepBuilderTest, slipRejectionNeedsThreeModules) {
    OdometryStepConfig config;
    config.moduleSlipRejectionSpeedMetersPerSecond = 0.5;
    const std::vector<SwerveModuleLocation> twoModules = {{0.3, 0}, {-0.3, 0}};
    SwerveOdometryStepBuilder builder(twoModules, config);
    SwerveOdometrySample start, end;
    start.timeSeconds = 1;
    start.setGyroYaw(0);
    start.modulePositions.assign(2, {0, PlanarRotation::fromRadians(0)});
    end = start;
    end.timeSeconds = 1.004;
    end.modulePositions[0].distanceMeters = 0.01;
    end.modulePositions[1].distanceMeters = 0.05;

    const std::vector<OdometryStep> steps = buildSteps(builder, {start, end});

    ASSERT_EQ(1u, steps.size());
    EXPECT_NEAR(0.03, steps[0].motion.x(), 1e-12) << "the fit of both modules";
}

TEST(SwerveOdometryStepBuilderTest, configThatCannotBeUsedIsRefused) {
    OdometryStepConfig config;
    config.rotationStandardDeviationFloorRadiansPerSquareRootSecond = 0;
    EXPECT_THROW(SwerveOdometryStepBuilder(MODULE_LOCATIONS, config), std::invalid_argument);
    std::string errorMessage;
    EXPECT_FALSE(config.isValid(errorMessage));
    EXPECT_EQ("OdometryStepConfig.rotationStandardDeviationFloorRadiansPerSquareRootSecond must be above zero, not 0", errorMessage);

    config = OdometryStepConfig();
    config.moduleSlipRejectionSpeedMetersPerSecond = -1;
    EXPECT_FALSE(config.isValid(errorMessage));
    EXPECT_NE(std::string::npos, errorMessage.find("moduleSlipRejectionSpeedMetersPerSecond must be zero or more"));
}

TEST(SwerveOdometryStepBuilderTest, aFitMatrixOfTheWrongSizeIsRefused) {
    EXPECT_THROW(SwerveOdometryStepBuilder(MODULE_LOCATIONS, OdometryStepConfig(), {1, 0, 0}), std::invalid_argument);
}

/**
 * A caller's own fit matrix is used as it is: here one that takes the first module's displacement as the chassis's.
 */
TEST(SwerveOdometryStepBuilderTest, aGivenFitMatrixReplacesThePseudoInverse) {
    std::vector<double> firstModuleOnly(3 * 2 * MODULE_LOCATIONS.size(), 0);
    firstModuleOnly[0] = 1;
    firstModuleOnly[2 * MODULE_LOCATIONS.size() + 1] = 1;
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig(), firstModuleOnly);
    SwerveOdometrySample end = createSample(1.004, 0, 0.01, 0);
    end.modulePositions[0].distanceMeters = 0.03;

    const std::vector<OdometryStep> steps = buildSteps(builder, {createSample(1, 0, 0, 0), end});

    ASSERT_EQ(1u, steps.size());
    EXPECT_DOUBLE_EQ(0.03, steps[0].motion.x());
}

/**
 * The offline tools build a log's steps again from the readings the steps carry. With the config the steps were built with, that gives
 * the same steps to the last bit, gyro jumps and collisions included.
 */
TEST(SwerveOdometryStepBuilderTest, rebuildingAStepFromItsReadingsGivesTheSameStep) {
    for (const bool isMidpointSteeringAngleEnabled : {false, true}) {
        OdometryStepConfig config;
        config.isMidpointSteeringAngleEnabled = isMidpointSteeringAngleEnabled;
        config.moduleSlipRejectionSpeedMetersPerSecond = isMidpointSteeringAngleEnabled ? 0.5 : 0;
        SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, config);
        std::mt19937 random(7);
        std::normal_distribution<double> noise(0, 1);
        std::vector<SwerveOdometrySample> samples;
        SwerveOdometrySample sample = createSample(1, 0, 0, 0);
        for (int i = 0; i < 200; i++) {
            sample.timeSeconds += 0.004;
            sample.setGyroYaw(sample.gyroYaw.radians + 0.01 * noise(random) + (i == 50 ? 2 : 0));
            sample.pitchDegrees = i == 100 ? 9 : 0;
            for (SwerveModulePosition &position : sample.modulePositions)
                position = {position.distanceMeters + 0.012 + 0.002 * noise(random),
                            PlanarRotation::fromRadians(position.steeringAngle.radians + 0.05 * noise(random))};
            samples.push_back(sample);
        }
        const std::vector<OdometryStep> steps = buildSteps(builder, samples);
        ASSERT_EQ(199u, steps.size());
        ASSERT_EQ(1, builder.getGyroJumpCount());

        SwerveOdometryStepBuilder rebuilder(MODULE_LOCATIONS, config);
        for (const OdometryStep &step : steps) {
            OdometryStep rebuilt = step;
            ASSERT_TRUE(rebuilder.rebuildStep(rebuilt));
            EXPECT_TRUE(hasSameBits(toValues(step), toValues(rebuilt))) << step.startTimeSeconds;
            EXPECT_EQ(step.moduleReadings.size(), rebuilt.moduleReadings.size());
        }
    }
}

TEST(SwerveOdometryStepBuilderTest, rebuildingWithAnotherConfigChangesTheMotionAndKeepsTheFlags) {
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig());
    SwerveOdometrySample end = createSample(1.004, 0, 0.01, 0.2);
    end.pitchDegrees = 9;
    OdometryStep step = buildSteps(builder, {createSample(1, 0, 0, 0), end}).at(0);
    const double endAngleXMeters = step.motion.x();
    OdometryStepConfig midpointConfig;
    midpointConfig.isMidpointSteeringAngleEnabled = true;
    midpointConfig.translationStandardDeviationPerMeter = 0.5;
    SwerveOdometryStepBuilder rebuilder(MODULE_LOCATIONS, midpointConfig);

    ASSERT_TRUE(rebuilder.rebuildStep(step));

    EXPECT_NEAR(0.01 * std::sin(0.1) / 0.1 * std::cos(0.1), step.motion.x(), 1e-12);
    EXPECT_GT(step.motion.x(), endAngleXMeters);
    EXPECT_TRUE(step.isCollisionDetected) << "the collision is the logged step's: the gyro's tilt is not in it";
    EXPECT_NEAR(midpointConfig.calculateTranslationStandardDeviationMeters(0.004, 0.01 * std::sin(0.1) / 0.1, 0, 0, true),
                step.standardDeviations.x, 1e-12);
    EXPECT_DOUBLE_EQ(1, step.startTimeSeconds);
    EXPECT_DOUBLE_EQ(1.004, step.endTimeSeconds);
}

TEST(SwerveOdometryStepBuilderTest, aStepWithoutReadingsIsNotRebuilt) {
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig());
    OdometryStep step;
    step.startTimeSeconds = 1;
    step.endTimeSeconds = 1.02;
    step.motion = gtsam::Pose3(gtsam::Rot3::Yaw(0.05), gtsam::Point3(0.03, 0.04, 0));
    EXPECT_FALSE(builder.rebuildStep(step)) << "no readings";
    EXPECT_DOUBLE_EQ(0.03, step.motion.x());

    step.gyroYawChangeRadians = 0.05;
    step.moduleReadings.assign(3, SwerveModuleReading());
    EXPECT_FALSE(builder.rebuildStep(step)) << "readings of another drivetrain";

    step.moduleReadings.assign(4, SwerveModuleReading());
    step.moduleReadings[1].endSteeringAngleRadians = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(builder.rebuildStep(step)) << "a reading that is not finite";
    EXPECT_DOUBLE_EQ(0.03, step.motion.x());
}

/**
 * The step builder's golden table, which the Java library's tests replay too: samples, the calls that expect a gyro jump, and the steps
 * the Java step builder made from them, with the default config and with each option. The two languages take a sine and a cosine from
 * different libraries, so the steps agree to rounding, not to the last bit.
 */
TEST(SwerveOdometryStepBuilderTest, stepsMatchTheTableTheJavaLibraryShares) {
    constexpr double TOLERANCE = 1e-12;
    TableScenario scenario;
    size_t scenarioCount = 0, stepCount = 0, gyroJumpCount = 0, collisionCount = 0;
    for (const std::string &line : readSharedLines("swerve-odometry-steps.csv")) {
        const std::vector<std::string> fields = split(line, ',');
        if (fields[0] == "scenario") {
            scenario.flush();
            EXPECT_EQ(scenario.steps.size(), scenario.comparedStepCount) << scenario.name << " built steps the table does not have";
            scenario = startScenario(fields);
            scenarioCount++;
        } else if (fields[0] == "sample") {
            scenario.waitingSamples.push_back(parseSample(fields));
        } else if (fields[0] == "expectGyroJump") {
            scenario.flush();
            scenario.builder->expectGyroJump(parseNumber(fields.at(1)));
        } else if (fields[0] == "step") {
            scenario.flush();
            ASSERT_LT(scenario.comparedStepCount, scenario.steps.size()) << scenario.name << " is missing a step of the table";
            const std::vector<double> values = toValues(scenario.steps[scenario.comparedStepCount++]);
            ASSERT_EQ(values.size() + 1, fields.size());
            for (size_t i = 0; i < values.size(); i++)
                EXPECT_NEAR(parseNumber(fields[i + 1]), values[i], TOLERANCE) << scenario.name << ", the step starting at " << fields[1]
                                                                             << ", value " << i;
            stepCount++;
            gyroJumpCount += values[10] != 0;
            collisionCount += values[9] != 0;
        }
    }
    scenario.flush();
    EXPECT_EQ(scenario.steps.size(), scenario.comparedStepCount) << scenario.name << " built steps the table does not have";
    EXPECT_GE(scenarioCount, 6u);
    EXPECT_GT(stepCount, 300u);
    EXPECT_GT(gyroJumpCount, 5u);
    EXPECT_GT(collisionCount, 10u);
}

TEST(OdometryStepConfigTest, fieldsAreThoseOfTheListTheJavaConfigIsCheckedAgainst) {
    const std::vector<std::string> names = readSharedLines("odometry-step-config-fields.csv");
    ASSERT_EQ(OdometryStepConfig::FIELD_COUNT, names.size());
    for (size_t i = 0; i < names.size(); i++)
        EXPECT_EQ(names[i], OdometryStepConfig::getFieldNames()[i]) << "the list's order is the order the fields are declared in";
}

TEST(OdometryStepConfigTest, valuesGoThroughTheirListUnchanged) {
    std::array<double, OdometryStepConfig::FIELD_COUNT> values{};
    for (size_t i = 0; i < values.size(); i++)
        values[i] = OdometryStepConfig::isFlag(i) ? 1 : 0.25 + static_cast<double>(i);

    const OdometryStepConfig config = OdometryStepConfig::fromValues(values);

    EXPECT_EQ(values, config.toValues());
    EXPECT_DOUBLE_EQ(0.25, config.translationStandardDeviationFloorMetersPerSquareRootSecond);
    EXPECT_DOUBLE_EQ(13.25, config.collisionStandardDeviationFactor);
    EXPECT_TRUE(config.isMidpointSteeringAngleEnabled);
    EXPECT_DOUBLE_EQ(15.25, config.moduleSlipRejectionSpeedMetersPerSecond);
    EXPECT_EQ(0, OdometryStepConfig().toValues()[14]);
}

/**
 * The formula matches the table the Java library's formula is checked against too, so a fitted value means the same in robot code.
 */
TEST(OdometryStepConfigTest, noiseFormulaMatchesTheTableTheJavaLibraryShares) {
    const OdometryStepConfig config;
    const std::vector<std::string> lines = readSharedLines("odometry-noise-formula.csv");
    ASSERT_GT(lines.size(), 2u);
    for (size_t i = 1; i < lines.size(); i++) {
        const std::vector<std::string> row = split(lines[i], ',');
        ASSERT_EQ(9u, row.size());
        const bool isGyroJump = row[5] == "1", isCollision = row[6] == "1";
        EXPECT_NEAR(parseNumber(row[7]), config.calculateTranslationStandardDeviationMeters(
                parseNumber(row[0]), parseNumber(row[1]), parseNumber(row[3]), parseNumber(row[4]), isCollision), 1e-15) << i;
        EXPECT_NEAR(parseNumber(row[8]), config.calculateRotationStandardDeviationRadians(
                parseNumber(row[0]), parseNumber(row[2]), isGyroJump, isCollision), 1e-15) << i;
    }
}

TEST(FdlibmMathTest, exactCasesAreExact) {
    EXPECT_EQ(5.0, fdlibm::hypot(3, 4));
    EXPECT_EQ(5.0, fdlibm::hypot(-3, 4));
    EXPECT_EQ(2.5, fdlibm::hypot(0, -2.5));
    EXPECT_EQ(std::numeric_limits<double>::infinity(), fdlibm::hypot(std::numeric_limits<double>::infinity(), 1));
    EXPECT_TRUE(std::isnan(fdlibm::hypot(std::numeric_limits<double>::quiet_NaN(), 1)));
    EXPECT_EQ(0.0, fdlibm::atan2(0, 1));
    EXPECT_TRUE(std::signbit(fdlibm::atan2(-0.0, 1)));
    EXPECT_EQ(PI, fdlibm::atan2(0, -1));
    EXPECT_EQ(-PI, fdlibm::atan2(-0.0, -1));
    EXPECT_EQ(PI / 2, fdlibm::atan2(1, 0));
    EXPECT_EQ(PI / 4, fdlibm::atan2(1, 1));
    EXPECT_NEAR(-3 * PI / 4, fdlibm::atan2(-1, -1), 1e-15);
    EXPECT_TRUE(std::isnan(fdlibm::atan2(std::numeric_limits<double>::quiet_NaN(), 1)));
}

/**
 * Both are within a unit in the last place of the true value, as the platform's own are, so the two agree to a few such units.
 */
TEST(FdlibmMathTest, valuesAgreeWithThePlatformsToRounding) {
    std::mt19937 random(11);
    std::uniform_real_distribution<double> exponent(-12, 12), sign(-1, 1);
    for (int i = 0; i < 100000; i++) {
        const double x = std::copysign(std::pow(10.0, exponent(random)), sign(random));
        const double y = std::copysign(std::pow(10.0, exponent(random)), sign(random));
        const double length = std::hypot(x, y), angle = std::atan2(y, x);
        ASSERT_NEAR(length, fdlibm::hypot(x, y), 4 * std::numeric_limits<double>::epsilon() * length) << x << ", " << y;
        ASSERT_NEAR(angle, fdlibm::atan2(y, x), 4 * std::numeric_limits<double>::epsilon() * std::abs(angle)) << x << ", " << y;
    }
}

/**
 * A robot loop's samples go to the native builder as one array of numbers, and its step fits come back as one, in the layouts the Java
 * library writes and reads.
 */
TEST(SwerveStepArraysTest, samplesAreReadFromTheirNumbers) {
    const size_t moduleCount = 2;
    const std::vector<double> values = {
            // The first sample: time, gyro cosine and sine, inverse gyro cosine and sine, pitch, roll, acceleration, then two modules.
            1.5, 0.8, 0.6, 0.8, -0.6, 3, std::numeric_limits<double>::quiet_NaN(), 0.4,
            10, 0.25, 0.9, 0.1, 11, -0.5, 0.7, -0.2,
            1.504, 1, 0, 1, 0, 0, 0, 0,
            10.1, 0.3, 0.9, 0.2, 11.1, -0.4, 0.7, -0.3
    };
    ASSERT_EQ(2 * SwerveStepArrays::getSampleSize(moduleCount), values.size());
    std::vector<SwerveOdometrySample> samples(5);

    ASSERT_TRUE(SwerveStepArrays::decodeSamples(values.data(), values.size(), 2, moduleCount, samples));

    ASSERT_EQ(2u, samples.size());
    EXPECT_EQ(1.5, samples[0].timeSeconds);
    EXPECT_EQ(0.8, samples[0].gyroYaw.cosine);
    EXPECT_EQ(0.6, samples[0].gyroYaw.sine);
    EXPECT_EQ(-0.6, samples[0].inverseGyroYaw.sine);
    EXPECT_EQ(3, samples[0].pitchDegrees);
    EXPECT_TRUE(std::isnan(samples[0].rollDegrees));
    EXPECT_EQ(0.4, samples[0].horizontalAccelerationG);
    ASSERT_EQ(moduleCount, samples[0].modulePositions.size());
    EXPECT_EQ(11, samples[0].modulePositions[1].distanceMeters);
    EXPECT_EQ(-0.5, samples[0].modulePositions[1].steeringAngle.radians);
    EXPECT_EQ(0.7, samples[0].modulePositions[1].steeringAngle.cosine);
    EXPECT_EQ(-0.2, samples[0].modulePositions[1].steeringAngle.sine);
    EXPECT_EQ(1.504, samples[1].timeSeconds);
    EXPECT_EQ(10.1, samples[1].modulePositions[0].distanceMeters);

    EXPECT_FALSE(SwerveStepArrays::decodeSamples(values.data(), values.size(), 3, moduleCount, samples)) << "fewer numbers than 3 samples take";
    EXPECT_TRUE(SwerveStepArrays::decodeSamples(values.data(), values.size(), 1, moduleCount, samples)) << "an array longer than its samples";
    EXPECT_EQ(1u, samples.size());
}

TEST(SwerveStepArraysTest, fitsAreWrittenAsNumbers) {
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, OdometryStepConfig());
    SwerveOdometrySample dropped = createSample(1.002, 0, 0, 0);
    dropped.timeSeconds = std::numeric_limits<double>::quiet_NaN();
    SwerveOdometrySample tilted = createSample(1.004, 0.03, 0.01, 0.2);
    tilted.pitchDegrees = 9;
    std::vector<SwerveStepFit> fits;
    builder.fitSamples({createSample(1, 0, 0, 0.1), dropped, tilted, createSample(1.008, 0.03, 0.02, 0.2)}, fits);
    ASSERT_EQ(2u, fits.size());
    std::vector<double> values = {99};

    SwerveStepArrays::encodeFits(builder, fits, values);

    const size_t fitSize = SwerveStepArrays::FIT_HEADER_SIZE + SwerveStepArrays::MODULE_READING_SIZE * MODULE_LOCATIONS.size();
    ASSERT_EQ(SwerveStepArrays::FITS_HEADER_SIZE + 2 * fitSize, values.size());
    EXPECT_EQ(2, values[0]);
    EXPECT_EQ(builder.getLatestKinematicResidualMeters(), values[1]);
    EXPECT_EQ(builder.getLatestYawMismatchRadians(), values[2]);
    EXPECT_EQ(1, values[3]) << "a collision was detected in the call";
    EXPECT_EQ(1, values[4]) << "one sample was dropped";
    EXPECT_EQ(0, values[5]);
    const double *first = values.data() + SwerveStepArrays::FITS_HEADER_SIZE;
    EXPECT_EQ(1, first[0]);
    EXPECT_EQ(1.004, first[1]);
    EXPECT_EQ(fits[0].twist.xMeters, first[2]);
    EXPECT_EQ(fits[0].twist.yMeters, first[3]);
    EXPECT_EQ(fits[0].twist.yawRadians, first[4]);
    EXPECT_EQ(fits[0].wheelYawChangeRadians, first[5]);
    EXPECT_EQ(fits[0].kinematicResidualMeters, first[6]);
    EXPECT_EQ(fits[0].yawMismatchRadians, first[7]);
    EXPECT_EQ(1, first[8]);
    EXPECT_EQ(0, first[9]);
    EXPECT_EQ(fits[0].gyroYawChangeRadians, first[10]);
    EXPECT_EQ(0.01, first[11]) << "the first module's drive distance change";
    EXPECT_EQ(0.1, first[12]);
    EXPECT_EQ(0.2, first[13]);
    EXPECT_EQ(1.004, first[fitSize]) << "the second step starts where the first ended";
}

/**
 * A step finished from its fit is the step the builder makes from the samples in one go.
 */
TEST(SwerveStepArraysTest, aFitFinishedIsTheStep) {
    const std::vector<SwerveOdometrySample> samples = {createSample(1, 0, 0, 0.1), createSample(1.004, 0.03, 0.01, 0.2)};
    SwerveOdometryStepBuilder stepBuilder(MODULE_LOCATIONS, OdometryStepConfig()), fitBuilder(MODULE_LOCATIONS, OdometryStepConfig());
    std::vector<SwerveStepFit> fits;

    fitBuilder.fitSamples(samples, fits);

    ASSERT_EQ(1u, fits.size());
    EXPECT_TRUE(hasSameBits(toValues(buildSteps(stepBuilder, samples).at(0)), toValues(fitBuilder.createStep(fits[0]))));
    EXPECT_EQ(MODULE_LOCATIONS.size(), fitBuilder.createStep(fits[0]).moduleReadings.size());
}
