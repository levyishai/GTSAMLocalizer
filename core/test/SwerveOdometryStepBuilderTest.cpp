#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using gtsamlocalizer::OdometryStep;
using gtsamlocalizer::OdometryStepConfig;
using gtsamlocalizer::SwerveModuleLocation;
using gtsamlocalizer::SwerveOdometrySample;
using gtsamlocalizer::SwerveOdometryStepBuilder;

namespace {
    constexpr double PI = 3.14159265358979323846;
    const std::vector<SwerveModuleLocation> MODULE_LOCATIONS = {{0.3, 0.25}, {0.3, -0.25}, {-0.3, 0.25}, {-0.3, -0.25}};

    /** A sample whose modules all read the same distance and angle. */
    SwerveOdometrySample createSample(double timeSeconds, double gyroYawRadians, double distanceMeters, double angleRadians) {
        SwerveOdometrySample sample;
        sample.timeSeconds = timeSeconds;
        sample.gyroYawRadians = gyroYawRadians;
        sample.modulePositions.assign(MODULE_LOCATIONS.size(), {distanceMeters, angleRadians});
        return sample;
    }

    /** A sample of the robot turning in place: every module steers along its circle, and has driven the arc of the given yaw. */
    SwerveOdometrySample createSpinSample(double timeSeconds, double gyroYawRadians, double wheelYawRadians) {
        SwerveOdometrySample sample = createSample(timeSeconds, gyroYawRadians, 0, 0);
        for (size_t i = 0; i < MODULE_LOCATIONS.size(); i++) {
            const SwerveModuleLocation &location = MODULE_LOCATIONS[i];
            sample.modulePositions[i] = {wheelYawRadians * std::hypot(location.xMeters, location.yMeters),
                                         std::atan2(location.xMeters, -location.yMeters)};
        }
        return sample;
    }

    std::vector<OdometryStep> buildSteps(SwerveOdometryStepBuilder &builder, const std::vector<SwerveOdometrySample> &samples) {
        std::vector<OdometryStep> steps;
        builder.addSamples(samples, steps);
        return steps;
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

TEST(SwerveOdometryStepBuilderTest, midpointAngleFollowsAModuleThatSteersWhileItDrives) {
    OdometryStepConfig config;
    config.isMidpointSteeringAngleEnabled = true;
    SwerveOdometryStepBuilder builder(MODULE_LOCATIONS, config);
    // The steering angle crosses the wrap, so the midpoint is on the shorter way around: at pi.
    const std::vector<OdometryStep> steps = buildSteps(builder, {createSample(1, 0, 0, PI - 0.1), createSample(1.004, 0, 0.01, -PI + 0.1)});

    ASSERT_EQ(1u, steps.size());
    EXPECT_NEAR(-0.01, steps[0].motion.x(), 1e-12);
    EXPECT_NEAR(0, steps[0].motion.y(), 1e-12);
}

TEST(SwerveOdometryStepBuilderTest, slipRejectionKeepsASpinningWheelOutOfTheTranslation) {
    OdometryStepConfig config;
    SwerveOdometrySample end = createSample(1.004, 0, 0.01, 0);
    end.modulePositions[1].distanceMeters = 0.05;

    SwerveOdometryStepBuilder plainBuilder(MODULE_LOCATIONS, config);
    const std::vector<OdometryStep> plainSteps = buildSteps(plainBuilder, {createSample(1, 0, 0, 0), end});
    config.moduleSlipRobustScaleMeters = 0.002;
    SwerveOdometryStepBuilder rejectingBuilder(MODULE_LOCATIONS, config);
    const std::vector<OdometryStep> rejectingSteps = buildSteps(rejectingBuilder, {createSample(1, 0, 0, 0), end});

    ASSERT_EQ(1u, plainSteps.size());
    ASSERT_EQ(1u, rejectingSteps.size());
    EXPECT_NEAR(0.02, plainSteps[0].motion.x(), 1e-12);
    EXPECT_NEAR(0.01, rejectingSteps[0].motion.x(), 1e-4);
    // The signals the offline tools read stay those of the plain fit.
    EXPECT_DOUBLE_EQ(plainSteps[0].kinematicResidualMeters, rejectingSteps[0].kinematicResidualMeters);
    EXPECT_DOUBLE_EQ(plainSteps[0].wheelYawChangeRadians, rejectingSteps[0].wheelYawChangeRadians);
}

TEST(SwerveOdometryStepBuilderTest, configThatCannotBeUsedIsRefused) {
    OdometryStepConfig config;
    config.rotationStandardDeviationFloorRadiansPerSquareRootSecond = 0;
    EXPECT_THROW(SwerveOdometryStepBuilder(MODULE_LOCATIONS, config), std::invalid_argument);
}
