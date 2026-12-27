#include "Commands.h"
#include "SwerveCalibration.h"
#include "TestOutput.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    /** The simulated drive is integrated at this period, and a module's delay is a whole number of them. */
    constexpr double TICK_SECONDS = 0.001;
    constexpr int TICKS_PER_STEP = 20;
    /** The delays reach back before the first step by at most this many ticks. */
    constexpr int LEAD_TICKS = 20;

    /**
     * A swerve robot driving around while it turns both ways, and what its sensors report: 20 ms odometry steps, as the step builder
     * records them.
     */
    struct SwerveDrive {
        std::vector<SwerveModuleLocation> locations = {{0.3, 0.27}, {0.3, -0.27}, {-0.3, 0.27}, {-0.3, -0.27}};
        /** What each module's wheel radius is off by: it drives this many times the distance it reports. */
        std::vector<double> wheelRadiusFactors = {1.012, 0.994, 1.003, 0.991};
        /** What each module's steering angle is off by: its wheel points this much counter-clockwise of the angle it reports. */
        std::vector<double> steeringOffsetsRadians = {0.8 * DEGREES, -0.5 * DEGREES, 0.3 * DEGREES, -1.1 * DEGREES};
        double durationSeconds = 60;
        /** The noise of a step's distance change, of a steering angle and of a step's gyro yaw change. */
        double distanceNoiseMeters = 0.0002;
        double steeringNoiseRadians = 0.001;
        double gyroNoiseRadians = 0.0005;
        /** The gyro reports this many times the yaw the robot turned. */
        double gyroScale = 1;
        /** How much later than the gyro each module is read, in ticks. */
        std::vector<int> moduleDelayTicks = {0, 0, 0, 0};
        double speedMetersPerSecond = 1.2;
        double turnRateRadiansPerSecond = 1.5;
        /** From this time on the first module's steering offset is this much larger, as after its encoder slipped on its shaft. */
        double firstModuleOffsetChangeTimeSeconds = INFINITY;
        double firstModuleOffsetChangeRadians = 0;
        /** One step in this many has the first module's wheel spin: it reports this much more than it drove. 0 for never. */
        int slipPeriodSteps = 0;
        double slipMeters = 0;
        std::uint64_t seed = 1;
    };

    double wrapAngle(double radians) {
        return std::remainder(radians, 2 * PI);
    }

    /** What the robot and one module really did, at every tick. */
    struct TrueMotion {
        std::vector<double> yawRadians;
        /** Per module, the distance its wheel rolled so far and the direction it points. */
        std::vector<std::vector<double>> distancesMeters;
        std::vector<std::vector<double>> steeringAnglesRadians;
    };

    /**
     * Drives the robot: forward and sideways speeds that swing at different rates, so the modules see every direction, while the turn
     * rate swings both ways. A module keeps pointing along its velocity, turning its wheel around rather than steering past a quarter turn.
     */
    TrueMotion simulate(const SwerveDrive &drive) {
        const size_t moduleCount = drive.locations.size();
        const int tickCount = static_cast<int>(std::round(drive.durationSeconds / TICK_SECONDS)) + LEAD_TICKS;
        TrueMotion motion;
        motion.yawRadians.assign(1, 0);
        motion.distancesMeters.assign(moduleCount, {0});
        motion.steeringAnglesRadians.assign(moduleCount, {0});
        for (int tick = 0; tick < tickCount; tick++) {
            const double timeSeconds = tick * TICK_SECONDS;
            const double forwardSpeed = drive.speedMetersPerSecond * std::cos(0.5 * timeSeconds);
            const double sidewaysSpeed = 0.7 * drive.speedMetersPerSecond * std::sin(0.8 * timeSeconds + 1);
            const double turnRate = drive.turnRateRadiansPerSecond * std::sin(0.33 * timeSeconds);
            motion.yawRadians.push_back(motion.yawRadians.back() + turnRate * TICK_SECONDS);
            for (size_t i = 0; i < moduleCount; i++) {
                const double velocityX = forwardSpeed - turnRate * drive.locations[i].yMeters;
                const double velocityY = sidewaysSpeed + turnRate * drive.locations[i].xMeters;
                double directionRadians = std::atan2(velocityY, velocityX);
                const bool isReversed = std::abs(wrapAngle(directionRadians - motion.steeringAnglesRadians[i].back())) > PI / 2;
                if (isReversed)
                    directionRadians = wrapAngle(directionRadians + PI);
                const double speed = std::hypot(velocityX, velocityY) * (isReversed ? -1 : 1);
                motion.steeringAnglesRadians[i].push_back(tick == 0 ? std::atan2(velocityY, velocityX) : directionRadians);
                motion.distancesMeters[i].push_back(motion.distancesMeters[i].back() + (tick == 0 ? std::abs(speed) : speed) * TICK_SECONDS);
            }
        }
        return motion;
    }

    /**
     * @return the drive as a batch file's segment: every step with the gyro's reading and the modules' readings, as the sensors report
     * them, and the module locations in the config
     */
    LogSegment record(const SwerveDrive &drive, const std::string &name = "drive") {
        const TrueMotion motion = simulate(drive);
        const size_t moduleCount = drive.locations.size();
        const int stepCount = static_cast<int>(std::round(drive.durationSeconds / (TICK_SECONDS * TICKS_PER_STEP)));
        simulator::Random random(drive.seed);
        LogSegment segment;
        segment.name = name;
        segment.libraryVersion = "test";
        segment.config.swerveModuleLocations = drive.locations;
        std::vector<double> reportedAnglesRadians(moduleCount);
        const auto reportAngles = [&](int tick) {
            const double timeSeconds = tick * TICK_SECONDS;
            for (size_t i = 0; i < moduleCount; i++) {
                const double offsetChangeRadians = i == 0 && timeSeconds >= drive.firstModuleOffsetChangeTimeSeconds ? drive.firstModuleOffsetChangeRadians : 0;
                const double noiseRadians = random.normal(drive.steeringNoiseRadians);
                const double trueAngleRadians = motion.steeringAnglesRadians[i][static_cast<size_t>(tick - drive.moduleDelayTicks[i])];
                reportedAnglesRadians[i] = wrapAngle(trueAngleRadians - drive.steeringOffsetsRadians[i] - offsetChangeRadians + noiseRadians);
            }
        };
        reportAngles(LEAD_TICKS);
        for (int stepIndex = 0; stepIndex < stepCount; stepIndex++) {
            const int startTick = LEAD_TICKS + stepIndex * TICKS_PER_STEP, endTick = startTick + TICKS_PER_STEP;
            OdometryStep step;
            step.startTimeSeconds = startTick * TICK_SECONDS;
            step.endTimeSeconds = endTick * TICK_SECONDS;
            const double gyroNoiseRadians = random.normal(drive.gyroNoiseRadians);
            step.gyroYawChangeRadians = drive.gyroScale * (motion.yawRadians[static_cast<size_t>(endTick)] - motion.yawRadians[static_cast<size_t>(startTick)]) +
                                        gyroNoiseRadians;
            step.motion = gtsam::Pose3(gtsam::Rot3::Yaw(step.gyroYawChangeRadians), gtsam::Point3::Zero());
            step.moduleReadings.resize(moduleCount);
            for (size_t i = 0; i < moduleCount; i++) {
                const std::vector<double> &distances = motion.distancesMeters[i];
                const double drivenMeters = distances[static_cast<size_t>(endTick - drive.moduleDelayTicks[i])] -
                                            distances[static_cast<size_t>(startTick - drive.moduleDelayTicks[i])];
                const double noiseMeters = random.normal(drive.distanceNoiseMeters);
                const bool isSlipping = i == 0 && drive.slipPeriodSteps > 0 && stepIndex % drive.slipPeriodSteps == 0;
                step.moduleReadings[i].driveDistanceChangeMeters = drivenMeters / drive.wheelRadiusFactors[i] + noiseMeters +
                                                                   (isSlipping ? drive.slipMeters : 0);
                step.moduleReadings[i].startSteeringAngleRadians = reportedAnglesRadians[i];
            }
            reportAngles(endTick);
            for (size_t i = 0; i < moduleCount; i++)
                step.moduleReadings[i].endSteeringAngleRadians = reportedAnglesRadians[i];
            CycleBatch batch;
            batch.cycleID = stepIndex;
            batch.cycleTimeSeconds = step.endTimeSeconds;
            batch.odometry.push_back(step);
            segment.batches.push_back(batch);
        }
        return segment;
    }

    SwerveCalibrationResult calibrate(const SwerveDrive &drive) {
        std::string errorMessage;
        const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({record(drive)}, errorMessage);
        EXPECT_TRUE(result.has_value()) << errorMessage;
        return result.value_or(SwerveCalibrationResult());
    }

    /** @return the factors as the calibration reports them: over their mean */
    std::vector<double> getRelativeFactors(const SwerveDrive &drive) {
        double sum = 0;
        for (const double factor : drive.wheelRadiusFactors)
            sum += factor;
        std::vector<double> relativeFactors;
        for (const double factor : drive.wheelRadiusFactors)
            relativeFactors.push_back(factor * static_cast<double>(drive.wheelRadiusFactors.size()) / sum);
        return relativeFactors;
    }

    void expectValues(const SwerveDrive &drive, const SwerveCalibrationResult &result, double factorTolerance, double offsetToleranceRadians) {
        const std::vector<double> factors = getRelativeFactors(drive);
        ASSERT_EQ(factors.size(), result.modules.size());
        for (size_t i = 0; i < factors.size(); i++) {
            EXPECT_NEAR(factors[i], result.modules[i].wheelRadiusFactor.value, factorTolerance) << "module " << i;
            EXPECT_NEAR(drive.steeringOffsetsRadians[i], result.modules[i].steeringOffsetChangeRadians.value, offsetToleranceRadians) << "module " << i;
        }
    }

    /** The mean error and the spread of the first module's values over several drives that differ in their noise only. */
    struct ErrorStatistics {
        double meanFactorError = 0;
        double factorSpread = 0;
        double meanReportedFactorStandardDeviation = 0;
        double meanOffsetErrorRadians = 0;
        double offsetSpreadRadians = 0;
        double meanReportedOffsetStandardDeviationRadians = 0;
    };

    ErrorStatistics measureErrors(SwerveDrive drive, int driveCount) {
        ErrorStatistics statistics;
        const double trueFactor = getRelativeFactors(drive)[0];
        std::vector<double> factorErrors, offsetErrors;
        for (int i = 0; i < driveCount; i++) {
            drive.seed = static_cast<std::uint64_t>(100 + i);
            const SwerveCalibrationResult result = calibrate(drive);
            if (result.modules.empty())
                return statistics;
            factorErrors.push_back(result.modules[0].wheelRadiusFactor.value - trueFactor);
            offsetErrors.push_back(result.modules[0].steeringOffsetChangeRadians.value - drive.steeringOffsetsRadians[0]);
            statistics.meanReportedFactorStandardDeviation += result.modules[0].wheelRadiusFactor.standardDeviation / driveCount;
            statistics.meanReportedOffsetStandardDeviationRadians += result.modules[0].steeringOffsetChangeRadians.standardDeviation / driveCount;
        }
        const auto summarize = [&](const std::vector<double> &errors, double &mean, double &spread) {
            for (const double error : errors)
                mean += error / driveCount;
            for (const double error : errors)
                spread += (error - mean) * (error - mean) / (driveCount - 1);
            spread = std::sqrt(spread);
        };
        summarize(factorErrors, statistics.meanFactorError, statistics.factorSpread);
        summarize(offsetErrors, statistics.meanOffsetErrorRadians, statistics.offsetSpreadRadians);
        return statistics;
    }

    std::string readFile(const std::string &path) {
        std::ifstream file(path, std::ios::binary);
        return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    }
}

/**
 * Modules whose wheel radii differ by up to 2% and whose steering offsets are up to 1.1 degrees off are found to 0.1% and 0.1 degrees
 * from a minute of driving, each within four of its reported standard deviations, and the two parts of the log confirm them.
 */
TEST(SwerveCalibrationTest, eachModulesWheelRadiusFactorAndSteeringOffsetAreFound) {
    const SwerveDrive drive;

    const SwerveCalibrationResult result = calibrate(drive);

    std::cout << formatSwerveReport(result);
    expectValues(drive, result, 0.001, 0.1 * DEGREES);
    const std::vector<double> factors = getRelativeFactors(drive);
    for (size_t i = 0; i < result.modules.size(); i++) {
        const SwerveModuleValue &factor = result.modules[i].wheelRadiusFactor, &offset = result.modules[i].steeringOffsetChangeRadians;
        EXPECT_LT(std::abs(factor.value - factors[i]), 4 * factor.standardDeviation) << "module " << i;
        EXPECT_LT(std::abs(offset.value - drive.steeringOffsetsRadians[i]), 4 * offset.standardDeviation) << "module " << i;
        EXPECT_TRUE(factor.isConfirmed) << factor.confirmation;
        EXPECT_TRUE(offset.isConfirmed) << offset.confirmation;
    }
    EXPECT_TRUE(result.isConfirmed) << result.confirmation;
    EXPECT_LT(result.residualMeters, 0.5 * result.startResidualMeters);
    EXPECT_LT(result.heldOutResidualMeters, 0.5 * result.heldOutStartResidualMeters);
    EXPECT_LT(result.iterationCount, 50);
    EXPECT_TRUE(result.warnings.empty());
}

/**
 * The noise of the encoders does not pull the factors: at 0.1, 0.5 and 1 mm of noise on every 20 ms step's distance (a least-squares
 * fit of each step is 0.6% low at 1 mm), the mean error over 16 drives stays within what their spread allows and under 0.05%, and the
 * reported standard deviation is the spread to within a factor of 2.
 */
TEST(SwerveCalibrationTest, encoderNoiseDoesNotBiasTheValues) {
    constexpr int DRIVE_COUNT = 16;
    for (const double distanceNoiseMeters : {0.0001, 0.0005, 0.001}) {
        SwerveDrive drive;
        drive.distanceNoiseMeters = distanceNoiseMeters;

        const ErrorStatistics statistics = measureErrors(drive, DRIVE_COUNT);

        std::cout << "distance noise " << distanceNoiseMeters * 1000 << " mm: factor error " << statistics.meanFactorError << ", spread "
                  << statistics.factorSpread << ", reported " << statistics.meanReportedFactorStandardDeviation << "; offset error "
                  << statistics.meanOffsetErrorRadians / DEGREES << " deg, spread " << statistics.offsetSpreadRadians / DEGREES << ", reported "
                  << statistics.meanReportedOffsetStandardDeviationRadians / DEGREES << "\n";
        const double meanCount = std::sqrt(static_cast<double>(DRIVE_COUNT));
        EXPECT_LT(std::abs(statistics.meanFactorError), 0.0005) << distanceNoiseMeters;
        EXPECT_LT(std::abs(statistics.meanFactorError), 3 * statistics.factorSpread / meanCount + 0.00005) << distanceNoiseMeters;
        EXPECT_LT(std::abs(statistics.meanOffsetErrorRadians), 3 * statistics.offsetSpreadRadians / meanCount + 0.01 * DEGREES) << distanceNoiseMeters;
        EXPECT_GT(statistics.meanReportedFactorStandardDeviation, statistics.factorSpread / 2) << distanceNoiseMeters;
        EXPECT_LT(statistics.meanReportedFactorStandardDeviation, statistics.factorSpread * 2) << distanceNoiseMeters;
        EXPECT_GT(statistics.meanReportedOffsetStandardDeviationRadians, statistics.offsetSpreadRadians / 2) << distanceNoiseMeters;
        EXPECT_LT(statistics.meanReportedOffsetStandardDeviationRadians, statistics.offsetSpreadRadians * 2) << distanceNoiseMeters;
    }
}

/**
 * Modules read at other times than the gyro: with one module 4 ms late and another 2 ms late, while the robot turns both ways, the
 * factors stay within 0.1% and the offsets within 0.15 degrees. A delay reads as a steering offset of the turn rate times the delay
 * (0.34 degrees at 1.5 rad/s and 4 ms), with the turn's sign, so turning both ways cancels most of it.
 */
TEST(SwerveCalibrationTest, modulesReadLaterThanTheGyroBarelyMoveTheValues) {
    SwerveDrive drive;
    drive.moduleDelayTicks = {4, 0, 2, 0};

    const ErrorStatistics statistics = measureErrors(drive, 8);

    std::cout << "factor error " << statistics.meanFactorError << ", offset error " << statistics.meanOffsetErrorRadians / DEGREES << " deg\n";
    EXPECT_LT(std::abs(statistics.meanFactorError), 0.001);
    EXPECT_LT(std::abs(statistics.meanOffsetErrorRadians), 0.15 * DEGREES);
}

/**
 * The gyro's scale does not reach the values, which is why it is not estimated: a gyro that reports 2% less than the robot turned
 * moves no factor by more than 0.02% and no offset by more than 0.02 degrees.
 */
TEST(SwerveCalibrationTest, theGyrosScaleDoesNotReachTheValues) {
    SwerveDrive drive;
    const SwerveCalibrationResult exact = calibrate(drive);
    drive.gyroScale = 0.98;

    const SwerveCalibrationResult scaled = calibrate(drive);

    ASSERT_EQ(exact.modules.size(), scaled.modules.size());
    for (size_t i = 0; i < exact.modules.size(); i++) {
        EXPECT_NEAR(exact.modules[i].wheelRadiusFactor.value, scaled.modules[i].wheelRadiusFactor.value, 0.0002);
        EXPECT_NEAR(exact.modules[i].steeringOffsetChangeRadians.value, scaled.modules[i].steeringOffsetChangeRadians.value, 0.02 * DEGREES);
    }
    EXPECT_TRUE(scaled.isConfirmed) << scaled.confirmation;
}

/**
 * The scale all wheels share is the odometry calibration's: wheels that are all 3% larger than configured give the same factors, whose
 * mean is 1, so applying both results corrects nothing twice.
 */
TEST(SwerveCalibrationTest, theScaleAllWheelsShareIsLeftToTheOdometryCalibration) {
    SwerveDrive drive;
    const SwerveCalibrationResult result = calibrate(drive);
    for (double &factor : drive.wheelRadiusFactors)
        factor *= 1.03;

    const SwerveCalibrationResult larger = calibrate(drive);

    ASSERT_EQ(result.modules.size(), larger.modules.size());
    double factorSum = 0;
    for (size_t i = 0; i < result.modules.size(); i++) {
        EXPECT_NEAR(result.modules[i].wheelRadiusFactor.value, larger.modules[i].wheelRadiusFactor.value, 0.0002);
        factorSum += larger.modules[i].wheelRadiusFactor.value;
    }
    EXPECT_NEAR(1, factorSum / static_cast<double>(larger.modules.size()), 1e-12);
}

/**
 * One wheel that spins on one step in 40, reporting 3 cm it did not drive, reports about 3% more than it drove in all, which a fit of
 * every window alike would read as a smaller wheel. The windows it spins in fit badly and get little weight, and the values stay
 * within 0.3% and 0.2 degrees.
 */
TEST(SwerveCalibrationTest, aWheelThatSpinsNowAndThenBarelyMovesTheValues) {
    SwerveDrive drive;
    drive.slipPeriodSteps = 40;
    drive.slipMeters = 0.03;

    const SwerveCalibrationResult result = calibrate(drive);

    expectValues(drive, result, 0.003, 0.2 * DEGREES);
}

/**
 * Standing still adds nothing: two more minutes at rest change neither the values nor their standard deviations, since a stretch that
 * does not drive makes no window.
 */
TEST(SwerveCalibrationTest, standingStillChangesNothing) {
    const SwerveDrive drive;
    LogSegment segment = record(drive);
    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> driving = calibrateSwerveModules({segment}, errorMessage);
    ASSERT_TRUE(driving.has_value()) << errorMessage;
    simulator::Random random(5);
    OdometryStep step = segment.batches.back().odometry.back();
    for (int i = 0; i < 6000; i++) {
        step.startTimeSeconds = step.endTimeSeconds;
        step.endTimeSeconds += TICK_SECONDS * TICKS_PER_STEP;
        step.gyroYawChangeRadians = random.normal(drive.gyroNoiseRadians);
        for (SwerveModuleReading &reading : step.moduleReadings) {
            reading.startSteeringAngleRadians = reading.endSteeringAngleRadians;
            reading.driveDistanceChangeMeters = random.normal(drive.distanceNoiseMeters);
        }
        CycleBatch batch;
        batch.odometry.push_back(step);
        segment.batches.push_back(batch);
    }

    const std::optional<SwerveCalibrationResult> resting = calibrateSwerveModules({segment}, errorMessage);

    ASSERT_TRUE(resting.has_value()) << errorMessage;
    EXPECT_EQ(driving->windowCount, resting->windowCount);
    EXPECT_GT(resting->leftOutSteps.tooSlow, 5000u);
    for (size_t i = 0; i < driving->modules.size(); i++) {
        EXPECT_DOUBLE_EQ(driving->modules[i].wheelRadiusFactor.value, resting->modules[i].wheelRadiusFactor.value);
        EXPECT_DOUBLE_EQ(driving->modules[i].wheelRadiusFactor.standardDeviation, resting->modules[i].wheelRadiusFactor.standardDeviation);
    }
}

/**
 * A drivetrain with nothing to correct is not confirmed: its values, a few hundredths of a percent, do not lower the residual of the
 * part of the log they were not fitted on.
 */
TEST(SwerveCalibrationTest, modulesWithNothingToCorrectAreNotConfirmed) {
    SwerveDrive drive;
    drive.wheelRadiusFactors = {1, 1, 1, 1};
    drive.steeringOffsetsRadians = {0, 0, 0, 0};

    const SwerveCalibrationResult result = calibrate(drive);

    expectValues(drive, result, 0.001, 0.1 * DEGREES);
    EXPECT_FALSE(result.isConfirmed);
    EXPECT_NE(std::string::npos, result.confirmation.find("no module error to correct")) << result.confirmation;
    for (const SwerveModuleResult &module : result.modules)
        EXPECT_FALSE(module.wheelRadiusFactor.isConfirmed);
}

/**
 * A steering encoder that slips by 4 degrees on its shaft halfway through the log: the residuals of each window know nothing of it,
 * but the value differs between the eighths of the log, so its standard deviation grows past half a degree and that value is not
 * confirmed. The other modules' wheel radius factors are.
 */
TEST(SwerveCalibrationTest, anOffsetThatChangesDuringTheLogIsNotConfirmed) {
    SwerveDrive drive;
    drive.durationSeconds = 120;
    drive.firstModuleOffsetChangeTimeSeconds = 60;
    drive.firstModuleOffsetChangeRadians = 4 * DEGREES;

    const SwerveCalibrationResult result = calibrate(drive);

    EXPECT_FALSE(result.isConfirmed);
    EXPECT_NE(std::string::npos, result.confirmation.find("not confirmed: 1 of the 8 values")) << result.confirmation;
    ASSERT_FALSE(result.modules.empty());
    const SwerveModuleValue &changedOffset = result.modules[0].steeringOffsetChangeRadians;
    EXPECT_FALSE(changedOffset.isConfirmed) << changedOffset.confirmation;
    EXPECT_NE(std::string::npos, changedOffset.confirmation.find("too uncertain")) << changedOffset.confirmation;
    EXPECT_GT(changedOffset.standardDeviation, 0.5 * DEGREES);
    EXPECT_TRUE(result.modules[3].wheelRadiusFactor.isConfirmed) << result.modules[3].wheelRadiusFactor.confirmation;
}

/**
 * Driving without turning cannot tell the steering offset all modules share, and turning in place cannot tell the modules apart: both
 * are refused with what the logs need, rather than answered with a value.
 */
TEST(SwerveCalibrationTest, drivingWithoutTurningAndTurningWithoutDrivingAreRefused) {
    SwerveDrive straight;
    straight.turnRateRadiansPerSecond = 0;
    straight.gyroNoiseRadians = 0;
    straight.distanceNoiseMeters = 0;
    straight.steeringNoiseRadians = 0;
    std::string errorMessage;
    EXPECT_FALSE(calibrateSwerveModules({record(straight)}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("both to drive and to turn")) << errorMessage;

    // With noise the values come out, far too uncertain to be confirmed.
    SwerveDrive noisyStraight;
    noisyStraight.turnRateRadiansPerSecond = 0;
    const std::optional<SwerveCalibrationResult> noisy = calibrateSwerveModules({record(noisyStraight)}, errorMessage);
    if (noisy.has_value())
        EXPECT_FALSE(noisy->isConfirmed) << noisy->confirmation;

    SwerveDrive spinning;
    spinning.speedMetersPerSecond = 0;
    spinning.gyroNoiseRadians = 0;
    spinning.distanceNoiseMeters = 0;
    spinning.steeringNoiseRadians = 0;
    EXPECT_FALSE(calibrateSwerveModules({record(spinning)}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("both to drive and to turn")) << errorMessage;
}

/**
 * Module locations in another order than the modules give values no drivetrain has, which is an error that names the likely cause, not
 * a result.
 */
TEST(SwerveCalibrationTest, moduleLocationsInAnotherOrderAreRefused) {
    LogSegment segment = record(SwerveDrive());
    std::swap(segment.config.swerveModuleLocations[0], segment.config.swerveModuleLocations[3]);
    std::string errorMessage;

    EXPECT_FALSE(calibrateSwerveModules({segment}, errorMessage).has_value());

    EXPECT_NE(std::string::npos, errorMessage.find("in the order of the modules")) << errorMessage;
}

TEST(SwerveCalibrationTest, aLogWithoutModuleLocationsOrReadingsIsRefused) {
    std::string errorMessage;
    LogSegment withoutLocations = record(SwerveDrive());
    withoutLocations.config.swerveModuleLocations.clear();
    EXPECT_FALSE(calibrateSwerveModules({withoutLocations}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("drive has no swerve module locations")) << errorMessage;

    LogSegment withoutReadings = record(SwerveDrive());
    withoutReadings.batches[10].odometry[0].moduleReadings.clear();
    withoutReadings.batches[11].odometry[0].gyroYawChangeRadians = NAN;
    EXPECT_FALSE(calibrateSwerveModules({withoutReadings}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("2 of its 3000 odometry steps do not carry")) << errorMessage;

    LogSegment otherRobot = record(SwerveDrive(), "other");
    otherRobot.config.swerveModuleLocations[0].xMeters += 0.01;
    EXPECT_FALSE(calibrateSwerveModules({record(SwerveDrive()), otherRobot}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("other has other swerve module locations than drive")) << errorMessage;

    SwerveDrive shortDrive;
    shortDrive.durationSeconds = 5;
    EXPECT_FALSE(calibrateSwerveModules({record(shortDrive)}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("Too little driving")) << errorMessage;
}

/**
 * Steps in a collision or with a gyro jump take no part, nor does the stretch they cut short, and the report counts them.
 */
TEST(SwerveCalibrationTest, collisionsAndGyroJumpsAreLeftOut) {
    const SwerveDrive drive;
    LogSegment segment = record(drive);
    for (size_t i = 500; i < 520; i++) {
        OdometryStep &step = segment.batches[i].odometry[0];
        step.isCollisionDetected = true;
        step.moduleReadings[1].driveDistanceChangeMeters += 0.05;
    }
    OdometryStep &jump = segment.batches[1000].odometry[0];
    jump.isGyroJump = true;
    jump.gyroYawChangeRadians += 1;
    std::string errorMessage;

    const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({segment}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    EXPECT_EQ(20u, result->leftOutSteps.collision);
    EXPECT_EQ(1u, result->leftOutSteps.gyroJump);
    expectValues(drive, result.value(), 0.001, 0.1 * DEGREES);
    EXPECT_NE(std::string::npos, formatSwerveReport(result.value()).find("20 in a collision, 1 with a gyro jump"));
}

/**
 * The report gives each value as the drivetrain's constants take it, with the sign of the steering offset spelled out, and the JSON
 * has each value in the shape of the other results.
 */
TEST(SwerveCalibrationTest, theReportAndTheJsonGiveTheValuesAsTheDrivetrainTakesThem) {
    const SwerveCalibrationResult result = calibrate(SwerveDrive());

    const std::string report = formatSwerveReport(result);
    EXPECT_NE(std::string::npos, report.find("module 0, at (0.3000, 0.2700) m:")) << report;
    EXPECT_NE(std::string::npos, report.find("wheel radius factor:    1.01")) << report;
    EXPECT_NE(std::string::npos, report.find("steering offset change: +0.")) << report;
    EXPECT_NE(std::string::npos, report.find("rotations")) << report;
    EXPECT_NE(std::string::npos, report.find("a CANcoder's MagnetOffset is, becomes the old offset plus the change")) << report;
    EXPECT_NE(std::string::npos, report.find("applying both corrects nothing twice")) << report;
    EXPECT_NE(std::string::npos, report.find("Limits:")) << report;

    const nlohmann::json json = toJson(result);
    ASSERT_EQ(4u, json.at("modules").size());
    const nlohmann::json &module = json.at("modules")[3];
    EXPECT_EQ(3, module.at("index").get<int>());
    EXPECT_DOUBLE_EQ(-0.27, module.at("location").at("y").get<double>());
    for (const char *name : {"wheelRadiusFactor", "steeringOffsetChangeRadians"})
        for (const char *field : {"value", "standardDeviation", "parts", "confirmed", "confirmation"})
            EXPECT_TRUE(module.at(name).contains(field)) << name << " " << field;
    const nlohmann::json &offset = module.at("steeringOffsetChangeRadians");
    EXPECT_NEAR(offset.at("value").get<double>() / DEGREES, offset.at("degrees").get<double>(), 1e-12);
    EXPECT_NEAR(offset.at("value").get<double>() / (2 * PI), offset.at("rotations").get<double>(), 1e-12);
    EXPECT_TRUE(json.at("confirmed").get<bool>());
    EXPECT_GT(json.at("kinematicResidualMeters").at("heldOutStart").get<double>(),
              json.at("kinematicResidualMeters").at("heldOutWithValues").get<double>());
}

/**
 * The command, end to end, on a batch file: it writes its report and its result, refuses the same log twice, and refuses a batch file
 * without module readings with what to do about it.
 */
TEST(SwerveCalibrationTest, theCommandReadsBatchFilesAndWritesItsResult) {
    const SwerveDrive drive;
    const std::string batchFile = writeBatchFile(record(drive), "swerve-drive.batches");
    const std::filesystem::path outputFolder = getTestCaseOutputPath("output");
    std::filesystem::remove_all(outputFolder);
    std::vector<std::string> writtenFiles;

    ASSERT_EQ(0, runCommandLine({"swerve", batchFile, "--output", outputFolder.string()}, writtenFiles));

    ASSERT_EQ(2u, writtenFiles.size());
    EXPECT_EQ("swerve-report.txt", std::filesystem::path(writtenFiles[0]).filename().string());
    EXPECT_EQ("swerve.json", std::filesystem::path(writtenFiles[1]).filename().string());
    const nlohmann::json json = nlohmann::json::parse(readFile(writtenFiles[1]));
    EXPECT_EQ("swerve", json.at("createdBy").at("command").get<std::string>());
    const std::vector<double> factors = getRelativeFactors(drive);
    for (size_t i = 0; i < factors.size(); i++)
        EXPECT_NEAR(factors[i], json.at("modules")[i].at("wheelRadiusFactor").at("value").get<double>(), 0.001);
    EXPECT_NE(std::string::npos, readFile(writtenFiles[0]).find("Swerve modules:"));

    writtenFiles.clear();
    const std::string copy = writeBatchFile(record(drive), "swerve-drive-copy.batches");
    EXPECT_EQ(readFile(batchFile), readFile(copy)) << "recording the same drive again gives the same bytes";
    EXPECT_EQ(1, runCommandLine({"swerve", batchFile, copy, "--output", outputFolder.string()}, writtenFiles));
    EXPECT_TRUE(writtenFiles.empty());

    LogSegment withoutReadings = record(drive);
    for (CycleBatch &batch : withoutReadings.batches)
        batch.odometry[0].moduleReadings.clear();
    const std::string plainFile = writeBatchFile(withoutReadings, "swerve-without-readings.batches");
    EXPECT_EQ(1, runCommandLine({"swerve", plainFile, "--output", outputFolder.string()}, writtenFiles));
    EXPECT_TRUE(writtenFiles.empty());
    EXPECT_EQ(2, runCommandLine({"swerve", batchFile, "--apply", "odometry.json"}, writtenFiles)) << "its values are not the library's to apply";
}
