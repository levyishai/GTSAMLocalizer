#include "Commands.h"
#include "SwerveCalibration.h"
#include "TestOutput.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

#include <algorithm>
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
    constexpr double TURN_PERIOD_SECONDS = 10;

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
        /** How much later than its distance each module's steering angle is read, in ticks. */
        int steeringDelayTicks = 0;
        /** Added to the turn rate all through, so the robot turns more one way. */
        double turnRateBiasRadiansPerSecond = 0;
        /** Whether the driving directions are the field's, as a driver steers: the modules then turn against the robot's own turn. */
        bool isFieldRelative = false;
        double speedMetersPerSecond = 1.2;
        double turnRateRadiansPerSecond = 1.5;
        /** The robot turns during this part of every TURN_PERIOD_SECONDS, from its start, and drives without turning for the rest. */
        double turningFraction = 1;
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
            const double directedXSpeed = drive.speedMetersPerSecond * std::cos(0.5 * timeSeconds);
            const double directedYSpeed = 0.7 * drive.speedMetersPerSecond * std::sin(0.8 * timeSeconds + 1);
            const double directionYawRadians = drive.isFieldRelative ? motion.yawRadians.back() : 0;
            const double forwardSpeed = std::cos(directionYawRadians) * directedXSpeed + std::sin(directionYawRadians) * directedYSpeed;
            const double sidewaysSpeed = -std::sin(directionYawRadians) * directedXSpeed + std::cos(directionYawRadians) * directedYSpeed;
            const bool isTurning = std::fmod(timeSeconds, TURN_PERIOD_SECONDS) < drive.turningFraction * TURN_PERIOD_SECONDS;
            const double turnRate = isTurning ? drive.turnRateRadiansPerSecond * std::sin(0.33 * timeSeconds) + drive.turnRateBiasRadiansPerSecond : 0;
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
                const double trueAngleRadians = motion.steeringAnglesRadians[i][static_cast<size_t>(tick - drive.moduleDelayTicks[i] - drive.steeringDelayTicks)];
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

    /**
     * @return a segment without any error: in each step the robot moves and turns at one speed, and the modules read exactly what that
     * takes. The motion differs from step to step, so the values are determined.
     */
    LogSegment recordExactly(std::uint64_t seed) {
        const std::vector<SwerveModuleLocation> locations = SwerveDrive().locations;
        const double stepSeconds = TICK_SECONDS * TICKS_PER_STEP;
        simulator::Random random(seed);
        LogSegment segment;
        segment.name = "exact";
        segment.config.swerveModuleLocations = locations;
        for (int i = 0; i < 3000; i++) {
            OdometryStep step;
            step.startTimeSeconds = i * stepSeconds;
            step.endTimeSeconds = (i + 1) * stepSeconds;
            step.gyroYawChangeRadians = random.uniform(-0.05, 0.05);
            const double forwardMeters = random.uniform(-0.04, 0.04), sidewaysMeters = random.uniform(-0.04, 0.04);
            for (const SwerveModuleLocation &location : locations) {
                const double x = forwardMeters - step.gyroYawChangeRadians * location.yMeters;
                const double y = sidewaysMeters + step.gyroYawChangeRadians * location.xMeters;
                step.moduleReadings.push_back({std::hypot(x, y), std::atan2(y, x), std::atan2(y, x)});
            }
            CycleBatch batch;
            batch.cycleID = i;
            batch.odometry.push_back(step);
            segment.batches.push_back(batch);
        }
        return segment;
    }

    /** @return why the drive's log gives no result, after checking that it gives none */
    std::string getRefusal(const LogSegment &segment) {
        std::string errorMessage;
        EXPECT_FALSE(calibrateSwerveModules({segment}, errorMessage).has_value());
        return errorMessage;
    }

    bool contains(const std::string &text, const std::string &part) {
        return text.find(part) != std::string::npos;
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
    ASSERT_EQ(2u, result.heldOutParts.size());
    for (const SwerveHeldOutPart &heldOut : result.heldOutParts) {
        // Half the windows and three standard deviations of a count of coin flips more: 94 of 150, 93 of 148 and of 149.
        const double windowCount = static_cast<double>(heldOut.windowCount);
        EXPECT_EQ(static_cast<size_t>(std::floor(windowCount / 2 + 3 * std::sqrt(windowCount) / 2)) + 1, heldOut.minimumLoweredWindowCount);
        EXPECT_GE(heldOut.windowCount, 148u);
        EXPECT_LE(heldOut.windowCount, 150u);
        EXPECT_EQ(heldOut.windowCount == 150 ? 94u : 93u, heldOut.minimumLoweredWindowCount);
    }
    EXPECT_LT(result.iterationCount, 50);
    EXPECT_TRUE(result.warnings.empty());
}

/**
 * A log without any error leaves nothing but rounding, on either side of zero, and its residual is then zero and not NaN.
 */
TEST(SwerveCalibrationTest, aLogWithoutAnyErrorHasNoResidual) {
    for (std::uint64_t seed = 1; seed <= 5; seed++) {
        std::string errorMessage;
        const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({recordExactly(seed)}, errorMessage);

        ASSERT_TRUE(result.has_value()) << errorMessage;
        for (const double residualMeters : {result->startResidualMeters, result->residualMeters, result->heldOutStartResidualMeters,
                                            result->heldOutResidualMeters})
            EXPECT_LT(residualMeters, 1e-7);
        for (const SwerveModuleResult &module : result->modules)
            EXPECT_NEAR(1, module.wheelRadiusFactor.value, 1e-6);
    }
}

/**
 * The confirmation does not hang on one drive's noise: 40 drives that differ in their noise only are each confirmed, with every value,
 * and so are 40 whose modules are a tenth as far off (0.12% and 0.11 degrees at most), which is near the least the command can tell.
 */
TEST(SwerveCalibrationTest, modulesThatAreOffAreConfirmedOnEveryDrive) {
    for (const double errorScale : {1.0, 0.1}) {
        SwerveDrive drive;
        for (size_t i = 0; i < drive.wheelRadiusFactors.size(); i++) {
            drive.wheelRadiusFactors[i] = 1 + errorScale * (drive.wheelRadiusFactors[i] - 1);
            drive.steeringOffsetsRadians[i] *= errorScale;
        }
        for (std::uint64_t seed = 1; seed <= 40; seed++) {
            drive.seed = seed;

            const SwerveCalibrationResult result = calibrate(drive);

            EXPECT_TRUE(result.isConfirmed) << "seed " << seed << ", errors times " << errorScale << ": " << result.confirmation;
        }
    }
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
 * Steering angles one 20 ms sample older than the distances, on a robot that turns twice as much one way, look like an offset all modules
 * share: the lag is found to 2 ms and no steering offset is confirmed, while the wheel radius factors, which the lag barely reaches, are.
 * The same drive without the lag is confirmed.
 */
TEST(SwerveCalibrationTest, steeringReadLaterThanTheDistancesIsNotConfirmedAsAnOffset) {
    for (std::uint64_t seed = 1; seed <= 20; seed++) {
        SwerveDrive drive;
        drive.seed = seed;
        drive.isFieldRelative = true;
        drive.turnRateBiasRadiansPerSecond = 0.35;
        const SwerveCalibrationResult synchronized = calibrate(drive);
        EXPECT_GT(synchronized.leftTurns, 1.7 * synchronized.rightTurns);
        EXPECT_LT(synchronized.leftTurns, 4 * synchronized.rightTurns);
        EXPECT_TRUE(synchronized.isConfirmed) << "seed " << seed << ": " << formatSwerveReport(synchronized);
        drive.steeringDelayTicks = 20;

        const SwerveCalibrationResult late = calibrate(drive);

        if (seed == 1)
            std::cout << formatSwerveReport(late);
        EXPECT_FALSE(late.isConfirmed);
        EXPECT_NEAR(0, synchronized.steeringLag.lagSeconds, 0.002) << "seed " << seed;
        EXPECT_NEAR(0.020, late.steeringLag.lagSeconds, 0.002) << "seed " << seed;
        EXPECT_FALSE(late.warnings.empty());
        for (const SwerveModuleResult &module : late.modules) {
            EXPECT_FALSE(module.steeringOffsetChangeRadians.isConfirmed) << "seed " << seed;
            EXPECT_TRUE(module.wheelRadiusFactor.isConfirmed) << "seed " << seed << ": " << module.wheelRadiusFactor.confirmation;
        }
    }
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
 * A drivetrain with nothing to correct is reported as such, on every one of 40 drives that differ in their noise only. Its values, a
 * few hundredths of a percent, are noise: fitted on one part of the log, they lower the residual in about half of the other part's
 * windows, where values that correct something lower it in most. Whether the residual of the whole part comes out lower is a coin flip
 * here, so it is not the rule.
 */
TEST(SwerveCalibrationTest, modulesWithNothingToCorrectAreReportedAsSuchOnEveryDrive) {
    SwerveDrive drive;
    drive.wheelRadiusFactors = {1, 1, 1, 1};
    drive.steeringOffsetsRadians = {0, 0, 0, 0};
    int lowerResidualCount = 0;
    for (std::uint64_t seed = 1; seed <= 40; seed++) {
        drive.seed = seed;

        const SwerveCalibrationResult result = calibrate(drive);

        expectValues(drive, result, 0.001, 0.1 * DEGREES);
        EXPECT_FALSE(result.isConfirmed) << "seed " << seed;
        EXPECT_TRUE(contains(result.confirmation, "no module error to correct")) << "seed " << seed << ": " << result.confirmation;
        for (const SwerveModuleResult &module : result.modules) {
            EXPECT_FALSE(module.wheelRadiusFactor.isConfirmed) << "seed " << seed;
            EXPECT_FALSE(module.steeringOffsetChangeRadians.isConfirmed) << "seed " << seed;
        }
        ASSERT_EQ(2u, result.heldOutParts.size());
        for (const SwerveHeldOutPart &heldOut : result.heldOutParts)
            EXPECT_LT(heldOut.loweredWindowCount, heldOut.minimumLoweredWindowCount) << "seed " << seed;
        lowerResidualCount += result.heldOutResidualMeters < result.heldOutStartResidualMeters ? 1 : 0;
    }
    EXPECT_GT(lowerResidualCount, 5) << "the held-out residual alone would have confirmed these";
}

/**
 * Both parts have to pass their count. A wheel that reports 3% more than it drove through one eighth of the log, on a drivetrain
 * with nothing to correct, moves many windows of that eighth's part together, so that part's count is no longer a count of coin
 * flips: over 30 drives with the slip in the first eighth and 30 with it in the second, the slipping part passes its count on 9.
 * The other part never does, and no value of any of the 60 logs is confirmed.
 */
TEST(SwerveCalibrationTest, aStretchOfSlipInOnePartConfirmsNothing) {
    int logsWithOnePartPassingCount = 0;
    for (const size_t slippingEighth : {size_t(0), size_t(1)}) {
        for (std::uint64_t seed = 1; seed <= 30; seed++) {
            SwerveDrive drive;
            drive.wheelRadiusFactors = {1, 1, 1, 1};
            drive.steeringOffsetsRadians = {0, 0, 0, 0};
            drive.seed = seed;
            LogSegment segment = record(drive);
            for (size_t i = 0; i < segment.batches.size(); i++)
                if (i * 8 / segment.batches.size() == slippingEighth)
                    segment.batches[i].odometry[0].moduleReadings[0].driveDistanceChangeMeters *= 1.03;
            std::string errorMessage;

            const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({segment}, errorMessage);

            ASSERT_TRUE(result.has_value()) << errorMessage;
            ASSERT_EQ(2u, result->heldOutParts.size());
            const SwerveHeldOutPart &slippingPart = result->heldOutParts[slippingEighth], &otherPart = result->heldOutParts[1 - slippingEighth];
            logsWithOnePartPassingCount += slippingPart.loweredWindowCount >= slippingPart.minimumLoweredWindowCount ? 1 : 0;
            EXPECT_LT(otherPart.loweredWindowCount, otherPart.minimumLoweredWindowCount) << "eighth " << slippingEighth << ", seed " << seed;
            EXPECT_FALSE(result->isConfirmed) << "eighth " << slippingEighth << ", seed " << seed;
            for (const SwerveModuleResult &module : result->modules) {
                EXPECT_FALSE(module.wheelRadiusFactor.isConfirmed) << "eighth " << slippingEighth << ", seed " << seed;
                EXPECT_FALSE(module.steeringOffsetChangeRadians.isConfirmed) << "eighth " << slippingEighth << ", seed " << seed;
            }
        }
    }
    EXPECT_GE(logsWithOnePartPassingCount, 5) << "one part alone would have confirmed these";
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
 * Driving without turning cannot tell the steering offset all modules share, and turning in place cannot tell the modules apart. With
 * the sensors' noise both still give values, which the noise picks (shared offsets of tens of degrees), so they are refused by what the
 * driving determines, with what the logs need: on every one of 10 drives each, and without noise too.
 */
TEST(SwerveCalibrationTest, drivingWithoutTurningAndTurningWithoutDrivingAreRefused) {
    for (std::uint64_t seed = 1; seed <= 10; seed++) {
        SwerveDrive straight;
        straight.turnRateRadiansPerSecond = 0;
        straight.seed = seed;
        const std::string straightRefusal = getRefusal(record(straight));
        EXPECT_TRUE(contains(straightRefusal, "does not determine the steering offset all modules share")) << "seed " << seed << ": " << straightRefusal;
        EXPECT_TRUE(contains(straightRefusal, "both to drive and to turn, and it barely turned")) << "seed " << seed << ": " << straightRefusal;

        SwerveDrive spinning;
        spinning.speedMetersPerSecond = 0;
        spinning.seed = seed;
        const std::string spinningRefusal = getRefusal(record(spinning));
        EXPECT_TRUE(contains(spinningRefusal, "does not determine the modules' values: they need the robot both to drive and to turn"))
                            << "seed " << seed << ": " << spinningRefusal;
    }

    SwerveDrive exactStraight;
    exactStraight.turnRateRadiansPerSecond = 0;
    SwerveDrive exactSpinning;
    exactSpinning.speedMetersPerSecond = 0;
    for (SwerveDrive drive : {exactStraight, exactSpinning}) {
        drive.gyroNoiseRadians = 0;
        drive.distanceNoiseMeters = 0;
        drive.steeringNoiseRadians = 0;
        const std::string refusal = getRefusal(record(drive));
        EXPECT_TRUE(contains(refusal, "both to drive and to turn")) << refusal;
    }
}

/**
 * Where the line between refused and answered lies, and that the answers next to it are honest. Turning at up to 0.0065 rad/s
 * (0.4 degrees a second) leaves the shared steering offset's direction 1.7 to 1.8 times what the solution leaves, and is refused
 * on each of 40 drives. At 0.01 rad/s it leaves 2.7 to 2.9 times, and each of 40 drives gets a result with no offset confirmed.
 * There the offset all modules share is wrong by 1.6 degrees (root mean square over the drives), and its reported standard
 * deviation is that, within a tenth below and a quarter above.
 */
TEST(SwerveCalibrationTest, barelyDeterminedValuesAreRefusedOrGivenWithHonestStandardDeviations) {
    constexpr int DRIVE_COUNT = 40;
    SwerveDrive refusedDrive;
    refusedDrive.turnRateRadiansPerSecond = 0.0065;
    SwerveDrive answeredDrive;
    answeredDrive.turnRateRadiansPerSecond = 0.01;
    double squaredSharedOffsetErrorSum = 0, reportedSharedOffsetStandardDeviationSum = 0;
    for (std::uint64_t seed = 1; seed <= DRIVE_COUNT; seed++) {
        refusedDrive.seed = seed;
        answeredDrive.seed = seed;
        EXPECT_TRUE(contains(getRefusal(record(refusedDrive)), "does not determine the steering offset all modules share")) << "seed " << seed;

        const SwerveCalibrationResult result = calibrate(answeredDrive);

        ASSERT_EQ(answeredDrive.locations.size(), result.modules.size()) << "seed " << seed;
        double sharedOffsetErrorRadians = 0, sharedOffsetStandardDeviationRadians = 0;
        for (size_t i = 0; i < result.modules.size(); i++) {
            const SwerveModuleValue &offset = result.modules[i].steeringOffsetChangeRadians;
            EXPECT_FALSE(offset.isConfirmed) << "seed " << seed << ", module " << i;
            sharedOffsetErrorRadians += (offset.value - answeredDrive.steeringOffsetsRadians[i]) / static_cast<double>(result.modules.size());
            sharedOffsetStandardDeviationRadians += offset.standardDeviation / static_cast<double>(result.modules.size());
        }
        squaredSharedOffsetErrorSum += sharedOffsetErrorRadians * sharedOffsetErrorRadians;
        reportedSharedOffsetStandardDeviationSum += sharedOffsetStandardDeviationRadians;
    }
    const double sharedOffsetErrorRadians = std::sqrt(squaredSharedOffsetErrorSum / DRIVE_COUNT);
    const double reportedStandardDeviationRadians = reportedSharedOffsetStandardDeviationSum / DRIVE_COUNT;
    std::cout << "shared offset: error " << sharedOffsetErrorRadians / DEGREES << " deg, reported " << reportedStandardDeviationRadians / DEGREES
              << " deg\n";
    EXPECT_GT(reportedStandardDeviationRadians, 0.9 * sharedOffsetErrorRadians);
    EXPECT_LT(reportedStandardDeviationRadians, 1.25 * sharedOffsetErrorRadians);
}

/**
 * A little turning is enough for a result, and its standard deviations say how little it was: at a turn rate of at most 0.05 rad/s
 * (3 degrees a second), on 10 drives, the offsets come out within 4 of their standard deviations, which are 0.2 to 0.5 degrees where
 * the default drive's are 0.01. The standard deviation of a direction the driving barely determines grows without bound as it
 * comes to leave no more than the noise.
 */
TEST(SwerveCalibrationTest, barelyTurningGivesHonestStandardDeviations) {
    SwerveDrive drive;
    drive.turnRateRadiansPerSecond = 0.05;
    for (std::uint64_t seed = 1; seed <= 10; seed++) {
        drive.seed = seed;

        const SwerveCalibrationResult result = calibrate(drive);

        ASSERT_EQ(drive.locations.size(), result.modules.size());
        for (size_t i = 0; i < result.modules.size(); i++) {
            const SwerveModuleValue &offset = result.modules[i].steeringOffsetChangeRadians;
            EXPECT_LT(std::abs(offset.value - drive.steeringOffsetsRadians[i]), 4 * offset.standardDeviation) << "seed " << seed << ", module " << i;
            EXPECT_GT(offset.standardDeviation, 0.15 * DEGREES) << "seed " << seed << ", module " << i;
            EXPECT_LT(offset.standardDeviation, 0.6 * DEGREES) << "seed " << seed << ", module " << i;
        }
    }
}

/**
 * Module locations in another order than the modules, or with y to the right, are an error that names a layout the readings do fit,
 * not a result. With such locations the solve fits the driving as if the robot did not turn, and its values can look sound (factors
 * within 4% and offsets within 5 degrees for the mirrored layout), so the other layouts are solved and compared. It holds for a
 * robot that turns a tenth as fast too, where the wrong layout leaves 5 mm of residual, less than a match's slip does.
 *
 * The layout named is the first that fits. On this layout, which is the same turned by half a turn, swapping modules 0 and 3 cannot
 * be told from swapping 1 and 2, and the order shifted by one is also the mirrored layout with two pairs swapped: each expectation
 * below is the true layout, or it turned by half a turn.
 */
TEST(SwerveCalibrationTest, moduleLocationsInAnotherOrderOrMirroredAreRefused) {
    for (const double turnRateRadiansPerSecond : {1.5, 0.15}) {
        SwerveDrive drive;
        drive.turnRateRadiansPerSecond = turnRateRadiansPerSecond;
        const LogSegment segment = record(drive);

        LogSegment swapped = segment;
        std::swap(swapped.config.swerveModuleLocations[0], swapped.config.swerveModuleLocations[3]);
        const std::string swappedRefusal = getRefusal(swapped);
        EXPECT_TRUE(contains(swappedRefusal, "fit them in the order 0, 2, 1, 3 (")) << swappedRefusal;
        EXPECT_TRUE(contains(swappedRefusal, "or that layout turned by half a turn")) << swappedRefusal;
        EXPECT_TRUE(contains(swappedRefusal, "in the order of the modules given to the step builder")) << swappedRefusal;

        LogSegment shifted = segment;
        std::rotate(shifted.config.swerveModuleLocations.begin(), shifted.config.swerveModuleLocations.begin() + 1,
                    shifted.config.swerveModuleLocations.end());
        const std::string shiftedRefusal = getRefusal(shifted);
        EXPECT_TRUE(contains(shiftedRefusal, "fit them in the order 0, 3, 2, 1, with y negated (")) << shiftedRefusal;

        LogSegment mirrored = segment;
        for (SwerveModuleLocation &location : mirrored.config.swerveModuleLocations)
            location.yMeters = -location.yMeters;
        const std::string mirroredRefusal = getRefusal(mirrored);
        EXPECT_TRUE(contains(mirroredRefusal, "fit them with y negated (")) << mirroredRefusal;
        EXPECT_TRUE(contains(mirroredRefusal, "with x forward and y to the left")) << mirroredRefusal;
    }
}

/**
 * A wrong layout leaves its residual in the windows that turn, and none in the others. A robot that turns during a fifth of its
 * driving, as in a match, has it in a minority of the windows, where the median window shows nothing of it, so the layouts are
 * compared over all windows: mirrored and swapped locations are refused with a layout that fits, and the right ones are confirmed.
 */
TEST(SwerveCalibrationTest, wrongModuleLocationsAreFoundWhenTheRobotTurnsInAFifthOfItsWindows) {
    SwerveDrive drive;
    drive.turningFraction = 0.2;
    drive.durationSeconds = 120;
    const LogSegment segment = record(drive);
    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({segment}, errorMessage);
    ASSERT_TRUE(result.has_value()) << errorMessage;
    EXPECT_TRUE(result->isConfirmed) << result->confirmation;
    expectValues(drive, result.value(), 0.001, 0.1 * DEGREES);

    LogSegment mirrored = segment;
    for (SwerveModuleLocation &location : mirrored.config.swerveModuleLocations)
        location.yMeters = -location.yMeters;
    const std::string mirroredRefusal = getRefusal(mirrored);
    EXPECT_TRUE(contains(mirroredRefusal, "fit them with y negated (")) << mirroredRefusal;

    LogSegment swapped = segment;
    std::swap(swapped.config.swerveModuleLocations[0], swapped.config.swerveModuleLocations[3]);
    const std::string swappedRefusal = getRefusal(swapped);
    EXPECT_TRUE(contains(swappedRefusal, "fit them in the order 0, 2, 1, 3 (")) << swappedRefusal;
}

/**
 * The layout named is one a drivetrain can have. On a square robot a layout turned by a quarter turn fits the driving as well as the
 * right one, with every steering offset a quarter turn off. With modules 0 and 3 swapped, the given locations with y negated are
 * such a layout, and the first one tried: it is passed over for the order that fits with offsets of a degree.
 */
TEST(SwerveCalibrationTest, theLayoutNamedFitsWithValuesADrivetrainCanHave) {
    SwerveDrive drive;
    drive.locations = {{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}};
    for (std::uint64_t seed = 1; seed <= 5; seed++) {
        drive.seed = seed;
        LogSegment swapped = record(drive);
        std::swap(swapped.config.swerveModuleLocations[0], swapped.config.swerveModuleLocations[3]);

        const std::string refusal = getRefusal(swapped);

        EXPECT_TRUE(contains(refusal, "fit them in the order 0, 2, 1, 3 (")) << "seed " << seed << ": " << refusal;
    }
}

/**
 * With five modules the orders are too many to try all, so every swap of two locations is tried, each mirrored too: two swapped
 * locations are named, also when one of them is the fifth module's, and so is the mirrored layout.
 */
TEST(SwerveCalibrationTest, swappedLocationsAreFoundWithFiveModules) {
    SwerveDrive drive;
    drive.locations.push_back({0, 0.35});
    drive.wheelRadiusFactors.push_back(1.006);
    drive.steeringOffsetsRadians.push_back(0.4 * DEGREES);
    drive.moduleDelayTicks.push_back(0);
    const LogSegment segment = record(drive);
    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({segment}, errorMessage);
    ASSERT_TRUE(result.has_value()) << errorMessage;
    EXPECT_TRUE(result->isConfirmed) << result->confirmation;
    expectValues(drive, result.value(), 0.001, 0.1 * DEGREES);

    LogSegment swappedCorners = segment;
    std::swap(swappedCorners.config.swerveModuleLocations[0], swappedCorners.config.swerveModuleLocations[3]);
    const std::string swappedCornersRefusal = getRefusal(swappedCorners);
    EXPECT_TRUE(contains(swappedCornersRefusal, "fit them in the order 3, 1, 2, 0, 4 (")) << swappedCornersRefusal;

    LogSegment swappedFifth = segment;
    std::swap(swappedFifth.config.swerveModuleLocations[0], swappedFifth.config.swerveModuleLocations[4]);
    const std::string swappedFifthRefusal = getRefusal(swappedFifth);
    EXPECT_TRUE(contains(swappedFifthRefusal, "fit them in the order 4, 1, 2, 3, 0 (")) << swappedFifthRefusal;

    LogSegment mirrored = segment;
    for (SwerveModuleLocation &location : mirrored.config.swerveModuleLocations)
        location.yMeters = -location.yMeters;
    const std::string mirroredRefusal = getRefusal(mirrored);
    EXPECT_TRUE(contains(mirroredRefusal, "fit them with y negated (")) << mirroredRefusal;
}

/**
 * Another layout has to leave less than half the residual to be named. With encoders as noisy as 8 mm a step, swapped locations
 * leave 26 mm and the right ones 22 mm: too little to tell them apart, so the locations are not called wrong, and the log is
 * refused for what its noise leaves undetermined.
 */
TEST(SwerveCalibrationTest, aLayoutThatFitsLittleBetterIsNotNamed) {
    SwerveDrive drive;
    drive.turnRateRadiansPerSecond = 0.3;
    drive.distanceNoiseMeters = 0.008;
    LogSegment swapped = record(drive);
    std::swap(swapped.config.swerveModuleLocations[0], swapped.config.swerveModuleLocations[3]);

    const std::string refusal = getRefusal(swapped);

    EXPECT_FALSE(contains(refusal, "do not fit the config's swerveModuleLocations")) << refusal;
    EXPECT_TRUE(contains(refusal, "does not determine")) << refusal;
}

/**
 * Locations no drivetrain has are refused before anything is solved, with the config's field named: fewer than three modules, a
 * location that is not a number, and all modules at one place.
 */
TEST(SwerveCalibrationTest, moduleLocationsNoDrivetrainHasAreRefused) {
    const LogSegment segment = record(SwerveDrive());

    LogSegment twoModules = segment;
    twoModules.config.swerveModuleLocations.resize(2);
    for (CycleBatch &batch : twoModules.batches)
        batch.odometry[0].moduleReadings.resize(2);
    EXPECT_TRUE(contains(getRefusal(twoModules), "needs at least 3 modules, and the config's swerveModuleLocations has 2"));

    LogSegment notANumber = segment;
    notANumber.config.swerveModuleLocations[2].yMeters = NAN;
    EXPECT_TRUE(contains(getRefusal(notANumber), "drive: The config's swerveModuleLocations[2] is not a finite number"));

    LogSegment onePlace = segment;
    for (SwerveModuleLocation &location : onePlace.config.swerveModuleLocations)
        location = onePlace.config.swerveModuleLocations.front();
    EXPECT_TRUE(contains(getRefusal(onePlace), "swerveModuleLocations are all at one place"));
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
 * A gap in time ends the stretch before it: the steps on its two sides are not summed into one window, as if the robot had not moved
 * in between. A log with a second of its steps missing in two places counts two gaps, and its values are as good as the whole log's.
 * Two logs do not run into each other either.
 */
TEST(SwerveCalibrationTest, gapsInTimeEndAStretch) {
    const SwerveDrive drive;
    LogSegment segment = record(drive);
    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> whole = calibrateSwerveModules({segment}, errorMessage);
    ASSERT_TRUE(whole.has_value()) << errorMessage;
    EXPECT_EQ(0u, whole->timeGapCount);
    segment.batches.erase(segment.batches.begin() + 2000, segment.batches.begin() + 2050);
    segment.batches.erase(segment.batches.begin() + 1000, segment.batches.begin() + 1050);

    const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({segment}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    EXPECT_EQ(2u, result->timeGapCount);
    EXPECT_EQ(2900u, result->stepCount);
    EXPECT_LT(result->windowCount, whole->windowCount);
    EXPECT_GT(result->leftOutSteps.unfinishedWindow, whole->leftOutSteps.unfinishedWindow);
    EXPECT_LT(result->residualMeters, 1.1 * whole->residualMeters);
    expectValues(drive, result.value(), 0.001, 0.1 * DEGREES);
    EXPECT_TRUE(contains(formatSwerveReport(result.value()), "by one of 2 gaps in time")) << formatSwerveReport(result.value());
    EXPECT_EQ(2u, toJson(result.value()).at("steps").at("timeGaps").get<size_t>());
}

/**
 * A gap the robot turned through would put the steps after it in the wrong frame. With a gap of half a second after every second of
 * driving, taken as following, half the windows would hold one and the kinematic residual would be many times the sensors' noise; it
 * stays as it is without the gaps.
 */
TEST(SwerveCalibrationTest, drivingMissedInAGapDoesNotReachTheWindows) {
    const SwerveDrive drive;
    const LogSegment whole = record(drive);
    LogSegment segment = whole;
    segment.batches.clear();
    for (size_t i = 0; i < whole.batches.size(); i++)
        if (i % 75 < 50)
            segment.batches.push_back(whole.batches[i]);
    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> wholeResult = calibrateSwerveModules({whole}, errorMessage);
    ASSERT_TRUE(wholeResult.has_value()) << errorMessage;

    const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({segment}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    EXPECT_EQ(39u, result->timeGapCount);
    EXPECT_LT(result->startResidualMeters, 1.2 * wholeResult->startResidualMeters);
    EXPECT_LT(result->residualMeters, 1.2 * wholeResult->residualMeters);
    expectValues(drive, result.value(), 0.0015, 0.15 * DEGREES);
}

/**
 * A step in which a steering angle changes by more than a quarter turn holds a reading set anew, not steering, and takes no part: 30
 * such steps, each with one module's end angle 2 rad off, are counted and leave the values as they are. Steps with a reading no sensor
 * gives (a distance of 1e300 m, a distance that is not a number, a yaw change of ten turns) and steps without a duration are counted
 * apart.
 */
TEST(SwerveCalibrationTest, steeringJumpsAndUnusableStepsAreLeftOut) {
    const SwerveDrive drive;
    LogSegment segment = record(drive);
    for (size_t i = 100; i < 3000; i += 100)
        segment.batches[i].odometry[0].moduleReadings[i % 4].endSteeringAngleRadians += 2;
    segment.batches[150].odometry[0].moduleReadings[1].endSteeringAngleRadians += 2;
    segment.batches[250].odometry[0].moduleReadings[0].driveDistanceChangeMeters = 1e300;
    segment.batches[350].odometry[0].moduleReadings[3].driveDistanceChangeMeters = NAN;
    segment.batches[450].odometry[0].gyroYawChangeRadians = 20 * PI;
    segment.batches[550].odometry[0].endTimeSeconds = segment.batches[550].odometry[0].startTimeSeconds;
    segment.batches[650].odometry[0].startTimeSeconds = NAN;
    std::string errorMessage;

    const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules({segment}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    EXPECT_EQ(30u, result->leftOutSteps.steeringJump);
    EXPECT_EQ(3u, result->leftOutSteps.unusableReading);
    EXPECT_EQ(2u, result->leftOutSteps.unusableTime);
    EXPECT_EQ(0u, result->timeGapCount);
    expectValues(drive, result.value(), 0.001, 0.1 * DEGREES);
    EXPECT_TRUE(result->isConfirmed) << result->confirmation;
    const std::string report = formatSwerveReport(result.value());
    EXPECT_TRUE(contains(report, "2 without a duration, 3 with a reading no sensor gives, 30 with a steering angle set anew")) << report;
    const nlohmann::json leftOut = toJson(result.value()).at("steps").at("leftOut");
    EXPECT_EQ(30u, leftOut.at("steeringJump").get<size_t>());
    EXPECT_EQ(3u, leftOut.at("unusableReading").get<size_t>());
    EXPECT_EQ(2u, leftOut.at("unusableTime").get<size_t>());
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
    EXPECT_TRUE(contains(report, "spins more than the others through the whole log reads as a smaller wheel, one that drags as a larger one")) << report;
    EXPECT_TRUE(contains(report, "confirmed by the logs' two parts: every value is certain enough, and each part's values lower the kinematic "
                                 "residual in most of the other part's windows (")) << report;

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
    ASSERT_EQ(2u, json.at("heldOutParts").size());
    for (const nlohmann::json &heldOut : json.at("heldOutParts")) {
        EXPECT_GE(heldOut.at("loweredWindows").get<size_t>(), heldOut.at("minimumLoweredWindows").get<size_t>());
        EXPECT_LE(heldOut.at("loweredWindows").get<size_t>(), heldOut.at("windows").get<size_t>());
        EXPECT_GT(heldOut.at("kinematicResidualMeters").at("start").get<double>(), heldOut.at("kinematicResidualMeters").at("withValues").get<double>());
    }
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
