#include "CommandLine.h"
#include "SwerveCalibration.h"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>

using namespace gtsamlocalizer::tools;

namespace {
    constexpr double PI = 3.14159265358979323846;

    std::vector<Eigen::Vector2d> createSquareModules() {
        return {
                {0.30, 0.30},
                {0.30, -0.30},
                {-0.30, 0.30},
                {-0.30, -0.30}
        };
    }

    /**
     * Generates a synthetic raw swerve log by integrating a smooth drive + strafe + CW/CCW spin trajectory with known per-module wheel
     * scales, steering zero offsets, gyro scale, gyro bias, optional encoder noise, and optional single-wheel slip bursts.
     */
    RawSwerveLog generateSyntheticSwerveLog(const std::vector<Eigen::Vector2d> &locations,
                                            const std::vector<double> &trueScales,
                                            const std::vector<double> &trueSteerOffsetsRad,
                                            double trueGyroScale,
                                            double trueGyroBiasRadPerSec,
                                            bool includeSpin,
                                            bool includeReferencePose,
                                            bool injectSlipBursts,
                                            double noiseMeters = 1e-4) {
        RawSwerveLog log;
        log.name = "synthetic";
        log.moduleLocations = locations;

        const size_t nMod = locations.size();
        const double dt = 0.02;
        const int steps = 600; // 12 seconds
        std::mt19937 rng(42);
        std::normal_distribution<double> distNoise(0.0, noiseMeters);
        std::normal_distribution<double> angleNoise(0.0, noiseMeters > 0 ? 0.001 : 0.0);
        std::normal_distribution<double> gyroNoise(0.0, noiseMeters > 0 ? 0.0005 : 0.0);
        std::normal_distribution<double> refPosNoise(0.0, noiseMeters > 0 ? 0.001 : 0.0);
        std::normal_distribution<double> refYawNoise(0.0, noiseMeters > 0 ? 0.0005 : 0.0);

        double x = 0, y = 0, yaw = 0;
        double rawGyroYaw = 0;
        std::vector<double> rawDistances(nMod, 0.0);
        std::vector<double> rawAngles(nMod, 0.0);

        auto recordSample = [&](double t) {
            RawSwerveSample sample;
            sample.timestampSeconds = t;
            sample.moduleDistancesMeters = rawDistances;
            sample.moduleAnglesRadians = rawAngles;
            sample.gyroYawRadians = rawGyroYaw;
            if (includeReferencePose) {
                sample.hasReferencePose = true;
                sample.referenceX = x + refPosNoise(rng);
                sample.referenceY = y + refPosNoise(rng);
                sample.referenceYawRadians = yaw + refYawNoise(rng);
            }
            log.samples.push_back(std::move(sample));
        };

        auto velocityAt = [&](double t) {
            // Smooth continuous drive + strafe + CW/CCW spin trajectory (no instantaneous 90 deg steering teleports).
            const double vx = 1.1 * std::sin(0.9 * t) + 0.4 * std::cos(0.45 * t);
            const double vy = 1.0 * std::cos(0.7 * t) - 0.3 * std::sin(0.35 * t);
            const double omega = includeSpin ? (2.2 * std::sin(0.55 * t)) : 0.0;
            return Eigen::Vector3d(vx, vy, omega);
        };

        // Initialize module angles to match t = 0 motion.
        {
            const Eigen::Vector3d v0 = velocityAt(0.0);
            for (size_t i = 0; i < nMod; i++) {
                const double mx = v0.x() - v0.z() * locations[i].y();
                const double my = v0.y() + v0.z() * locations[i].x();
                rawAngles[i] = std::atan2(my, mx) - trueSteerOffsetsRad[i];
            }
        }
        recordSample(0.0);

        for (int k = 1; k <= steps; k++) {
            const double t = k * dt;
            const Eigen::Vector3d vMid = velocityAt(t - 0.5 * dt);
            const Eigen::Vector3d vEnd = velocityAt(t);

            const double dx = vMid.x() * dt;
            const double dy = vMid.y() * dt;
            const double dtheta = vMid.z() * dt;

            for (size_t i = 0; i < nMod; i++) {
                const double mx = dx - dtheta * locations[i].y();
                const double my = dy + dtheta * locations[i].x();
                const double trueDist = std::hypot(mx, my);
                const double endMx = vEnd.x() - vEnd.z() * locations[i].y();
                const double endMy = vEnd.y() + vEnd.z() * locations[i].x();
                const double endAngle = (std::hypot(endMx, endMy) > 1e-6) ? std::atan2(endMy, endMx) : rawAngles[i] + trueSteerOffsetsRad[i];

                double rawDelta = trueDist / trueScales[i] + distNoise(rng);
                if (injectSlipBursts && (k % 15 == 0) && (i == static_cast<size_t>(k / 15) % nMod))
                    rawDelta += 0.035; // 3.5 cm single-wheel slip burst

                rawDistances[i] += rawDelta;
                rawAngles[i] = endAngle - trueSteerOffsetsRad[i] + angleNoise(rng);
            }

            // Advance true robot pose by exact SE(2) step.
            const double midYaw = yaw + 0.5 * dtheta;
            x += dx * std::cos(midYaw) - dy * std::sin(midYaw);
            y += dx * std::sin(midYaw) + dy * std::cos(midYaw);
            yaw += dtheta;

            // Raw gyro obeys: true_dtheta = trueGyroScale * raw_dtheta - trueGyroBias * dt
            // => raw_dtheta = (true_dtheta + trueGyroBias * dt) / trueGyroScale
            rawGyroYaw += (dtheta + trueGyroBiasRadPerSec * dt) / trueGyroScale + gyroNoise(rng);

            recordSample(t);
        }
        return log;
    }
}

TEST(SwerveCalibrationTest, recoversPerModuleWheelScalesAndSteerZeroOffsetsWithoutVision) {
    const std::vector<Eigen::Vector2d> locations = createSquareModules();
    const std::vector<double> trueScales = {1.032, 0.975, 1.014, 0.986};
    const std::vector<double> trueSteerOffsets = {
            2.4 * PI / 180.0, -1.9 * PI / 180.0, 1.3 * PI / 180.0, -2.1 * PI / 180.0
    };
    const RawSwerveLog log = generateSyntheticSwerveLog(
            locations, trueScales, trueSteerOffsets, 1.0, 0.0,
            /*includeSpin=*/true, /*includeReferencePose=*/false, /*injectSlipBursts=*/false);

    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> result = calibrateSwerve({log}, SwerveCalibrationOptions{}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    std::cout << formatSwerveReport(result.value());
    EXPECT_TRUE(result->isConfirmed) << result->confirmation;
    EXPECT_FALSE(result->hasGyroCalibration);
    EXPECT_LT(result->finalRmsKinematicResidualMeters, result->initialRmsKinematicResidualMeters * 0.3);

    ASSERT_EQ(4u, result->modules.size());
    for (size_t i = 0; i < 4; i++) {
        EXPECT_NEAR(trueScales[i], result->modules[i].wheelRadiusScale, 0.002) << "module " << i;
        EXPECT_NEAR(trueSteerOffsets[i], result->modules[i].steerZeroOffsetRadians, 0.15 * PI / 180.0) << "module " << i;
    }
}

TEST(SwerveCalibrationTest, separatesGyroScaleAndBiasFromWheelScalesUsingReferencePoses) {
    const std::vector<Eigen::Vector2d> locations = createSquareModules();
    const std::vector<double> trueScales = {1.028, 1.012, 0.991, 1.019};
    const std::vector<double> trueSteerOffsets = {
            1.5 * PI / 180.0, -1.2 * PI / 180.0, 0.8 * PI / 180.0, -1.7 * PI / 180.0
    };
    const double trueGyroScale = 1.018;
    const double trueGyroBias = 0.008; // rad/s

    const RawSwerveLog log = generateSyntheticSwerveLog(
            locations, trueScales, trueSteerOffsets, trueGyroScale, trueGyroBias,
            /*includeSpin=*/true, /*includeReferencePose=*/true, /*injectSlipBursts=*/false);

    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> result = calibrateSwerve({log}, SwerveCalibrationOptions{}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    std::cout << formatSwerveReport(result.value());
    EXPECT_TRUE(result->isConfirmed) << result->confirmation;
    EXPECT_TRUE(result->hasGyroCalibration);
    EXPECT_NEAR(trueGyroScale, result->gyroScale, 0.002);
    EXPECT_NEAR(trueGyroBias, result->gyroBiasRadPerSec, 0.002);
    for (size_t i = 0; i < 4; i++) {
        EXPECT_NEAR(trueScales[i], result->modules[i].wheelRadiusScale, 0.003) << "module " << i;
        EXPECT_NEAR(trueSteerOffsets[i], result->modules[i].steerZeroOffsetRadians, 0.2 * PI / 180.0) << "module " << i;
    }

    const nlohmann::json json = toJson(result.value());
    EXPECT_TRUE(json.at("confirmed").get<bool>());
    EXPECT_EQ(4u, json.at("wheelRadiusScales").size());
    EXPECT_EQ(4u, json.at("steerZeroOffsetsRadians").size());
    EXPECT_TRUE(json.at("gyro").at("estimated").get<bool>());
}

TEST(SwerveCalibrationTest, robustWeightingResistsSingleWheelSlipBursts) {
    const std::vector<Eigen::Vector2d> locations = createSquareModules();
    const std::vector<double> trueScales = {1.025, 0.980, 1.010, 0.990};
    const std::vector<double> trueSteerOffsets = {
            1.8 * PI / 180.0, -1.5 * PI / 180.0, 1.0 * PI / 180.0, -1.4 * PI / 180.0
    };
    const RawSwerveLog log = generateSyntheticSwerveLog(
            locations, trueScales, trueSteerOffsets, 1.0, 0.0,
            /*includeSpin=*/true, /*includeReferencePose=*/false, /*injectSlipBursts=*/true);

    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> result = calibrateSwerve({log}, SwerveCalibrationOptions{}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    for (size_t i = 0; i < 4; i++) {
        EXPECT_NEAR(trueScales[i], result->modules[i].wheelRadiusScale, 0.004) << "module " << i;
        EXPECT_NEAR(trueSteerOffsets[i], result->modules[i].steerZeroOffsetRadians, 0.25 * PI / 180.0) << "module " << i;
    }
}

TEST(SwerveCalibrationTest, straightOnlyLogIsFlaggedNotConfirmedDueToUnobservability) {
    const std::vector<Eigen::Vector2d> locations = createSquareModules();
    const std::vector<double> trueScales = {1.02, 0.98, 1.01, 0.99};
    const std::vector<double> trueSteerOffsets = {0.01, -0.01, 0.01, -0.01};
    const RawSwerveLog log = generateSyntheticSwerveLog(
            locations, trueScales, trueSteerOffsets, 1.0, 0.0,
            /*includeSpin=*/false, /*includeReferencePose=*/false, /*injectSlipBursts=*/false);

    std::string errorMessage;
    const std::optional<SwerveCalibrationResult> result = calibrateSwerve({log}, SwerveCalibrationOptions{}, errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage;
    EXPECT_FALSE(result->isConfirmed);
    EXPECT_NE(std::string::npos, result->confirmation.find("not confirmed")) << result->confirmation;
}

TEST(SwerveCalibrationTest, csvRoundTripAndCommandLineParsing) {
    const std::filesystem::path csvPath = std::filesystem::temp_directory_path() / "gtsamlocalizer_swerve_cal_test.csv";
    {
        std::ofstream out(csvPath);
        out << "# module: 0.30, 0.30\n";
        out << "# module: 0.30, -0.30\n";
        out << "# module: -0.30, 0.30\n";
        out << "# module: -0.30, -0.30\n";
        out << "timestamp_s,gyro_yaw_rad,collision,m0_dist_m,m0_angle_rad,m1_dist_m,m1_angle_rad,m2_dist_m,m2_angle_rad,m3_dist_m,m3_angle_rad,ref_x_m,ref_y_m,ref_yaw_rad\n";
        out << "0.00,0.0,0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0\n";
        out << "0.02,0.0,0,0.02,0.0,0.02,0.0,0.02,0.0,0.02,0.0,0.02,0.0,0.0\n";
    }

    std::string errorMessage;
    const std::optional<RawSwerveLog> loaded = loadRawSwerveLog(csvPath.string(), errorMessage);
    std::error_code ignored;
    std::filesystem::remove(csvPath, ignored);

    ASSERT_TRUE(loaded.has_value()) << errorMessage;
    EXPECT_EQ(4u, loaded->moduleLocations.size());
    ASSERT_EQ(2u, loaded->samples.size());
    EXPECT_TRUE(loaded->samples[1].hasReferencePose);
    EXPECT_DOUBLE_EQ(0.02, loaded->samples[1].referenceX);

    const std::optional<Options> parsed = parseCommandLine({"swerve", "--output", "out-dir", "log.csv"}, errorMessage);
    ASSERT_TRUE(parsed.has_value()) << errorMessage;
    EXPECT_EQ(Command::SWERVE, parsed->command);
    EXPECT_EQ("out-dir", parsed->outputDirectory.value_or(""));
    ASSERT_EQ(1u, parsed->batchFiles.size());
    EXPECT_EQ("log.csv", parsed->batchFiles[0]);
    EXPECT_NE(std::string::npos, getHelpText(Command::SWERVE).find("gtsamcalibrator swerve"));
}
