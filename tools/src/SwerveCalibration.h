#pragma once

#include <Eigen/Core>
#include <nlohmann/json.hpp>

#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * One raw swerve odometry sample: per-module drive distances and steering angles, gyro yaw, collision flag, and an optional
     * reference pose (for example from a tag-anchored localizer solve) to separate gyro scale and bias from wheel scale.
     */
    struct RawSwerveSample {
        double timestampSeconds = 0;
        std::vector<double> moduleDistancesMeters;
        std::vector<double> moduleAnglesRadians;
        double gyroYawRadians = 0;
        bool isCollision = false;

        bool hasReferencePose = false;
        double referenceX = 0;
        double referenceY = 0;
        double referenceYawRadians = 0;
    };

    /** One raw swerve log file with its drivetrain module locations and time-ordered samples. */
    struct RawSwerveLog {
        std::string name;
        std::vector<Eigen::Vector2d> moduleLocations;
        std::vector<RawSwerveSample> samples;
    };

    struct SwerveCalibrationOptions {
        /** Steps longer than this are treated as gaps and left out. */
        double maximumStepDurationSeconds = 0.25;
        /** Steps whose gyro yaw change exceeds this are treated as gyro jumps and left out. */
        double maximumGyroJumpRadians = 0.5;
        /** Cauchy robust scale (in meters) applied to per-module kinematic residuals so slip bursts do not bias calibration. */
        double robustScaleMeters = 0.002;
        /** Relative weight on reference-pose translation residuals when reference poses are present. */
        double referenceTranslationWeight = 0.25;
        /** Relative weight on reference-pose yaw residuals (meters-equivalent per radian) when estimating gyro scale and bias. */
        double referenceYawWeight = 2.0;
        /** Whether to estimate gyro scale and bias when reference poses are available. */
        bool estimateGyroScaleAndBias = true;
    };

    struct SwerveModuleCalibrationResult {
        int moduleIndex = 0;
        Eigen::Vector2d location = Eigen::Vector2d::Zero();
        /** Multiplier on this module's drive distance (1.0 when nominal). */
        double wheelRadiusScale = 1.0;
        double wheelRadiusScaleStandardDeviation = NAN;
        /** Angle offset added to this module's raw steering angle, in radians. */
        double steerZeroOffsetRadians = 0.0;
        double steerZeroOffsetStandardDeviationRadians = NAN;
    };

    struct SwerveCalibrationResult {
        std::vector<SwerveModuleCalibrationResult> modules;

        bool hasGyroCalibration = false;
        double gyroScale = 1.0;
        double gyroScaleStandardDeviation = NAN;
        double gyroBiasRadPerSec = 0.0;
        double gyroBiasStandardDeviationRadPerSec = NAN;

        size_t totalSteps = 0;
        size_t usedSteps = 0;
        size_t droppedSteps = 0;
        double totalTranslationMeters = 0;
        double leftTurns = 0;
        double rightTurns = 0;
        double initialRmsKinematicResidualMeters = 0;
        double finalRmsKinematicResidualMeters = 0;

        bool isConfirmed = false;
        std::string confirmation;
        std::vector<std::string> warnings;
        std::vector<std::string> usedLogs;
    };

    /**
     * Loads a raw swerve CSV log.
     * <p>
     * Expected format:
     * <ul>
     *   <li>One {@code # module: x,y} metadata line per swerve module (meters in robot frame, in module order);</li>
     *   <li>Header row: {@code timestamp_s,gyro_yaw_rad,collision,m0_dist_m,m0_angle_rad,...} with optional trailing
     *       {@code ref_x_m,ref_y_m,ref_yaw_rad};</li>
     *   <li>Data rows in time order.</li>
     * </ul>
     */
    std::optional<RawSwerveLog> loadRawSwerveLog(const std::string &path, std::string &errorMessage);

    /**
     * Jointly calibrates per-module wheel radius scales and steering zero offsets (and, when reference poses are present, gyro scale and
     * bias) from raw swerve + gyro logs using Cauchy-weighted Levenberg-Marquardt on midpoint kinematic consistency.
     */
    std::optional<SwerveCalibrationResult> calibrateSwerve(const std::vector<RawSwerveLog> &logs,
                                                           const SwerveCalibrationOptions &options,
                                                           std::string &errorMessage);

    std::string formatSwerveReport(const SwerveCalibrationResult &result);

    nlohmann::json toJson(const SwerveCalibrationResult &result);
}
