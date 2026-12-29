#pragma once

#include "gtsamlocalizer/LocalizerTypes.h"

#include <nlohmann/json.hpp>

#include <array>
#include <optional>
#include <string>

namespace gtsamlocalizer::tools {
    /**
     * The odometry noise formula of the Java library's GTSAMOdometryStepBuilder, with the fields and defaults of its OdometryStepConfig, so
     * the tools can recalculate a step's standard deviations from its quality signals and fit the formula's values. A shared table in the
     * core's test data keeps the two formulas equal.
     */
    struct OdometryNoiseModel {
        double translationStandardDeviationFloorMetersPerSquareRootSecond = 0.003;
        double translationStandardDeviationMetersPerSquareRootMeter = 0.005;
        double kinematicResidualSpeedGainSquareRootSeconds = 0.12;
        double yawMismatchSpeedGainMeterSquareRootSecondsPerRadian = 0.015;
        double rotationStandardDeviationFloorRadiansPerSquareRootSecond = 0.0015;
        double rotationStandardDeviationRadiansPerSquareRootRadian = 0.002;
        double gyroJumpRotationStandardDeviationRadians = 2 * 3.14159265358979323846 / 180;
        double collisionStandardDeviationFactor = 10;

        double calculateTranslationStandardDeviationMeters(double durationSeconds, double lengthMeters, double kinematicResidualMeters,
                                                           double yawMismatchRadians, bool isCollision) const;

        double calculateRotationStandardDeviationRadians(double durationSeconds, double rotationRadians, bool isGyroJump,
                                                         bool isCollision) const;

        /**
         * @return the step's standard deviations by this formula, from its quality signals, or nothing if the step has none
         */
        std::optional<PoseStandardDeviations> calculateStandardDeviations(const OdometryStep &step) const;

        /**
         * Gives every step of the batch that carries quality signals its standard deviations by this formula. The other steps keep theirs.
         */
        void applyTo(CycleBatch &batch) const;

        /**
         * @return the values as JSON, with OdometryStepConfig's field names
         */
        nlohmann::json toJson() const;

        /**
         * Reads the values from JSON with OdometryStepConfig's field names. Fields it does not have keep their values; the step builder's
         * thresholds, which the formula does not use, are skipped.
         *
         * @return false with the reason if a field has the wrong type or the JSON has a field no OdometryStepConfig has, such as one of the
         * earlier noise formula, whose value means something else in this one
         */
        bool readJson(const nlohmann::json &json, std::string &errorMessage);
    };

    /**
     * What a step adds to its translation variance for each of the formula's squared values: the floor's, the per square root of a meter's,
     * the residual gain's and the mismatch gain's, in this order. The variance is their sum, each times its squared value.
     */
    std::array<double, 4> calculateTranslationVarianceInputs(double durationSeconds, double lengthMeters, double kinematicResidualMeters,
                                                             double yawMismatchRadians);

    /**
     * The same for the rotation variance: the floor's, the per square root of a radian's and the gyro jump's.
     */
    std::array<double, 3> calculateRotationVarianceInputs(double durationSeconds, double rotationRadians, bool isGyroJump);

    /**
     * @return the yaw of a step's motion, in radians
     */
    double getYawRadians(const OdometryStep &step);

    /**
     * @return whether a step carries the quality signals of a step builder that fills them
     */
    bool hasQualitySignals(const OdometryStep &step);
}
