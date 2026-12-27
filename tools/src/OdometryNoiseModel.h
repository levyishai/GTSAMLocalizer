#pragma once

#include "gtsamlocalizer/LocalizerTypes.h"
#include "gtsamlocalizer/OdometryStepConfig.h"

#include <nlohmann/json.hpp>

#include <optional>
#include <string>

namespace gtsamlocalizer::tools {
    /**
     * The values of the odometry noise formula, with the fields and defaults of OdometryStepConfig, so the tools can recalculate a step's
     * standard deviations from its quality signals and fit the formula's values. The formula itself is the core's, in OdometryStepConfig,
     * which the step builder uses too.
     */
    struct OdometryNoiseModel {
        double translationStandardDeviationFloorMetersPerSquareRootSecond = 0.003;
        double translationStandardDeviationPerMeter = 0.02;
        double kinematicResidualGain = 1;
        double yawMismatchGainMetersPerRadian = 0.1;
        double rotationStandardDeviationFloorRadiansPerSquareRootSecond = 0.0015;
        double rotationStandardDeviationPerRadian = 0.01;
        double gyroJumpRotationStandardDeviationRadians = 2 * 3.14159265358979323846 / 180;
        double collisionStandardDeviationFactor = 10;

        /** @return a step builder's config with these values, and the defaults for the thresholds and options the formula does not use */
        OdometryStepConfig toStepConfig() const;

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
         * @return false with the reason if a field has the wrong type or the JSON has a field no OdometryStepConfig has
         */
        bool readJson(const nlohmann::json &json, std::string &errorMessage);
    };

    /**
     * @return the yaw of a step's motion, in radians
     */
    double getYawRadians(const OdometryStep &step);

    /**
     * @return whether a step carries the quality signals of a step builder that fills them
     */
    bool hasQualitySignals(const OdometryStep &step);
}
