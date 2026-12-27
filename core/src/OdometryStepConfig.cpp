#include "gtsamlocalizer/OdometryStepConfig.h"

#include <cmath>

namespace gtsamlocalizer {
    namespace {
        struct NamedValue {
            const char *name;
            double value;
        };

        bool isAboveZero(double value) {
            return std::isfinite(value) && value > 0;
        }

        bool isZeroOrMore(double value) {
            return std::isfinite(value) && value >= 0;
        }
    }

    double OdometryStepConfig::calculateTranslationStandardDeviationMeters(double durationSeconds, double lengthMeters,
                                                                         double kinematicResidualMeters, double yawMismatchRadians,
                                                                         bool isCollision) const {
        return (isCollision ? collisionStandardDeviationFactor : 1) * (
                translationStandardDeviationFloorMetersPerSquareRootSecond * std::sqrt(durationSeconds) +
                translationStandardDeviationPerMeter * lengthMeters +
                kinematicResidualGain * kinematicResidualMeters +
                yawMismatchGainMetersPerRadian * yawMismatchRadians);
    }

    double OdometryStepConfig::calculateRotationStandardDeviationRadians(double durationSeconds, double rotationRadians, bool isGyroJump,
                                                                       bool isCollision) const {
        return (isCollision ? collisionStandardDeviationFactor : 1) * (
                rotationStandardDeviationFloorRadiansPerSquareRootSecond * std::sqrt(durationSeconds) +
                rotationStandardDeviationPerRadian * std::abs(rotationRadians) +
                (isGyroJump ? gyroJumpRotationStandardDeviationRadians : 0));
    }

    bool OdometryStepConfig::isValid(std::string &errorMessage) const {
        const NamedValue valuesAboveZero[] = {
                {"translationStandardDeviationFloorMetersPerSquareRootSecond", translationStandardDeviationFloorMetersPerSquareRootSecond},
                {"rotationStandardDeviationFloorRadiansPerSquareRootSecond", rotationStandardDeviationFloorRadiansPerSquareRootSecond},
                {"collisionStandardDeviationFactor", collisionStandardDeviationFactor},
                {"unexpectedGyroJumpThresholdRadians", unexpectedGyroJumpThresholdRadians},
                {"expectedGyroJumpThresholdRadians", expectedGyroJumpThresholdRadians},
                {"collisionHorizontalAccelerationThresholdG", collisionHorizontalAccelerationThresholdG},
                {"collisionTiltThresholdDegrees", collisionTiltThresholdDegrees}
        };
        const NamedValue valuesZeroOrMore[] = {
                {"translationStandardDeviationPerMeter", translationStandardDeviationPerMeter},
                {"kinematicResidualGain", kinematicResidualGain},
                {"yawMismatchGainMetersPerRadian", yawMismatchGainMetersPerRadian},
                {"rotationStandardDeviationPerRadian", rotationStandardDeviationPerRadian},
                {"gyroJumpRotationStandardDeviationRadians", gyroJumpRotationStandardDeviationRadians},
                {"expectedGyroJumpWindowSeconds", expectedGyroJumpWindowSeconds},
                {"collisionHoldSeconds", collisionHoldSeconds},
                {"moduleSlipRobustScaleMeters", moduleSlipRobustScaleMeters}
        };
        for (const NamedValue &namedValue : valuesAboveZero) {
            if (!isAboveZero(namedValue.value)) {
                errorMessage = std::string("OdometryStepConfig.") + namedValue.name + " must be above zero";
                return false;
            }
        }
        for (const NamedValue &namedValue : valuesZeroOrMore) {
            if (!isZeroOrMore(namedValue.value)) {
                errorMessage = std::string("OdometryStepConfig.") + namedValue.name + " must be zero or more";
                return false;
            }
        }
        return true;
    }
}
