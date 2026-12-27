#include "gtsamlocalizer/OdometryStepConfig.h"

#include <cmath>
#include <sstream>

namespace gtsamlocalizer {
    namespace {
        /** A field that holds a number, by its name. */
        struct NumberField {
            const char *name;
            double OdometryStepConfig::*value;
        };

        constexpr size_t MIDPOINT_FLAG_INDEX = 14, SLIP_REJECTION_INDEX = 15, MODULE_READINGS_FLAG_INDEX = 16;

        const std::array<const char *, OdometryStepConfig::FIELD_COUNT> FIELD_NAMES = {
                "translationStandardDeviationFloorMetersPerSquareRootSecond",
                "translationStandardDeviationPerMeter",
                "kinematicResidualGain",
                "yawMismatchGainMetersPerRadian",
                "rotationStandardDeviationFloorRadiansPerSquareRootSecond",
                "rotationStandardDeviationPerRadian",
                "unexpectedGyroJumpThresholdRadians",
                "expectedGyroJumpThresholdRadians",
                "expectedGyroJumpWindowSeconds",
                "gyroJumpRotationStandardDeviationRadians",
                "collisionHorizontalAccelerationThresholdG",
                "collisionTiltThresholdDegrees",
                "collisionHoldSeconds",
                "collisionStandardDeviationFactor",
                "isMidpointSteeringAngleEnabled",
                "moduleSlipRejectionSpeedMetersPerSecond",
                "shouldRecordModuleReadings"
        };

        /** The fields that hold numbers, in the order of the names; the fields from the first flag on are handled on their own. */
        double OdometryStepConfig::*const NUMBERS_BEFORE_THE_FLAGS[] = {
                &OdometryStepConfig::translationStandardDeviationFloorMetersPerSquareRootSecond,
                &OdometryStepConfig::translationStandardDeviationPerMeter,
                &OdometryStepConfig::kinematicResidualGain,
                &OdometryStepConfig::yawMismatchGainMetersPerRadian,
                &OdometryStepConfig::rotationStandardDeviationFloorRadiansPerSquareRootSecond,
                &OdometryStepConfig::rotationStandardDeviationPerRadian,
                &OdometryStepConfig::unexpectedGyroJumpThresholdRadians,
                &OdometryStepConfig::expectedGyroJumpThresholdRadians,
                &OdometryStepConfig::expectedGyroJumpWindowSeconds,
                &OdometryStepConfig::gyroJumpRotationStandardDeviationRadians,
                &OdometryStepConfig::collisionHorizontalAccelerationThresholdG,
                &OdometryStepConfig::collisionTiltThresholdDegrees,
                &OdometryStepConfig::collisionHoldSeconds,
                &OdometryStepConfig::collisionStandardDeviationFactor
        };

        /** The values that must be above zero, and then those that may be zero, in the order the Java config checks them. */
        const NumberField FIELDS_ABOVE_ZERO[] = {
                {"translationStandardDeviationFloorMetersPerSquareRootSecond",
                        &OdometryStepConfig::translationStandardDeviationFloorMetersPerSquareRootSecond},
                {"rotationStandardDeviationFloorRadiansPerSquareRootSecond",
                        &OdometryStepConfig::rotationStandardDeviationFloorRadiansPerSquareRootSecond},
                {"collisionStandardDeviationFactor", &OdometryStepConfig::collisionStandardDeviationFactor},
                {"unexpectedGyroJumpThresholdRadians", &OdometryStepConfig::unexpectedGyroJumpThresholdRadians},
                {"expectedGyroJumpThresholdRadians", &OdometryStepConfig::expectedGyroJumpThresholdRadians},
                {"collisionHorizontalAccelerationThresholdG", &OdometryStepConfig::collisionHorizontalAccelerationThresholdG},
                {"collisionTiltThresholdDegrees", &OdometryStepConfig::collisionTiltThresholdDegrees}
        };
        const NumberField FIELDS_ZERO_OR_MORE[] = {
                {"translationStandardDeviationPerMeter", &OdometryStepConfig::translationStandardDeviationPerMeter},
                {"kinematicResidualGain", &OdometryStepConfig::kinematicResidualGain},
                {"yawMismatchGainMetersPerRadian", &OdometryStepConfig::yawMismatchGainMetersPerRadian},
                {"rotationStandardDeviationPerRadian", &OdometryStepConfig::rotationStandardDeviationPerRadian},
                {"gyroJumpRotationStandardDeviationRadians", &OdometryStepConfig::gyroJumpRotationStandardDeviationRadians},
                {"expectedGyroJumpWindowSeconds", &OdometryStepConfig::expectedGyroJumpWindowSeconds},
                {"collisionHoldSeconds", &OdometryStepConfig::collisionHoldSeconds},
                {"moduleSlipRejectionSpeedMetersPerSecond", &OdometryStepConfig::moduleSlipRejectionSpeedMetersPerSecond}
        };

        std::string describe(const NumberField &field, double value, const char *requirement) {
            std::ostringstream message;
            message << "OdometryStepConfig." << field.name << " must be " << requirement << ", not " << value;
            return message.str();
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
        for (const NumberField &field : FIELDS_ABOVE_ZERO) {
            const double value = this->*field.value;
            if (!(value > 0) || !std::isfinite(value)) {
                errorMessage = describe(field, value, "above zero");
                return false;
            }
        }
        for (const NumberField &field : FIELDS_ZERO_OR_MORE) {
            const double value = this->*field.value;
            if (!(value >= 0) || !std::isfinite(value)) {
                errorMessage = describe(field, value, "zero or more");
                return false;
            }
        }
        return true;
    }

    const std::array<const char *, OdometryStepConfig::FIELD_COUNT> &OdometryStepConfig::getFieldNames() {
        return FIELD_NAMES;
    }

    bool OdometryStepConfig::isFlag(size_t fieldIndex) {
        return fieldIndex == MIDPOINT_FLAG_INDEX || fieldIndex == MODULE_READINGS_FLAG_INDEX;
    }

    std::array<double, OdometryStepConfig::FIELD_COUNT> OdometryStepConfig::toValues() const {
        std::array<double, FIELD_COUNT> values{};
        for (size_t i = 0; i < MIDPOINT_FLAG_INDEX; i++)
            values[i] = this->*NUMBERS_BEFORE_THE_FLAGS[i];
        values[MIDPOINT_FLAG_INDEX] = isMidpointSteeringAngleEnabled ? 1 : 0;
        values[SLIP_REJECTION_INDEX] = moduleSlipRejectionSpeedMetersPerSecond;
        values[MODULE_READINGS_FLAG_INDEX] = shouldRecordModuleReadings ? 1 : 0;
        return values;
    }

    OdometryStepConfig OdometryStepConfig::fromValues(const std::array<double, FIELD_COUNT> &values) {
        OdometryStepConfig config;
        for (size_t i = 0; i < MIDPOINT_FLAG_INDEX; i++)
            config.*NUMBERS_BEFORE_THE_FLAGS[i] = values[i];
        config.isMidpointSteeringAngleEnabled = values[MIDPOINT_FLAG_INDEX] != 0;
        config.moduleSlipRejectionSpeedMetersPerSecond = values[SLIP_REJECTION_INDEX];
        config.shouldRecordModuleReadings = values[MODULE_READINGS_FLAG_INDEX] != 0;
        return config;
    }
}
