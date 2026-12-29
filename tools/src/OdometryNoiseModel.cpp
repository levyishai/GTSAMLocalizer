#include "OdometryNoiseModel.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <map>
#include <set>
#include <utility>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        /** The shortest duration a residual or a mismatch is divided by, as in OdometryStepConfig. */
        constexpr double MINIMUM_SLIP_DURATION_SECONDS = 0.001;

        double wrapAngle(double radians) {
            return std::remainder(radians, 2 * PI);
        }

        double square(double value) {
            return value * value;
        }

        /** The formula's fields, by OdometryStepConfig's names. */
        const std::pair<const char *, double OdometryNoiseModel::*> FIELDS[] = {
                {"translationStandardDeviationFloorMetersPerSquareRootSecond",
                 &OdometryNoiseModel::translationStandardDeviationFloorMetersPerSquareRootSecond},
                {"translationStandardDeviationMetersPerSquareRootMeter",
                 &OdometryNoiseModel::translationStandardDeviationMetersPerSquareRootMeter},
                {"kinematicResidualSpeedGainSquareRootSeconds", &OdometryNoiseModel::kinematicResidualSpeedGainSquareRootSeconds},
                {"yawMismatchSpeedGainMeterSquareRootSecondsPerRadian",
                 &OdometryNoiseModel::yawMismatchSpeedGainMeterSquareRootSecondsPerRadian},
                {"rotationStandardDeviationFloorRadiansPerSquareRootSecond",
                 &OdometryNoiseModel::rotationStandardDeviationFloorRadiansPerSquareRootSecond},
                {"rotationStandardDeviationRadiansPerSquareRootRadian",
                 &OdometryNoiseModel::rotationStandardDeviationRadiansPerSquareRootRadian},
                {"gyroJumpRotationStandardDeviationRadians", &OdometryNoiseModel::gyroJumpRotationStandardDeviationRadians},
                {"collisionStandardDeviationFactor", &OdometryNoiseModel::collisionStandardDeviationFactor}
        };
        /**
         * The fields of the earlier noise formula, whose meaning depended on the odometry rate, each with the field that took its place. A
         * value of one is not a value of the other, so a file that has them is refused.
         */
        const std::map<std::string, std::string> REPLACED_FIELDS = {
                {"translationStandardDeviationPerMeter", "translationStandardDeviationMetersPerSquareRootMeter"},
                {"kinematicResidualGain", "kinematicResidualSpeedGainSquareRootSeconds"},
                {"yawMismatchGainMetersPerRadian", "yawMismatchSpeedGainMeterSquareRootSecondsPerRadian"},
                {"rotationStandardDeviationPerRadian", "rotationStandardDeviationRadiansPerSquareRootRadian"}
        };
        /**
         * The step builder's settings that are not part of the noise formula: its thresholds and its options. A file the robot code's
         * config wrote may have them, and they are skipped.
         */
        const std::set<std::string> OTHER_STEP_BUILDER_FIELDS = {
                "unexpectedGyroJumpThresholdRadians", "expectedGyroJumpThresholdRadians", "expectedGyroJumpWindowSeconds",
                "collisionHorizontalAccelerationThresholdG", "collisionTiltThresholdDegrees", "collisionHoldSeconds",
                "isMidpointSteeringAngleEnabled", "moduleSlipRejectionSpeedMetersPerSecond", "shouldRecordModuleReadings"
        };
    }

    double OdometryNoiseModel::calculateTranslationStandardDeviationMeters(double durationSeconds, double lengthMeters,
                                                                         double kinematicResidualMeters, double yawMismatchRadians,
                                                                         bool isCollision) const {
        const auto [duration, length, residual, mismatch] = calculateTranslationVarianceInputs(durationSeconds, lengthMeters,
                                                                                              kinematicResidualMeters, yawMismatchRadians);
        const double variance = square(translationStandardDeviationFloorMetersPerSquareRootSecond) * duration +
                                square(translationStandardDeviationMetersPerSquareRootMeter) * length +
                                square(kinematicResidualSpeedGainSquareRootSeconds) * residual +
                                square(yawMismatchSpeedGainMeterSquareRootSecondsPerRadian) * mismatch;
        return (isCollision ? collisionStandardDeviationFactor : 1) * std::sqrt(variance);
    }

    double OdometryNoiseModel::calculateRotationStandardDeviationRadians(double durationSeconds, double rotationRadians, bool isGyroJump,
                                                                       bool isCollision) const {
        const auto [duration, rotation, gyroJump] = calculateRotationVarianceInputs(durationSeconds, rotationRadians, isGyroJump);
        const double variance = square(rotationStandardDeviationFloorRadiansPerSquareRootSecond) * duration +
                                square(rotationStandardDeviationRadiansPerSquareRootRadian) * rotation +
                                square(gyroJumpRotationStandardDeviationRadians) * gyroJump;
        return (isCollision ? collisionStandardDeviationFactor : 1) * std::sqrt(variance);
    }

    /**
     * As the step builder does: the length is the planar motion's, the mismatch is the wheels' yaw change minus the step's (zero on a gyro
     * jump, whose rotation is the wheels'), and every translation axis gets the translation's standard deviation and every rotation axis
     * the rotation's.
     */
    std::optional<PoseStandardDeviations> OdometryNoiseModel::calculateStandardDeviations(const OdometryStep &step) const {
        if (!hasQualitySignals(step))
            return std::nullopt;
        const double durationSeconds = step.endTimeSeconds - step.startTimeSeconds;
        const double yawRadians = getYawRadians(step);
        const double yawMismatchRadians = step.isGyroJump ? 0 : std::abs(wrapAngle(step.wheelYawChangeRadians - yawRadians));
        const double translationMeters = calculateTranslationStandardDeviationMeters(
                durationSeconds, std::hypot(step.motion.x(), step.motion.y()), step.kinematicResidualMeters, yawMismatchRadians,
                step.isCollisionDetected);
        const double rotationRadians = calculateRotationStandardDeviationRadians(durationSeconds, yawRadians, step.isGyroJump,
                                                                                 step.isCollisionDetected);
        return PoseStandardDeviations{translationMeters, translationMeters, translationMeters, rotationRadians, rotationRadians,
                                      rotationRadians};
    }

    void OdometryNoiseModel::applyTo(CycleBatch &batch) const {
        for (OdometryStep &step : batch.odometry) {
            const std::optional<PoseStandardDeviations> standardDeviations = calculateStandardDeviations(step);
            if (standardDeviations.has_value())
                step.standardDeviations = standardDeviations.value();
        }
    }

    nlohmann::json OdometryNoiseModel::toJson() const {
        nlohmann::json json = nlohmann::json::object();
        for (const auto &[name, field] : FIELDS)
            json[name] = this->*field;
        return json;
    }

    bool OdometryNoiseModel::readJson(const nlohmann::json &json, std::string &errorMessage) {
        if (!json.is_object()) {
            errorMessage = "The odometry noise must be a JSON object";
            return false;
        }
        OdometryNoiseModel read = *this;
        for (const auto &[name, value] : json.items()) {
            if (OTHER_STEP_BUILDER_FIELDS.count(name) > 0)
                continue;
            const auto field = std::find_if(std::begin(FIELDS), std::end(FIELDS), [&](const auto &entry) {
                return name == entry.first;
            });
            if (const auto replaced = REPLACED_FIELDS.find(name); replaced != REPLACED_FIELDS.end()) {
                errorMessage = "The odometry noise field " + name + " is of an earlier noise formula, whose values depended on the odometry "
                               "rate. " + replaced->second + " took its place, with other values: fit the noise again (--fit-noise), or "
                               "convert the value as the odometry page of the documentation says";
                return false;
            }
            if (field == std::end(FIELDS)) {
                errorMessage = "OdometryStepConfig has no field " + name;
                return false;
            }
            if (!value.is_number()) {
                errorMessage = "The odometry noise field " + name + " must be a number";
                return false;
            }
            read.*(field->second) = value.get<double>();
        }
        // A floor of zero gives a robot at rest a standard deviation of zero, which the localizer drops; a negative value is no noise.
        for (const auto &[name, field] : FIELDS) {
            const double value = read.*field;
            const bool isFloor = field == &OdometryNoiseModel::translationStandardDeviationFloorMetersPerSquareRootSecond ||
                                 field == &OdometryNoiseModel::rotationStandardDeviationFloorRadiansPerSquareRootSecond ||
                                 field == &OdometryNoiseModel::collisionStandardDeviationFactor;
            if (!std::isfinite(value) || value < 0 || (isFloor && !(value > 0))) {
                errorMessage = std::string("The odometry noise field ") + name + (isFloor ? " must be above zero" : " must be zero or more");
                return false;
            }
        }
        *this = read;
        return true;
    }

    std::array<double, 4> calculateTranslationVarianceInputs(double durationSeconds, double lengthMeters, double kinematicResidualMeters,
                                                             double yawMismatchRadians) {
        const double slipDurationSeconds = std::max(durationSeconds, MINIMUM_SLIP_DURATION_SECONDS);
        return {std::max(0.0, durationSeconds), lengthMeters, square(kinematicResidualMeters) / slipDurationSeconds,
                square(yawMismatchRadians) / slipDurationSeconds};
    }

    std::array<double, 3> calculateRotationVarianceInputs(double durationSeconds, double rotationRadians, bool isGyroJump) {
        return {std::max(0.0, durationSeconds), std::abs(rotationRadians), isGyroJump ? 1.0 : 0.0};
    }

    double getYawRadians(const OdometryStep &step) {
        return step.motion.rotation().yaw();
    }

    bool hasQualitySignals(const OdometryStep &step) {
        return std::isfinite(step.wheelYawChangeRadians) && std::isfinite(step.kinematicResidualMeters);
    }
}
