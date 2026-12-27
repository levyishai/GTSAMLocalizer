#include "OdometryNoiseModel.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <set>
#include <utility>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;

        double wrapAngle(double radians) {
            return std::remainder(radians, 2 * PI);
        }

        /** The formula's fields, by OdometryStepConfig's names. */
        const std::pair<const char *, double OdometryNoiseModel::*> FIELDS[] = {
                {"translationStandardDeviationFloorMetersPerSquareRootSecond",
                 &OdometryNoiseModel::translationStandardDeviationFloorMetersPerSquareRootSecond},
                {"translationStandardDeviationPerMeter", &OdometryNoiseModel::translationStandardDeviationPerMeter},
                {"kinematicResidualGain", &OdometryNoiseModel::kinematicResidualGain},
                {"yawMismatchGainMetersPerRadian", &OdometryNoiseModel::yawMismatchGainMetersPerRadian},
                {"rotationStandardDeviationFloorRadiansPerSquareRootSecond",
                 &OdometryNoiseModel::rotationStandardDeviationFloorRadiansPerSquareRootSecond},
                {"rotationStandardDeviationPerRadian", &OdometryNoiseModel::rotationStandardDeviationPerRadian},
                {"gyroJumpRotationStandardDeviationRadians", &OdometryNoiseModel::gyroJumpRotationStandardDeviationRadians},
                {"collisionStandardDeviationFactor", &OdometryNoiseModel::collisionStandardDeviationFactor}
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

    OdometryStepConfig OdometryNoiseModel::toStepConfig() const {
        OdometryStepConfig config;
        config.translationStandardDeviationFloorMetersPerSquareRootSecond = translationStandardDeviationFloorMetersPerSquareRootSecond;
        config.translationStandardDeviationPerMeter = translationStandardDeviationPerMeter;
        config.kinematicResidualGain = kinematicResidualGain;
        config.yawMismatchGainMetersPerRadian = yawMismatchGainMetersPerRadian;
        config.rotationStandardDeviationFloorRadiansPerSquareRootSecond = rotationStandardDeviationFloorRadiansPerSquareRootSecond;
        config.rotationStandardDeviationPerRadian = rotationStandardDeviationPerRadian;
        config.gyroJumpRotationStandardDeviationRadians = gyroJumpRotationStandardDeviationRadians;
        config.collisionStandardDeviationFactor = collisionStandardDeviationFactor;
        return config;
    }

    /** A step whose times are out of order, which the localizer drops, counts as one of no duration. */
    double OdometryNoiseModel::calculateTranslationStandardDeviationMeters(double durationSeconds, double lengthMeters,
                                                                         double kinematicResidualMeters, double yawMismatchRadians,
                                                                         bool isCollision) const {
        return toStepConfig().calculateTranslationStandardDeviationMeters(std::max(0.0, durationSeconds), lengthMeters, kinematicResidualMeters,
                                                                          yawMismatchRadians, isCollision);
    }

    double OdometryNoiseModel::calculateRotationStandardDeviationRadians(double durationSeconds, double rotationRadians, bool isGyroJump,
                                                                       bool isCollision) const {
        return toStepConfig().calculateRotationStandardDeviationRadians(std::max(0.0, durationSeconds), rotationRadians, isGyroJump, isCollision);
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

    double getYawRadians(const OdometryStep &step) {
        return step.motion.rotation().yaw();
    }

    bool hasQualitySignals(const OdometryStep &step) {
        return std::isfinite(step.wheelYawChangeRadians) && std::isfinite(step.kinematicResidualMeters);
    }
}
