#include "ConfigOverrides.h"

#include <cmath>
#include <map>
#include <stdexcept>

namespace gtsamlocalizer::tools {
    namespace {
        /** A field that cannot be applied, with its path in the JSON, which the caller reports. */
        struct OverrideError : std::runtime_error {
            using std::runtime_error::runtime_error;
        };

        double readNumber(const nlohmann::json &value, const std::string &path) {
            if (!value.is_number())
                throw OverrideError(path + " must be a number");
            return value.get<double>();
        }

        /**
         * The Java config keeps the settings most teams leave alone in a field of their own, and each camera's noise in another. This config
         * has them all in one list, so they are read with and without the field.
         */
        const std::string ADVANCED_FIELD = "advanced";
        const std::string CAMERA_NOISE_FIELD = "noiseValues";

        /** A standard deviation, a rate or a threshold. */
        double readPositiveNumber(const nlohmann::json &value, const std::string &path) {
            const double number = readNumber(value, path);
            if (!(number > 0) || !std::isfinite(number))
                throw OverrideError(path + " must be above zero, not " + value.dump());
            return number;
        }

        /** An interval or a wait, which zero turns off or makes immediate. */
        double readNonNegativeNumber(const nlohmann::json &value, const std::string &path) {
            const double number = readNumber(value, path);
            if (!(number >= 0) || !std::isfinite(number))
                throw OverrideError(path + " must be zero or more, not " + value.dump());
            return number;
        }

        int readInteger(const nlohmann::json &value, const std::string &path) {
            if (!value.is_number_integer())
                throw OverrideError(path + " must be an integer");
            return value.get<int>();
        }

        [[noreturn]] void throwFlagField(const std::string &path, const std::string &flag) {
            throw OverrideError(path + " is set by the command and its flags, not a --priors file: use " + flag);
        }

        void requireObject(const nlohmann::json &value, const std::string &path) {
            if (!value.is_object())
                throw OverrideError(path + " must be a JSON object");
        }

        template<typename Enum>
        Enum readEnum(const nlohmann::json &value, const std::string &path, const std::map<std::string, Enum> &names) {
            if (value.is_string()) {
                const auto entry = names.find(value.get<std::string>());
                if (entry != names.end())
                    return entry->second;
            }
            std::string allowed;
            for (const auto &[name, unused] : names)
                allowed += (allowed.empty() ? "" : ", ") + name;
            throw OverrideError(path + " must be one of " + allowed);
        }

        [[noreturn]] void throwUnknownField(const std::string &path) {
            throw OverrideError("The config has no field " + path + " that a --priors file may set");
        }

        void applyStandardDeviations(const nlohmann::json &json, const std::string &path, PoseStandardDeviations &standardDeviations) {
            requireObject(json, path);
            const std::map<std::string, double *> fields = {
                    {"x", &standardDeviations.x}, {"y", &standardDeviations.y}, {"z", &standardDeviations.z},
                    {"roll", &standardDeviations.roll}, {"pitch", &standardDeviations.pitch}, {"yaw", &standardDeviations.yaw}
            };
            for (const auto &[name, value] : json.items()) {
                const auto field = fields.find(name);
                if (field == fields.end())
                    throwUnknownField(path + "." + name);
                *field->second = readPositiveNumber(value, path + "." + name);
            }
        }

        void applyCamera(const nlohmann::json &json, const std::string &path, CameraConfig &camera) {
            requireObject(json, path);
            for (const auto &[name, value] : json.items()) {
                const std::string fieldPath = path + "." + name;
                if (name == CAMERA_NOISE_FIELD) {
                    applyCamera(value, fieldPath, camera);
                } else if (name == "pixelStandardDeviation") {
                    camera.pixelStandardDeviation = readPositiveNumber(value, fieldPath);
                } else if (name == "captureTimeStandardDeviationSeconds") {
                    camera.captureTimeStandardDeviationSeconds = readNonNegativeNumber(value, fieldPath);
                } else if (name == "tagShiftStandardDeviationPixels") {
                    camera.tagShiftStandardDeviationPixels = readNonNegativeNumber(value, fieldPath);
                } else if (name == "timeOffsetPriorStandardDeviationSeconds") {
                    camera.timeOffsetPriorStandardDeviationSeconds = readPositiveNumber(value, fieldPath);
                } else if (name == "mountPriorStandardDeviations") {
                    applyStandardDeviations(value, fieldPath, camera.mountPriorStandardDeviations);
                } else if (name == "intrinsicsPriorStandardDeviations") {
                    if (!value.is_array() || value.size() != static_cast<size_t>(CameraModel::INTRINSICS_DIMENSION))
                        throw OverrideError(fieldPath + " must be an array of " + std::to_string(CameraModel::INTRINSICS_DIMENSION) + " numbers");
                    for (int i = 0; i < CameraModel::INTRINSICS_DIMENSION; i++)
                        camera.intrinsicsPriorStandardDeviations(i) = readPositiveNumber(value[i], fieldPath + "[" + std::to_string(i) + "]");
                } else {
                    throwUnknownField(fieldPath);
                }
            }
        }

        void applyTagEstimation(const nlohmann::json &json, TagEstimationConfig &tagEstimation, OverrideScope scope) {
            requireObject(json, "tagEstimation");
            for (const auto &[name, value] : json.items()) {
                const std::string fieldPath = "tagEstimation." + name;
                if (scope == OverrideScope::CALIBRATION && name == "gauge")
                    throwFlagField(fieldPath, "--gauge");
                else if (scope == OverrideScope::CALIBRATION && name == "referenceTagID")
                    throwFlagField(fieldPath, "--tag");
                else if (scope == OverrideScope::CALIBRATION && name == "referenceTagHold")
                    throwFlagField(fieldPath, "--hold");
                else if (name == "gauge")
                    tagEstimation.gauge = readEnum(value, fieldPath, std::map<std::string, TagGauge>{
                            {"AVERAGE", TagGauge::AVERAGE}, {"REFERENCE_TAG", TagGauge::REFERENCE_TAG}});
                else if (name == "referenceTagID")
                    tagEstimation.referenceTagID = readInteger(value, fieldPath);
                else if (name == "referenceTagHold")
                    tagEstimation.referenceTagHold = readEnum(value, fieldPath, std::map<std::string, ReferenceTagHold>{
                            {"FULL_POSE", ReferenceTagHold::FULL_POSE}, {"PLANAR_POSE", ReferenceTagHold::PLANAR_POSE}});
                else if (name == "priorPositionStandardDeviationMeters")
                    tagEstimation.priorPositionStandardDeviationMeters = readPositiveNumber(value, fieldPath);
                else if (name == "priorAngleStandardDeviationRadians")
                    tagEstimation.priorAngleStandardDeviationRadians = readPositiveNumber(value, fieldPath);
                else if (name == "referenceTagHoldStandardDeviation")
                    tagEstimation.referenceTagHoldStandardDeviation = readPositiveNumber(value, fieldPath);
                else
                    throwUnknownField(fieldPath);
            }
        }

        void applyGyroTilt(const nlohmann::json &json, LocalizerConfig::GyroTilt &gyroTilt) {
            requireObject(json, "gyroTilt");
            for (const auto &[name, value] : json.items()) {
                const std::string fieldPath = "gyroTilt." + name;
                if (name == "isEnabled") {
                    if (!value.is_boolean())
                        throw OverrideError(fieldPath + " must be true or false, not " + value.dump());
                    gyroTilt.isEnabled = value.get<bool>();
                } else if (name == "heightStandardDeviationMeters") {
                    gyroTilt.heightStandardDeviationMeters = readPositiveNumber(value, fieldPath);
                } else if (name == "tiltStandardDeviationRadians") {
                    gyroTilt.tiltStandardDeviationRadians = readPositiveNumber(value, fieldPath);
                } else {
                    throwUnknownField(fieldPath);
                }
            }
        }

        void applyCameras(const nlohmann::json &json, LocalizerConfig &config) {
            requireObject(json, "cameras");
            if (json.contains("all")) {
                for (auto &[cameraID, camera] : config.cameras)
                    applyCamera(json.at("all"), "cameras.all", camera);
            }
            for (const auto &[name, value] : json.items()) {
                if (name == "all")
                    continue;
                int cameraID = 0;
                try {
                    size_t parsedLength = 0;
                    cameraID = std::stoi(name, &parsedLength);
                    if (parsedLength != name.size())
                        throw std::invalid_argument(name);
                } catch (const std::logic_error &) {
                    throw OverrideError("cameras." + name + " must be \"all\" or a camera ID");
                }
                const auto camera = config.cameras.find(cameraID);
                if (camera == config.cameras.end())
                    throw OverrideError("cameras." + name + " is not a camera of the batch file's config");
                applyCamera(value, "cameras." + name, camera->second);
            }
        }

        void applyOverrides(const nlohmann::json &overrides, LocalizerConfig &config, OverrideScope scope) {
            requireObject(overrides, "The --priors file");
            const std::map<std::string, double *> positiveNumbers = {
                    {"odometryScalePriorStandardDeviation", &config.odometryScalePriorStandardDeviation},
                    {"poseKeyRateHertz", &config.poseKeyRateHertz},
                    {"smootherLagSeconds", &config.smootherLagSeconds},
                    {"huberThreshold", &config.huberThreshold},
                    {"planarHeightStandardDeviationMeters", &config.planarHeightStandardDeviationMeters},
                    {"planarTiltStandardDeviationRadians", &config.planarTiltStandardDeviationRadians},
                    {"degradedAfterSeconds", &config.degradedAfterSeconds},
                    {"lostAfterSeconds", &config.lostAfterSeconds}
            };
            const std::map<std::string, double *> nonNegativeNumbers = {
                    {"covarianceIntervalSeconds", &config.covarianceIntervalSeconds},
                    {"estimationReportIntervalSeconds", &config.estimationReportIntervalSeconds},
                    {"estimationUpdateIntervalSeconds", &config.estimationUpdateIntervalSeconds},
                    {"maximumFrameWaitSeconds", &config.maximumFrameWaitSeconds}
            };
            for (const auto &[name, value] : overrides.items()) {
                const auto positiveNumber = positiveNumbers.find(name);
                const auto nonNegativeNumber = nonNegativeNumbers.find(name);
                if (name == ADVANCED_FIELD) {
                    applyOverrides(value, config, scope);
                } else if (scope == OverrideScope::CALIBRATION && name == "smootherLagSeconds") {
                    throwFlagField(name, "--lag");
                } else if (positiveNumber != positiveNumbers.end()) {
                    *positiveNumber->second = readPositiveNumber(value, name);
                } else if (nonNegativeNumber != nonNegativeNumbers.end()) {
                    *nonNegativeNumber->second = readNonNegativeNumber(value, name);
                } else if (name == "frameGateProbability") {
                    config.frameGateProbability = readPositiveNumber(value, name);
                    if (!(config.frameGateProbability < 1))
                        throw OverrideError(name + " must be below 1, not " + value.dump());
                } else if (name == "relinearizeSkip") {
                    config.relinearizeSkip = readInteger(value, name);
                    if (config.relinearizeSkip < 1)
                        throw OverrideError(name + " must be 1 or more, not " + value.dump());
                } else if (name == "tagEstimation") {
                    applyTagEstimation(value, config.tagEstimation, scope);
                } else if (name == "gyroTilt") {
                    applyGyroTilt(value, config.gyroTilt);
                } else if (name == "cameras") {
                    applyCameras(value, config);
                } else {
                    throwUnknownField(name);
                }
            }
            if (!(config.degradedAfterSeconds < config.lostAfterSeconds))
                throw OverrideError("degradedAfterSeconds must be below lostAfterSeconds: health becomes DEGRADED before it becomes LOST");
        }
    }

    bool applyConfigOverrides(const nlohmann::json &overrides, LocalizerConfig &config, std::string &errorMessage, OverrideScope scope) {
        LocalizerConfig changed = config;
        try {
            applyOverrides(overrides, changed, scope);
        } catch (const OverrideError &error) {
            errorMessage = error.what();
            return false;
        }
        config = changed;
        return true;
    }
}
