#include "ConfigOverrides.h"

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

        int readInteger(const nlohmann::json &value, const std::string &path) {
            if (!value.is_number_integer())
                throw OverrideError(path + " must be an integer");
            return value.get<int>();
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
                *field->second = readNumber(value, path + "." + name);
            }
        }

        void applyCamera(const nlohmann::json &json, const std::string &path, CameraConfig &camera) {
            requireObject(json, path);
            for (const auto &[name, value] : json.items()) {
                const std::string fieldPath = path + "." + name;
                if (name == "pixelStandardDeviation") {
                    camera.pixelStandardDeviation = readNumber(value, fieldPath);
                } else if (name == "timeOffsetPriorStandardDeviationSeconds") {
                    camera.timeOffsetPriorStandardDeviationSeconds = readNumber(value, fieldPath);
                } else if (name == "mountPriorStandardDeviations") {
                    applyStandardDeviations(value, fieldPath, camera.mountPriorStandardDeviations);
                } else if (name == "intrinsicsPriorStandardDeviations") {
                    if (!value.is_array() || value.size() != static_cast<size_t>(CameraModel::INTRINSICS_DIMENSION))
                        throw OverrideError(fieldPath + " must be an array of " + std::to_string(CameraModel::INTRINSICS_DIMENSION) + " numbers");
                    for (int i = 0; i < CameraModel::INTRINSICS_DIMENSION; i++)
                        camera.intrinsicsPriorStandardDeviations(i) = readNumber(value[i], fieldPath + "[" + std::to_string(i) + "]");
                } else {
                    throwUnknownField(fieldPath);
                }
            }
        }

        void applyTagEstimation(const nlohmann::json &json, TagEstimationConfig &tagEstimation) {
            requireObject(json, "tagEstimation");
            for (const auto &[name, value] : json.items()) {
                const std::string fieldPath = "tagEstimation." + name;
                if (name == "gauge")
                    tagEstimation.gauge = readEnum(value, fieldPath, std::map<std::string, TagGauge>{
                            {"AVERAGE", TagGauge::AVERAGE}, {"REFERENCE_TAG", TagGauge::REFERENCE_TAG}});
                else if (name == "referenceTagID")
                    tagEstimation.referenceTagID = readInteger(value, fieldPath);
                else if (name == "referenceTagHold")
                    tagEstimation.referenceTagHold = readEnum(value, fieldPath, std::map<std::string, ReferenceTagHold>{
                            {"FULL_POSE", ReferenceTagHold::FULL_POSE}, {"PLANAR_POSE", ReferenceTagHold::PLANAR_POSE}});
                else if (name == "priorPositionStandardDeviationMeters")
                    tagEstimation.priorPositionStandardDeviationMeters = readNumber(value, fieldPath);
                else if (name == "priorAngleStandardDeviationRadians")
                    tagEstimation.priorAngleStandardDeviationRadians = readNumber(value, fieldPath);
                else if (name == "referenceTagHoldStandardDeviation")
                    tagEstimation.referenceTagHoldStandardDeviation = readNumber(value, fieldPath);
                else
                    throwUnknownField(fieldPath);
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

        void applyOverrides(const nlohmann::json &overrides, LocalizerConfig &config) {
            requireObject(overrides, "The --priors file");
            const std::map<std::string, double *> numbers = {
                    {"odometryScalePriorStandardDeviation", &config.odometryScalePriorStandardDeviation},
                    {"poseKeyRateHertz", &config.poseKeyRateHertz},
                    {"smootherLagSeconds", &config.smootherLagSeconds},
                    {"covarianceIntervalSeconds", &config.covarianceIntervalSeconds},
                    {"estimationReportIntervalSeconds", &config.estimationReportIntervalSeconds},
                    {"estimationUpdateIntervalSeconds", &config.estimationUpdateIntervalSeconds},
                    {"huberThreshold", &config.huberThreshold},
                    {"frameGateProbability", &config.frameGateProbability},
                    {"maximumFrameWaitSeconds", &config.maximumFrameWaitSeconds},
                    {"planarHeightStandardDeviationMeters", &config.planarHeightStandardDeviationMeters},
                    {"planarTiltStandardDeviationRadians", &config.planarTiltStandardDeviationRadians},
                    {"degradedAfterSeconds", &config.degradedAfterSeconds},
                    {"lostAfterSeconds", &config.lostAfterSeconds}
            };
            for (const auto &[name, value] : overrides.items()) {
                const auto number = numbers.find(name);
                if (number != numbers.end())
                    *number->second = readNumber(value, name);
                else if (name == "relinearizeSkip")
                    config.relinearizeSkip = readInteger(value, name);
                else if (name == "tagEstimation")
                    applyTagEstimation(value, config.tagEstimation);
                else if (name == "cameras")
                    applyCameras(value, config);
                else
                    throwUnknownField(name);
            }
        }
    }

    bool applyConfigOverrides(const nlohmann::json &overrides, LocalizerConfig &config, std::string &errorMessage) {
        LocalizerConfig changed = config;
        try {
            applyOverrides(overrides, changed);
        } catch (const OverrideError &error) {
            errorMessage = error.what();
            return false;
        }
        config = changed;
        return true;
    }
}
