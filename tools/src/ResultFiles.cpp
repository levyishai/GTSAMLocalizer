#include "ResultFiles.h"

#include "Calibration.h"

#include <stdexcept>

namespace gtsamlocalizer::tools {
    namespace {
        struct ResultError : std::runtime_error {
            using std::runtime_error::runtime_error;
        };

        const nlohmann::json &requireValue(const nlohmann::json &quantity, const std::string &path) {
            if (!quantity.is_object() || !quantity.contains("value"))
                throw ResultError(path + " has no value");
            return quantity.at("value");
        }

        double readNumber(const nlohmann::json &json, const std::string &path) {
            if (!json.is_number())
                throw ResultError(path + " must be a number");
            return json.get<double>();
        }

        gtsam::Pose3 readPose(const nlohmann::json &json, const std::string &path) {
            const std::optional<gtsam::Pose3> pose = readPoseJson(json);
            if (!pose.has_value())
                throw ResultError(path + " must be a pose {x, y, z, roll, pitch, yaw}");
            return pose.value();
        }

        CameraModel::Intrinsics readIntrinsics(const nlohmann::json &json, const std::string &path) {
            if (!json.is_object() || !json.contains("cameraMatrix") || !json.contains("distortionCoefficients") ||
                !json.at("cameraMatrix").is_array() || json.at("cameraMatrix").size() != 9 || !json.at("distortionCoefficients").is_array() ||
                json.at("distortionCoefficients").size() != 8)
                throw ResultError(path + " must hold a cameraMatrix of 9 numbers and 8 distortionCoefficients");
            double cameraMatrix[9], distortionCoefficients[8];
            for (int i = 0; i < 9; i++)
                cameraMatrix[i] = readNumber(json.at("cameraMatrix")[i], path + ".cameraMatrix");
            for (int i = 0; i < 8; i++)
                distortionCoefficients[i] = readNumber(json.at("distortionCoefficients")[i], path + ".distortionCoefficients");
            return CameraModel::createIntrinsics(cameraMatrix, distortionCoefficients);
        }

        void applyCameras(const nlohmann::json &cameras, LocalizerConfig &config) {
            if (!cameras.is_array())
                throw ResultError("cameras must be a list");
            for (const nlohmann::json &camera : cameras) {
                if (!camera.is_object() || !camera.contains("id") || !camera.at("id").is_number_integer())
                    throw ResultError("Every camera needs its id");
                const int cameraID = camera.at("id").get<int>();
                const std::string path = "camera " + std::to_string(cameraID);
                const auto configCamera = config.cameras.find(cameraID);
                if (configCamera == config.cameras.end())
                    continue;
                if (camera.contains("robotToCamera"))
                    configCamera->second.robotToCamera = readPose(requireValue(camera.at("robotToCamera"), path + ".robotToCamera"),
                                                                  path + ".robotToCamera.value");
                if (camera.contains("timeOffsetSeconds"))
                    configCamera->second.timeOffsetSeconds = readNumber(requireValue(camera.at("timeOffsetSeconds"), path + ".timeOffsetSeconds"),
                                                                        path + ".timeOffsetSeconds.value");
                if (camera.contains("intrinsics"))
                    configCamera->second.intrinsics = readIntrinsics(requireValue(camera.at("intrinsics"), path + ".intrinsics"),
                                                                     path + ".intrinsics.value");
            }
        }

        void applyTags(const nlohmann::json &tags, LocalizerConfig &config) {
            if (!tags.is_array())
                throw ResultError("tags must be a list");
            for (const nlohmann::json &tag : tags) {
                if (!tag.is_object() || !tag.contains("id") || !tag.at("id").is_number_integer())
                    throw ResultError("Every tag needs its id");
                const int tagID = tag.at("id").get<int>();
                const auto configTag = config.tags.find(tagID);
                if (configTag != config.tags.end())
                    configTag->second.fieldToTag = readPose(requireValue(tag, "tag " + std::to_string(tagID)), "tag " + std::to_string(tagID));
            }
        }
    }

    bool applyResult(const nlohmann::json &result, LocalizerConfig &config, std::optional<OdometryNoiseModel> &odometryNoise,
                     std::string &errorMessage) {
        if (!result.is_object() || !(result.contains("cameras") || result.contains("odometryScale") || result.contains("tags") ||
                                     result.contains("odometryNoise"))) {
            errorMessage = "It is not a result of this tool: it has none of cameras, odometryScale, tags and odometryNoise";
            return false;
        }
        LocalizerConfig changedConfig = config;
        std::optional<OdometryNoiseModel> changedNoise = odometryNoise;
        try {
            if (result.contains("cameras"))
                applyCameras(result.at("cameras"), changedConfig);
            if (result.contains("odometryScale"))
                changedConfig.odometryScale = readNumber(requireValue(result.at("odometryScale"), "odometryScale"), "odometryScale.value");
            if (result.contains("tags"))
                applyTags(result.at("tags"), changedConfig);
            if (result.contains("odometryNoise")) {
                OdometryNoiseModel model = changedNoise.value_or(OdometryNoiseModel());
                if (!model.readJson(result.at("odometryNoise"), errorMessage))
                    return false;
                changedNoise = model;
            }
        } catch (const ResultError &error) {
            errorMessage = error.what();
            return false;
        }
        config = changedConfig;
        odometryNoise = changedNoise;
        return true;
    }
}
