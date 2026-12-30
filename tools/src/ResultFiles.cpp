#include "ResultFiles.h"

#include "Calibration.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace gtsamlocalizer::tools {
    namespace {
        struct ResultError : std::runtime_error {
            using std::runtime_error::runtime_error;
        };

        /** The fields a camera and a tag of a result have: a misspelled one is refused, not skipped as if it were not there. */
        const std::set<std::string> CAMERA_FIELDS = {"id", "isCalibrated", "notCalibratedReason", "robotToCamera", "timeOffsetSeconds", "intrinsics",
                                                     "residualRmsPixels", "coverage", "stages", "validation"};
        const std::set<std::string> TAG_FIELDS = {"id", "value", "start", "estimated", "held", "standardDeviations", "tightened",
                                                  "deviationFromLayoutMeters", "deviationFromLayoutRadians", "flagged", "observations"};

        void requireKnownFields(const nlohmann::json &json, const std::set<std::string> &fields, const std::string &path) {
            for (const auto &[name, value] : json.items())
                if (fields.count(name) == 0)
                    throw ResultError(path + " has a field " + name + " that no result has");
        }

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
            if (!pose->translation().allFinite() || !pose->rotation().matrix().allFinite())
                throw ResultError(path + " must be finite");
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
            if (!(cameraMatrix[0] > 0) || !(cameraMatrix[4] > 0))
                throw ResultError(path + ".cameraMatrix must have positive focal lengths");
            return CameraModel::createIntrinsics(cameraMatrix, distortionCoefficients);
        }

        void applyCameras(const nlohmann::json &cameras, LocalizerConfig &config, std::vector<std::string> &notes) {
            if (!cameras.is_array())
                throw ResultError("cameras must be a list");
            for (const nlohmann::json &camera : cameras) {
                if (!camera.is_object() || !camera.contains("id") || !camera.at("id").is_number_integer())
                    throw ResultError("Every camera needs its id");
                const int cameraID = camera.at("id").get<int>();
                const std::string path = "camera " + std::to_string(cameraID);
                requireKnownFields(camera, CAMERA_FIELDS, path);
                const auto configCamera = config.cameras.find(cameraID);
                if (configCamera == config.cameras.end()) {
                    notes.push_back(path + " is not in the batch file's config, so its values are skipped");
                    continue;
                }
                if (camera.contains("isCalibrated") && camera.at("isCalibrated") == false) {
                    notes.push_back(path + " was not calibrated" + (camera.contains("notCalibratedReason") && camera.at("notCalibratedReason").is_string()
                                                                    ? " (" + camera.at("notCalibratedReason").get<std::string>() + ")" : std::string()) +
                                    ", so its values are not applied");
                    continue;
                }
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

        /**
         * Tags are only applied to a config in their own field coordinates. A result of a version before fieldCenter does not say which
         * they are, which gets a note where they may be others.
         */
        void checkFieldCenter(const nlohmann::json &result, const LocalizerConfig &config, std::vector<std::string> &notes) {
            if (!result.contains("fieldCenter")) {
                if (config.fieldCenter.equals(gtsam::Pose2(), 0))
                    notes.push_back("it does not say which field coordinates its tags are in, and a 2026 result's are from a corner of the "
                                    "field, while the batch file's are from the field's center: check that they are the same");
                return;
            }
            const nlohmann::json &json = result.at("fieldCenter");
            if (!json.is_object() || !json.contains("x") || !json.contains("y") || !json.contains("yaw"))
                throw ResultError("fieldCenter must be {x, y, yaw}");
            const gtsam::Pose2 fieldCenter(readNumber(json.at("x"), "fieldCenter.x"), readNumber(json.at("y"), "fieldCenter.y"),
                                           readNumber(json.at("yaw"), "fieldCenter.yaw"));
            if (!isSameFieldCenter(fieldCenter, config.fieldCenter))
                throw ResultError("its tags are in other field coordinates than the batch file's: the field's center is at " +
                                  formatFieldCenter(fieldCenter) + " in the result, and at " + formatFieldCenter(config.fieldCenter) +
                                  " in the batch file");
        }

        void applyTags(const nlohmann::json &tags, LocalizerConfig &config, std::vector<std::string> &notes) {
            if (!tags.is_array())
                throw ResultError("tags must be a list");
            for (const nlohmann::json &tag : tags) {
                if (!tag.is_object() || !tag.contains("id") || !tag.at("id").is_number_integer())
                    throw ResultError("Every tag needs its id");
                const int tagID = tag.at("id").get<int>();
                const std::string path = "tag " + std::to_string(tagID);
                requireKnownFields(tag, TAG_FIELDS, path);
                const auto configTag = config.tags.find(tagID);
                if (configTag != config.tags.end())
                    configTag->second.fieldToTag = readPose(requireValue(tag, path), path);
                else
                    notes.push_back(path + " is not in the batch file's layout, so it is skipped");
            }
        }
    }

    bool applyResult(const nlohmann::json &result, LocalizerConfig &config, std::optional<OdometryNoiseModel> &odometryNoise,
                     std::vector<std::string> &notes, std::string &errorMessage) {
        if (!result.is_object() || !(result.contains("cameras") || result.contains("odometryScale") || result.contains("tags") ||
                                     result.contains("odometryNoise"))) {
            const bool isSwerveResult = result.is_object() && result.contains("modules") && result.contains("kinematicResidualMeters");
            errorMessage = isSwerveResult ? "It is the swerve command's result, which --apply does not take: its values go into the "
                                            "drivetrain's own constants, and the library has no setting for them"
                                          : "It is not a result of this tool: it has none of cameras, odometryScale, tags and odometryNoise";
            return false;
        }
        LocalizerConfig changedConfig = config;
        std::optional<OdometryNoiseModel> changedNoise = odometryNoise;
        std::vector<std::string> changedNotes;
        try {
            const nlohmann::json *createdBy = result.contains("createdBy") ? &result.at("createdBy") : nullptr;
            const bool isFromCalibrator = createdBy != nullptr && createdBy->is_object() && createdBy->contains("tool") &&
                                          createdBy->at("tool").is_string() && createdBy->at("tool").get<std::string>() == "gtsamcalibrator";
            if (!isFromCalibrator)
                changedNotes.push_back("it was not written by gtsamcalibrator (its createdBy says otherwise, or nothing), so check its values by hand");
            if (result.contains("cameras"))
                applyCameras(result.at("cameras"), changedConfig, changedNotes);
            if (result.contains("odometryScale")) {
                const nlohmann::json &scaleJson = result.at("odometryScale");
                const double odometryScale = readNumber(requireValue(scaleJson, "odometryScale"), "odometryScale.value");
                if (!(odometryScale > 0))
                    throw ResultError("odometryScale.value must be above zero");
                if (scaleJson.contains("confirmed") && !scaleJson.at("confirmed").get<bool>())
                    changedNotes.push_back("odometryScale is not confirmed, so the batch file's own stays");
                else
                    changedConfig.odometryScale = odometryScale;
            }
            if (result.contains("tags")) {
                checkFieldCenter(result, changedConfig, changedNotes);
                applyTags(result.at("tags"), changedConfig, changedNotes);
            }
            if (result.contains("odometryNoise")) {
                const OdometryNoiseModel before = changedNoise.value_or(OdometryNoiseModel());
                OdometryNoiseModel model = before;
                if (!model.readJson(result.at("odometryNoise"), errorMessage))
                    return false;
                const nlohmann::json beforeJson = before.toJson();
                for (const auto &[name, value] : beforeJson.items())
                    if (!result.at("odometryNoise").contains(name))
                        changedNotes.push_back("odometryNoise has no " + name + ", so it stays " + value.dump() +
                                               (changedNoise.has_value() ? " (from an earlier result)" : " (the library's default)"));
                changedNoise = model;
            }
        } catch (const ResultError &error) {
            errorMessage = error.what();
            return false;
        } catch (const nlohmann::json::exception &error) {
            errorMessage = std::string("A value of the result is not of the type a result has there, so the file was changed by hand or is "
                                       "not a result of this tool (") + error.what() + ")";
            return false;
        }
        config = changedConfig;
        odometryNoise = changedNoise;
        notes.insert(notes.end(), changedNotes.begin(), changedNotes.end());
        return true;
    }

    std::string dumpJson(const nlohmann::json &json) {
        return json.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    }
}
