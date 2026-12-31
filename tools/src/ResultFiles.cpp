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
        const std::set<std::string> TAG_FIELDS = {"id", "value", "start", "estimated", "held", "keptAtLayout", "standardDeviations", "tightened",
                                                  "deviationFromLayoutMeters", "deviationFromLayoutRadians", "flagged", "observations"};

        /** Values this close are the same one, written and read again. */
        constexpr double SAME_VALUE_TOLERANCE = 1e-6;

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

        /**
         * A result also holds the values its solve took as given. The batch file's may be newer, such as a lens calibrated again since, so
         * only what the solve estimated is applied.
         *
         * @return whether the value was estimated, or does not say; if not, a note is added when it differs from the config's
         */
        bool isEstimated(const nlohmann::json &quantity, bool isSameAsConfig, const std::string &name, std::vector<std::string> &notes) {
            if (!quantity.contains("estimated") || quantity.at("estimated").get<bool>())
                return true;
            if (!isSameAsConfig)
                notes.push_back(name + " was not estimated in that result, so the batch file's own stays");
            return false;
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
                if (camera.contains("timeOffsetSeconds")) {
                    const nlohmann::json &timeOffset = camera.at("timeOffsetSeconds");
                    const double seconds = readNumber(requireValue(timeOffset, path + ".timeOffsetSeconds"), path + ".timeOffsetSeconds.value");
                    if (isEstimated(timeOffset, std::abs(seconds - configCamera->second.timeOffsetSeconds) < SAME_VALUE_TOLERANCE, path + "'s time offset",
                                    notes))
                        configCamera->second.timeOffsetSeconds = seconds;
                }
                if (camera.contains("intrinsics")) {
                    const nlohmann::json &intrinsicsJson = camera.at("intrinsics");
                    const auto intrinsics = readIntrinsics(requireValue(intrinsicsJson, path + ".intrinsics"), path + ".intrinsics.value");
                    if (isEstimated(intrinsicsJson, (intrinsics - configCamera->second.intrinsics).cwiseAbs().maxCoeff() < SAME_VALUE_TOLERANCE,
                                    path + "'s lens calibration", notes))
                        configCamera->second.intrinsics = intrinsics;
                }
            }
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
            if (result.contains("tags"))
                applyTags(result.at("tags"), changedConfig, changedNotes);
            const bool isNoiseUnconfirmed = result.contains("noiseFit") && result.at("noiseFit").is_object() &&
                                            result.at("noiseFit").contains("confirmed") && !result.at("noiseFit").at("confirmed").get<bool>();
            if (result.contains("odometryNoise") && isNoiseUnconfirmed) {
                changedNotes.push_back("odometryNoise is not confirmed, so the steps keep the noise they were logged with");
            } else if (result.contains("odometryNoise")) {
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
