#include "RobotCalibration.h"

#include "AllCalibration.h"

#include <cmath>
#include <cstdio>
#include <ostream>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        /** A cameras pass with the fitted noise is the last one unless it changes a camera by more than this many standard deviations... */
        constexpr double MEANINGFUL_CHANGE_STANDARD_DEVIATIONS = 0.5;
        /** ...or, for a value without one, by more than these. */
        constexpr double MEANINGFUL_MOUNT_TRANSLATION_METERS = 0.0005;
        constexpr double MEANINGFUL_MOUNT_ROTATION_RADIANS = 0.05 * PI / 180;
        constexpr double MEANINGFUL_TIME_OFFSET_SECONDS = 0.0005;
        constexpr int MAXIMUM_CAMERAS_PASSES = 3;

        NoiseCheck compareCameras(const CamerasCalibrationResult &before, const CamerasCalibrationResult &after) {
            NoiseCheck check;
            for (const auto &[cameraID, camera] : after.cameras) {
                const auto previous = before.cameras.find(cameraID);
                if (!camera.isCalibrated || previous == before.cameras.end() || !previous->second.isCalibrated)
                    continue;
                CameraChange change;
                change.cameraID = cameraID;
                const gtsam::Vector6 mountChange = gtsam::Pose3::Logmap(previous->second.mount.between(camera.mount));
                change.mountRotationRadians = mountChange.head<3>().norm();
                change.mountTranslationMeters = mountChange.tail<3>().norm();
                change.timeOffsetSeconds = camera.timeOffsetSeconds - previous->second.timeOffsetSeconds;
                double largest = 0;
                bool hasStandardDeviations = false;
                if (camera.mountCovariance.has_value()) {
                    hasStandardDeviations = true;
                    for (int axis = 0; axis < 6; axis++)
                        largest = std::max(largest, std::abs(mountChange(axis)) / std::sqrt((*camera.mountCovariance)(axis, axis)));
                } else {
                    change.isMeaningful = change.mountTranslationMeters > MEANINGFUL_MOUNT_TRANSLATION_METERS ||
                                          change.mountRotationRadians > MEANINGFUL_MOUNT_ROTATION_RADIANS;
                }
                if (camera.timeOffsetStandardDeviationSeconds.has_value()) {
                    hasStandardDeviations = true;
                    largest = std::max(largest, std::abs(change.timeOffsetSeconds) / camera.timeOffsetStandardDeviationSeconds.value());
                } else {
                    change.isMeaningful = change.isMeaningful || std::abs(change.timeOffsetSeconds) > MEANINGFUL_TIME_OFFSET_SECONDS;
                }
                if (hasStandardDeviations) {
                    change.largestChangeStandardDeviations = largest;
                    change.isMeaningful = change.isMeaningful || largest > MEANINGFUL_CHANGE_STANDARD_DEVIATIONS;
                }
                check.isMeaningful = check.isMeaningful || change.isMeaningful;
                check.changes.push_back(change);
            }
            return check;
        }

        std::string formatNoiseChecks(const RobotCalibrationResult &result) {
            std::ostringstream out;
            for (size_t pass = 0; pass < result.noiseChecks.size(); pass++) {
                const NoiseCheck &check = result.noiseChecks[pass];
                out << "The cameras again with the fitted odometry noise (pass " << pass + 2 << "): "
                    << (check.isMeaningful ? "they changed meaningfully" : "no meaningful change") << "\n";
                for (const CameraChange &change : check.changes) {
                    char line[256];
                    std::snprintf(line, sizeof(line), "  camera %d: mount %.2f mm, %.3f deg; time offset %+.2f ms", change.cameraID,
                                  change.mountTranslationMeters * 1000, change.mountRotationRadians * 180 / PI, change.timeOffsetSeconds * 1000);
                    out << line;
                    if (std::isfinite(change.largestChangeStandardDeviations)) {
                        std::snprintf(line, sizeof(line), " (at most %.2f of a standard deviation)", change.largestChangeStandardDeviations);
                        out << line;
                    }
                    out << "\n";
                }
            }
            if (!result.noiseFit->isConfirmed)
                out << "The odometry noise is not confirmed, so the cameras were not calibrated with it"
                    << (result.noiseChecks.empty() ? "" : ": they are the last confirmed pass's") << "\n";
            if (!result.noiseChecks.empty() && result.noiseChecks.back().isMeaningful)
                out << "warning: the cameras still changed in the last pass, so they depend on the odometry noise more than they should: the logs "
                       "may have too little of the trusted tag in view while turning.\n";
            return out.str();
        }

        nlohmann::json toJson(const NoiseCheck &check) {
            nlohmann::json changes = nlohmann::json::array();
            for (const CameraChange &change : check.changes)
                changes.push_back({{"cameraID", change.cameraID}, {"mountTranslationMeters", change.mountTranslationMeters},
                                   {"mountRotationRadians", change.mountRotationRadians}, {"timeOffsetSeconds", change.timeOffsetSeconds},
                                   {"largestChangeStandardDeviations", change.largestChangeStandardDeviations},
                                   {"meaningful", change.isMeaningful}});
            return {{"changes", changes}, {"meaningful", check.isMeaningful}};
        }
    }

    std::vector<LocalizerConfig> applyCamerasAndTheirTags(const std::vector<LocalizerConfig> &configs, const CamerasCalibrationResult &cameras) {
        std::vector<LocalizerConfig> result = applyCameras(configs, cameras);
        if (cameras.heldTagCount > 0)
            return result;
        for (LocalizerConfig &config : result) {
            std::map<int, TagConfig> tags;
            const auto addTag = [&](int tagID, const gtsam::Pose3 &pose) {
                const auto configTag = config.tags.find(tagID);
                TagConfig tag = configTag != config.tags.end() ? configTag->second : TagConfig();
                tag.fieldToTag = pose;
                tags[tagID] = tag;
            };
            addTag(cameras.trustedTagID, cameras.trustedTagPose);
            for (const auto &[tagID, pose] : cameras.otherTags)
                addTag(tagID, pose);
            config.tags = tags;
        }
        return result;
    }

    std::optional<RobotCalibrationResult> calibrateRobot(const std::vector<LogSegment> &segments, std::vector<LocalizerConfig> startConfigs,
                                                         const CamerasOptions &options, const CalibrationSettings &settings, bool shouldFitNoise,
                                                         std::ostream &log, std::string &errorMessage) {
        RobotCalibrationResult result;
        result.odometry = calibrateOdometry(segments, startConfigs, result.odometryErrorMessage);
        applyOdometryScale(result.odometry, startConfigs, log);
        std::optional<CamerasCalibrationResult> cameras = calibrateCameras(segments, startConfigs, options, settings, log, errorMessage);
        if (!cameras.has_value())
            return std::nullopt;
        result.cameras = std::move(cameras.value());
        if (!shouldFitNoise)
            return result;

        CalibrationSettings noiseSettings = settings;
        for (int pass = 1; pass < MAXIMUM_CAMERAS_PASSES; pass++) {
            // Every pass starts from the robot's own values, so its report, decisions and check compare against them, not against the
            // previous pass's fit; only the hindsight path uses the newest fitted noise.
            std::string noiseErrorMessage;
            std::optional<NoiseFitResult> noiseFit = fitOdometryNoise(segments, applyCamerasAndTheirTags(startConfigs, result.cameras),
                                                                      settings, log, noiseErrorMessage, noiseSettings.odometryNoise);
            if (!noiseFit.has_value()) {
                result.noiseFitErrorMessage = noiseErrorMessage;
                break;
            }
            result.noiseFit = std::move(noiseFit);
            if (!result.noiseFit->isConfirmed)
                break;
            // The logs' own noise, not the recommended values, which leave room for the slips of a match.
            noiseSettings.odometryNoise = result.noiseFit->fittedModel;
            log << "The cameras again, with the fitted odometry noise\n";
            std::string camerasErrorMessage;
            std::optional<CamerasCalibrationResult> nextCameras = calibrateCameras(segments, startConfigs, options, noiseSettings, log,
                                                                                   camerasErrorMessage);
            if (!nextCameras.has_value()) {
                result.noiseFitErrorMessage = "The cameras could not be calibrated again with the fitted noise: " + camerasErrorMessage;
                break;
            }
            result.noiseChecks.push_back(compareCameras(result.cameras, nextCameras.value()));
            result.cameras = std::move(nextCameras.value());
            if (!result.noiseChecks.back().isMeaningful)
                break;
        }
        return result;
    }

    std::string formatRobotReport(const RobotCalibrationResult &result) {
        const std::string odometryReport = result.odometry.has_value() ? formatOdometryReport(result.odometry.value())
                                                                       : "warning: the odometry scale was not calibrated, so the cameras used the "
                                                                         "batch files' own: " + result.odometryErrorMessage + "\n";
        const std::string unconfirmedScaleWarning = result.odometry.has_value() && !result.odometry->isConfirmed
                                                    ? "warning: the odometry scale is not confirmed, so the cameras used the batch files' own\n" : "";
        std::string report = odometryReport + unconfirmedScaleWarning + "\n" + formatCamerasReport(result.cameras);
        if (result.noiseFit.has_value())
            report += "\n" + formatNoiseFitReport(result.noiseFit.value()) + "\n" + formatNoiseChecks(result);
        if (!result.noiseFitErrorMessage.empty())
            report += "\nwarning: the odometry noise was not fitted: " + result.noiseFitErrorMessage + "\n";
        return report;
    }

    nlohmann::json toJson(const RobotCalibrationResult &result) {
        nlohmann::json json = toJson(result.cameras);
        std::vector<RobotCode> robotCode = createRobotCode(result.cameras);
        if (result.odometry.has_value())
            robotCode = join(createRobotCode(result.odometry.value()), robotCode);
        if (result.noiseFit.has_value())
            robotCode = join(robotCode, createRobotCode(result.noiseFit.value()));
        json["robotCode"] = toJson(robotCode);
        if (result.odometry.has_value()) {
            const nlohmann::json odometry = toJson(result.odometry.value());
            json["odometryScale"] = odometry.at("odometryScale");
            json["wheelRadiusFactor"] = odometry.at("wheelRadiusFactor");
            json["odometry"] = odometry;
        }
        if (result.noiseFit.has_value()) {
            json["odometryNoise"] = toNoiseValuesJson(result.noiseFit.value());
            nlohmann::json noiseFit = toJson(result.noiseFit.value());
            nlohmann::json checks = nlohmann::json::array();
            for (const NoiseCheck &check : result.noiseChecks)
                checks.push_back(toJson(check));
            noiseFit["camerasChecks"] = checks;
            json["noiseFit"] = noiseFit;
        }
        return json;
    }
}
