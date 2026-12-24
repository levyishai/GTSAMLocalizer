#include "RobotCalibration.h"

#include <ostream>

namespace gtsamlocalizer::tools {
    std::optional<RobotCalibrationResult> calibrateRobot(const std::vector<LogSegment> &segments, std::vector<LocalizerConfig> startConfigs,
                                                         const CamerasOptions &options, const CalibrationSettings &settings, std::ostream &log,
                                                         std::string &errorMessage) {
        RobotCalibrationResult result;
        result.odometry = calibrateOdometry(segments, startConfigs, result.odometryErrorMessage);
        if (result.odometry.has_value()) {
            log << "Odometry scale " << result.odometry->odometryScale << ", applied to the cameras' calibration\n";
            for (LocalizerConfig &config : startConfigs)
                config.odometryScale = result.odometry->odometryScale;
        }
        std::optional<CamerasCalibrationResult> cameras = calibrateCameras(segments, startConfigs, options, settings, log, errorMessage);
        if (!cameras.has_value())
            return std::nullopt;
        result.cameras = std::move(cameras.value());
        return result;
    }

    std::string formatRobotReport(const RobotCalibrationResult &result) {
        const std::string odometryReport = result.odometry.has_value() ? formatOdometryReport(result.odometry.value())
                                                                       : "warning: the odometry scale was not calibrated, so the cameras used the "
                                                                         "batch files' own: " + result.odometryErrorMessage + "\n";
        return odometryReport + "\n" + formatCamerasReport(result.cameras);
    }

    nlohmann::json toJson(const RobotCalibrationResult &result) {
        nlohmann::json json = toJson(result.cameras);
        if (result.odometry.has_value()) {
            const nlohmann::json odometry = toJson(result.odometry.value());
            json["odometryScale"] = odometry.at("odometryScale");
            json["wheelRadiusFactor"] = odometry.at("wheelRadiusFactor");
            json["odometry"] = odometry;
        }
        return json;
    }
}
