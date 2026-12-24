#pragma once

#include "CamerasCalibration.h"
#include "OdometryCalibration.h"

#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    struct RobotCalibrationResult {
        /** The odometry result, or nothing when no segment turned in place, with the reason. */
        std::optional<OdometryCalibrationResult> odometry;
        std::string odometryErrorMessage;
        CamerasCalibrationResult cameras;
    };

    /**
     * The usual calibration of a robot at home: the odometry, then the cameras with the odometry scale applied, on the same segments. Without
     * turning in place, the cameras keep the segments' own odometry scale, which the report warns about.
     */
    std::optional<RobotCalibrationResult> calibrateRobot(const std::vector<LogSegment> &segments, std::vector<LocalizerConfig> startConfigs,
                                                         const CamerasOptions &options, const CalibrationSettings &settings, std::ostream &log,
                                                         std::string &errorMessage);

    std::string formatRobotReport(const RobotCalibrationResult &result);

    /**
     * @return the result as robot.json, which --apply reads: the cameras result with the odometry scale beside it
     */
    nlohmann::json toJson(const RobotCalibrationResult &result);
}
