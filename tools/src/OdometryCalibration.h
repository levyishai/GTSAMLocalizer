/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "LogSegment.h"

#include <nlohmann/json.hpp>

#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** One stretch of turning in place, and what the gyro and the wheels say it turned. */
    struct SpinStretch {
        std::string segmentName;
        double startTimeSeconds = 0;
        double endTimeSeconds = 0;
        double gyroYawRadians = 0;
        double wheelYawRadians = 0;
    };

    struct OdometryCalibrationResult {
        /** The scale the localizer's odometryScale should be: the gyro's turning over the wheels', which is how much farther the robot
         * really moves than its wheels report. The wheel radius in the drivetrain's constants is multiplied by the same factor. */
        double odometryScale = 1;
        double standardDeviation = 0;
        /** The scale the batch files' configs had. */
        double startOdometryScale = 1;
        /** The scale from the left and from the right turns alone: a clear difference points at something other than the wheel radius. */
        std::optional<double> leftScale;
        std::optional<double> rightScale;
        double leftTurns = 0;
        double rightTurns = 0;
        std::vector<SpinStretch> stretches;
        std::vector<std::string> usedSegments;
        std::vector<std::string> excludedSegments;
        std::vector<std::string> warnings;
        bool isConfirmed = false;
        std::string confirmation;
    };

    /**
     * Calibrates the wheel scale from turning in place: in each stretch of turning in place (fast enough, nearly without moving, with no
     * collision or gyro jump), the gyro's yaw change over the wheels' gives the scale, since the wheels roll along known circles. The
     * stretches are combined by how far each turned, and their spread gives the uncertainty.
     *
     * @return the result, or nothing with the reason when no segment has turning in place with the quality signals
     */
    std::optional<OdometryCalibrationResult> calibrateOdometry(const std::vector<LogSegment> &segments,
                                                               const std::vector<LocalizerConfig> &startConfigs, std::string &errorMessage);

    /**
     * Gives the configs the calibrated odometry scale, for the calibrations after this one. A scale that is not confirmed is left out.
     */
    void applyOdometryScale(const std::optional<OdometryCalibrationResult> &odometry, std::vector<LocalizerConfig> &configs, std::ostream &log);

    /**
     * @return the segment's stretches of turning in place, as the odometry calibration takes them
     */
    std::vector<SpinStretch> findSpinStretches(const LogSegment &segment);

    std::string formatOdometryReport(const OdometryCalibrationResult &result);

    /**
     * @return the result as odometry.json, which --apply reads
     */
    nlohmann::json toJson(const OdometryCalibrationResult &result);
}
