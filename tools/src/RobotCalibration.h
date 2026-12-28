/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "CamerasCalibration.h"
#include "OdometryCalibration.h"
#include "OdometryNoiseFit.h"

#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** How much one camera changed between two cameras passes. */
    struct CameraChange {
        int cameraID = 0;
        double mountTranslationMeters = 0;
        double mountRotationRadians = 0;
        double timeOffsetSeconds = 0;
        /** The largest change of a mount axis or of the time offset, in that quantity's standard deviations, or NaN without them. */
        double largestChangeStandardDeviations = NAN;
        bool isMeaningful = false;
    };

    /** One more cameras pass with the fitted odometry noise, against the pass before it. */
    struct NoiseCheck {
        std::vector<CameraChange> changes;
        bool isMeaningful = false;
    };

    struct RobotCalibrationResult {
        /** The odometry result, or nothing when no segment turned in place, with the reason. */
        std::optional<OdometryCalibrationResult> odometry;
        std::string odometryErrorMessage;
        /** The cameras: with --fit-noise, from the last pass, with the fitted odometry noise. */
        CamerasCalibrationResult cameras;
        /** --fit-noise: the odometry noise, fitted against the last pass's cameras before it, or nothing with the reason. */
        std::optional<NoiseFitResult> noiseFit;
        std::string noiseFitErrorMessage;
        /** --fit-noise: each further cameras pass with the fitted noise, and how much it changed the cameras. */
        std::vector<NoiseCheck> noiseChecks;
    };

    /**
     * The usual calibration of a robot at home: the odometry, then the cameras with the odometry scale applied, on the same segments. Without
     * turning in place, the cameras keep the segments' own odometry scale, which the report warns about.
     *
     * With the noise fit, the odometry noise is then fitted against the calibrated cameras, the trusted tag and the other tags as the cameras'
     * solve placed them, and the cameras are calibrated once more with the fitted noise. While that changes the cameras meaningfully (by
     * more than half a standard deviation, or without one, by 0.5 mm, 0.05 degrees or 0.5 ms), the noise is fitted again against the new
     * cameras, and so on, up to three cameras passes in all.
     */
    std::optional<RobotCalibrationResult> calibrateRobot(const std::vector<LogSegment> &segments, std::vector<LocalizerConfig> startConfigs,
                                                         const CamerasOptions &options, const CalibrationSettings &settings, bool shouldFitNoise,
                                                         std::ostream &log, std::string &errorMessage);

    std::string formatRobotReport(const RobotCalibrationResult &result);

    /**
     * @return the result as robot.json, which --apply reads: the cameras result with the odometry scale beside it, and with --fit-noise the
     * fitted odometry noise
     */
    nlohmann::json toJson(const RobotCalibrationResult &result);

    /**
     * @return the configs with a cameras result applied, and with its tags only: the trusted tag and the other tags where the cameras'
     * solve placed them (or, against held tags, the configs' own), for a solve that trusts every tag it has
     */
    std::vector<LocalizerConfig> applyCamerasAndTheirTags(const std::vector<LocalizerConfig> &configs, const CamerasCalibrationResult &cameras);
}
