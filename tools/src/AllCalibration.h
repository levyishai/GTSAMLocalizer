/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "CamerasCalibration.h"
#include "OdometryCalibration.h"
#include "TagsCalibration.h"

#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    struct AllCalibrationResult {
        std::optional<OdometryCalibrationResult> odometry;
        std::string odometryErrorMessage;
        /** The cameras against the trusted tag, the first stage. */
        CamerasCalibrationResult cameras;
        /** The tags with those cameras, the second stage. */
        TagsCalibrationResult tags;
        /** The cameras and the tags solved together, from the stages' results: the result. */
        CamerasCalibrationResult refinedCameras;
        TagsCalibrationResult refinedTags;
        /** The result checked on logs it was not fitted on: the segments, each held out in turn, or the halves of a single one, each
         * solved jointly alone. */
        std::optional<MapValidation> validation;
    };

    /**
     * Calibrates everything in order, each stage from the previous results: the odometry (from turning in place, when the logs have it),
     * the cameras against the trusted tag alone, the tags with those cameras, then one joint solve of the cameras (with their time
     * offsets, which many tags in view at once make well estimated) and the tags together, around the stages' results. The joint solve
     * holds the trusted tag's whole pose, which keeps the vertical reference (a camera's pitch would otherwise trade off against the tags'
     * heights); on the average gauge, the map is then moved, in x, y and yaw, to where that gauge pins it.
     */
    std::optional<AllCalibrationResult> calibrateAll(const std::vector<LogSegment> &segments, std::vector<LocalizerConfig> startConfigs,
                                                     const CamerasOptions &camerasOptions, const TagsOptions &tagsOptions,
                                                     const CalibrationSettings &settings, std::ostream &log, std::string &errorMessage);

    /**
     * Calibrates everything at once from the batch files' values: the mounts, the time offsets, the intrinsics when asked, and the tags,
     * each with its wide default prior, in one solve per segment. The quantities trade off, so the staged calibrateAll is better.
     */
    std::optional<AllCalibrationResult> calibrateAllFromScratch(const std::vector<LogSegment> &segments,
                                                                std::vector<LocalizerConfig> startConfigs, const CamerasOptions &camerasOptions,
                                                                const TagsOptions &tagsOptions, const CalibrationSettings &settings,
                                                                std::ostream &log, std::string &errorMessage);

    std::string formatAllReport(const AllCalibrationResult &result);

    /**
     * @return the result as all.json, which --apply reads: the odometry scale, the refined cameras and the refined tags
     */
    nlohmann::json toJson(const AllCalibrationResult &result);

    /**
     * @return the configs with a cameras result's mounts, time offsets and intrinsics
     */
    std::vector<LocalizerConfig> applyCameras(std::vector<LocalizerConfig> configs, const CamerasCalibrationResult &cameras);
}
