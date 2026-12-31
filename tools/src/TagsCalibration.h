#pragma once

#include "Calibration.h"
#include "Validation.h"

#include <iosfwd>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    struct TagsOptions {
        TagGauge gauge = TagGauge::AVERAGE;
        /** The reference tag of the reference gauge, or nothing for the config's. */
        std::optional<int> referenceTagID;
        ReferenceTagHold referenceTagHold = ReferenceTagHold::PLANAR_POSE;
        /** The default priors, LEARN-FULL's: wide enough for a badly placed tag to move. */
        double priorPositionStandardDeviationMeters = 0.10;
        double priorAngleStandardDeviationRadians = 5 * 3.14159265358979323846 / 180;
        /** A tag is flagged as moved when it is farther than this from its layout pose, and than three of its standard deviations. */
        double flagDistanceMeters = 0.02;
        double flagAngleRadians = 2 * 3.14159265358979323846 / 180;
        /** Whether the map is checked on logs it was not fitted on (see TagsCalibrationResult::validation). */
        bool shouldValidate = true;
        /** Whether a tag the logs place worse than a layout does keeps its layout pose in the result (see keepUncertainTagsAtLayout). */
        bool shouldKeepUncertainTagsAtLayout = true;
    };

    struct TagCalibration {
        int tagID = 0;
        gtsam::Pose3 start;
        gtsam::Pose3 value;
        /** The covariance in the tag's own tangent space {roll, pitch, yaw, x, y, z}, when the tag was seen. */
        std::optional<gtsam::Matrix> covariance;
        bool isSeen = false;
        /**
         * Whether the solve held the tag's whole pose (a reference tag with its whole pose held, or the trusted tag of all): its value is
         * the held pose, not an estimate, and every other tag is placed relative to it.
         */
        bool isHeld = false;
        bool isTightened = false;
        /** Whether its value is the layout's pose, since the logs place it worse than a layout does. The deviations are the estimate's. */
        bool isKeptAtLayout = false;
        TagObservationStatistics statistics;
        double deviationMeters = 0;
        double deviationRadians = 0;
        /** Whether it is clearly away from its layout pose: a tag that moved, or a layout that is wrong for it. */
        bool isFlagged = false;
    };

    struct TagsCalibrationResult {
        std::map<int, TagCalibration> tags;
        TagEstimationConfig tagEstimation;
        /** The learned map, as the localizer loads it: the tags estimated, everything else as the config had it. */
        MapState map;
        double fieldLengthMeters = 0;
        double fieldWidthMeters = 0;
        std::vector<std::string> usedSegments;
        std::vector<std::string> excludedSegments;
        std::vector<std::string> warnings;
        nlohmann::json priors;
        /** The map checked on logs it was not fitted on: the segments, each held out in turn, or the halves of a single one. */
        std::optional<MapValidation> validation;
    };

    /**
     * Learns the field's tag map for a robot whose cameras are calibrated: every tag's full pose is estimated from the config's layout, with
     * the map pinned by the gauge, on each segment, and the segments' estimates are combined tag by tag. Combining them so loses how the
     * tags lie relative to each other, so every segment should cover the whole field: parts of the field seen in different segments are
     * joined by the layout, not by what the segments measured.
     */
    std::optional<TagsCalibrationResult> calibrateTags(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &startConfigs,
                                                       const TagsOptions &options, const CalibrationSettings &settings, std::ostream &log,
                                                       std::string &errorMessage);

    /**
     * Fills a tags result from the segments' estimates of the tags: each tag's combined pose, its deviation from the layout and whether
     * it is flagged, and the learned map, built on the base map (the cameras' and the odometry's values) with the tags estimated. The
     * result's tag settings and used segments must be set. With one segment, the map keeps that solve's joint covariance of the tags,
     * which holds how well each is known relative to the others; with several, it has each tag's own covariance only.
     *
     * @param layoutConfig the config with the layout, which gives each tag's start
     * @param estimates    each seen tag's estimates, one per segment
     * @param statistics   each tag's observations, over every segment
     * @param baseMap      the map of the last segment's solve, which has the cameras' and the odometry's values
     * @param heldTag      the tag the solve held whole, with the pose it held, if any: it is reported, and put in the map, at that pose
     */
    void fillTagsResult(const LocalizerConfig &layoutConfig, const std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> &estimates,
                        const std::map<int, TagObservationStatistics> &statistics, const MapState &baseMap, const TagsOptions &options,
                        const std::optional<std::pair<int, gtsam::Pose3>> &heldTag, TagsCalibrationResult &result);

    /**
     * Moves the tags by the planar transform (x, y and yaw) that fits the tightened and held ones to the layout best, each counting the
     * same, which is where the average gauge pins a map. Every seen or held tag moves, so their relative geometry is kept, and flags are
     * recomputed against the aligned deviations.
     */
    void alignToLayoutAverage(TagsCalibrationResult &tags, const TagsOptions &options);

    /**
     * Puts the tags the logs hardly saw back at their layout poses, in the result and in its map, which then has them as not estimated. A
     * tag seen in a few frames from far away can come out much farther off than a layout usually is, and layout.json, which robot code and
     * PhotonVision load, cannot say how uncertain a pose is. A tag counts as hardly seen when its angle, or its position beyond what every
     * tag shares through the whole map's place and direction, is known worse than a layout is usually right (createLearn()'s priors). A tag
     * that is clearly away from its layout pose keeps its estimate.
     */
    void keepUncertainTagsAtLayout(TagsCalibrationResult &tags);

    std::string formatTagsReport(const TagsCalibrationResult &result);

    /**
     * @return the result as tags.json, which --apply reads
     */
    nlohmann::json toJson(const TagsCalibrationResult &result);
}
