#pragma once

#include "LogSegment.h"
#include "OdometryNoiseModel.h"

#include "gtsamlocalizer/LocalizerTypes.h"
#include "gtsamlocalizer/MapState.h"

#include <array>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** How a segment's batches are run through the localizer for a calibration. */
    struct RunOptions {
        /**
         * Whether the robot code's resets are replaced by one start reset at the first trustworthy pose candidate. A reset in robot code is
         * a guess (where autonomous starts, say) with a tight uncertainty, which would hold the solve to the guess; the start reset is loose,
         * so the tags decide. The odometry stays continuous across the robot code's resets, so nothing else is lost.
         */
        bool shouldReplaceResets = true;
        /** The start reset's standard deviations: loose in x, y and heading, and tight off the floor, where the floor holds the robot. */
        PoseStandardDeviations startResetStandardDeviations{0.3, 0.3, 0.01, 0.01, 0.01, 0.15};
        /** A single-tag candidate starts the solve only below this ambiguity. */
        double maximumStartCandidateAmbiguity = 0.15;
        /**
         * Whether the run also records the smoothed path and every frame's residuals: an evaluation run, with every quantity fixed. A pose
         * is read once the smoother has had this long to correct it, so it is the hindsight estimate, not the live one.
         */
        bool shouldEvaluate = false;
        double evaluationDelaySeconds = 2.0;
        double pathSamplePeriodSeconds = 0.02;
        /** When given, every odometry step that carries quality signals gets its standard deviations from this noise formula. */
        std::optional<OdometryNoiseModel> odometryNoise;
        /**
         * Whether the estimated quantities come from a batch solve of the whole window at the end (the localizer's refineMap), which
         * converges fully, instead of the smoother's running estimate.
         */
        bool shouldRefine = true;
        /** Evaluation runs: tags, not in the config, whose sightings are kept with the hindsight pose of the robot, to place them. */
        std::set<int> sightingTagIDs;
        /** Evaluation runs: whether every frame is kept with the hindsight pose of the robot at its real capture time. */
        bool shouldRecordFrames = false;
    };

    struct PathSample {
        double timeSeconds = 0;
        gtsam::Pose3 fieldToRobot;
    };

    /** One detected tag in an evaluation run, against the hindsight pose of the robot at its capture time. */
    struct TagResidual {
        int cameraID = 0;
        int tagID = 0;
        double captureTimeSeconds = 0;
        /** The camera's distance from the tag, and the angle between the tag's face normal and the direction to the camera. */
        double distanceMeters = 0;
        double viewAngleRadians = 0;
        /** Predicted minus detected, for x and y of each corner, in pixels. */
        std::array<double, 8> errorsPixels{};
        /** Whether the localizer accepted the frame the tag was in. */
        bool wasFrameAccepted = false;
    };

    /** A tag the config does not have, seen in a frame, with the hindsight pose of the robot when the frame was captured. */
    struct TagSighting {
        int cameraID = 0;
        double captureTimeSeconds = 0;
        gtsam::Pose3 fieldToRobot;
        gtsam::Pose3 robotToCamera;
        TagObservation tag;
    };

    /** A frame of an evaluation run, with the hindsight pose of the robot at its real capture time. */
    struct FrameSample {
        TagFrame frame;
        /** The real capture time: the reported one plus the camera's time offset. */
        double captureTimeSeconds = 0;
        gtsam::Pose3 fieldToRobot;
        bool wasAccepted = false;
    };

    struct RunResult {
        std::string segmentName;
        bool isFaulted = false;
        std::string faultMessage;
        /** Whether a pose was ever found: the start reset or a reinitialization happened. */
        bool hasStarted = false;
        double startTimeSeconds = 0;
        /** The quantities at the end, with the joint covariance of the estimated ones. */
        MapState map;
        /** Whether the map comes from the batch solve at the end. */
        bool isRefined = false;
        EstimationReport report;
        std::map<FrameDecision, int> frameDecisionCounts;
        std::map<int, std::map<FrameDecision, int>> frameDecisionCountsByCamera;
        int reinitCount = 0;
        size_t cycleCount = 0;
        double solveSeconds = 0;
        std::vector<std::string> configWarnings;
        /** Evaluation runs only: the hindsight path, at the sample period, and the residuals of every detected tag the layout has. */
        std::vector<PathSample> path;
        std::vector<TagResidual> residuals;
        std::vector<TagSighting> sightings;
        /** Evaluation runs that record frames only. */
        std::vector<FrameSample> frames;
    };

    /**
     * @return the values the robot ran with: the segment's config with the values of the map it loaded, if any
     */
    LocalizerConfig getStartConfig(const LogSegment &segment);

    /**
     * Runs a segment's batches through a localizer with the given config (its own config is ignored).
     */
    RunResult runSegment(const LogSegment &segment, const LocalizerConfig &config, const RunOptions &options);

    /**
     * @return the 4 corners of a tag in its own frame, in PhotonVision's order, as the localizer uses them
     */
    std::array<Eigen::Vector3d, 4> getTagCornersInTagFrame(double sizeMeters);

    /**
     * @return the robust RMS of the residuals in pixels: each pixel error is capped at the cap, so a few outliers cannot hide an improvement
     * elsewhere, or NaN without residuals
     */
    double calculateCappedRmsPixels(const std::vector<TagResidual> &residuals, double capPixels = 20);
}
