#pragma once

#include "LogSegment.h"
#include "SegmentRun.h"

#include "gtsamlocalizer/MapState.h"

#include <nlohmann/json.hpp>

#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace gtsamlocalizer::tools {
    /** What every calibration command shares: how its runs are made and the priors the user changed. */
    struct CalibrationSettings {
        /**
         * The smoother's window in the solves, or nothing for the whole segment: the localizer then keeps every pose, and the batch solve
         * at the end is the full hindsight solve.
         */
        std::optional<double> lagSeconds;
        /** How many times each estimation runs, each from the previous run's values; more than one helps when the start is far off. */
        int passCount = 1;
        /** The --priors file's JSON, applied after the command's own default priors. */
        std::optional<nlohmann::json> priorOverrides;
        std::optional<OdometryNoiseModel> odometryNoise;
    };

    /** One quantity's estimate: its value as a vector, its covariance, and its prior's standard deviations. */
    struct Estimate {
        gtsam::Vector value;
        gtsam::Matrix covariance;
        gtsam::Vector priorStandardDeviations;
    };

    /**
     * Combines independent estimates of one quantity, from several segments, by their inverse covariances.
     */
    Estimate combineEstimates(const std::vector<Estimate> &estimates);

    /**
     * Combines independent estimates of one pose: in the tangent space at the first pose, where each is taken as its local coordinates,
     * with its covariance from its own tangent space (the poses are close).
     *
     * @return the combined pose, with its estimate in the tangent space at the result
     */
    std::pair<gtsam::Pose3, Estimate> combinePoses(const std::vector<std::pair<gtsam::Pose3, Estimate>> &poses);

    /** One stage of a staged calibration, and whether its result was kept. */
    struct StageDecision {
        std::string stage;
        /** The robust RMS of the reference tag's residuals before and after the stage, in pixels. */
        double rmsBeforePixels = NAN;
        double rmsAfterPixels = NAN;
        bool isTightened = false;
        bool isKept = false;
    };

    /**
     * @return the smoother's window for a segment: the settings' lag, or the segment's whole odometry time span plus a margin
     */
    double getLagSeconds(const CalibrationSettings &settings, const LogSegment &segment);

    /**
     * @return the covariance of one estimated quantity in a map, in its own tangent space, or nothing if the map did not estimate it
     */
    std::optional<gtsam::Matrix> findCovariance(const MapState &map, QuantityKind kind, int id);

    /**
     * @return the standard deviations of one estimated quantity's prior, in the order of its covariance, or nothing if the map did not
     * estimate it
     */
    std::optional<gtsam::Vector> findPriorStandardDeviations(const MapState &map, QuantityKind kind, int id);

    /**
     * @return whether some standard deviation of the covariance is below half the prior's, the localizer's own test for tightened
     */
    bool isTightened(const gtsam::Matrix &covariance, const gtsam::Vector &priorStandardDeviations);

    /**
     * @return the standard deviations of a pose prior in GTSAM's tangent order {roll, pitch, yaw, x, y, z}
     */
    gtsam::Vector toTangentStandardDeviations(const PoseStandardDeviations &standardDeviations);

    /**
     * @return a pose as JSON: {x, y, z, roll, pitch, yaw}, in meters and radians
     */
    nlohmann::json toJson(const gtsam::Pose3 &pose);

    std::optional<gtsam::Pose3> readPoseJson(const nlohmann::json &json);
}
