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

    /**
     * One quantity's estimate from one run: its value as a vector, its covariance, and its prior, which the run's config centered on the
     * quantity's value there.
     */
    struct Estimate {
        gtsam::Vector value;
        gtsam::Matrix covariance;
        gtsam::Vector priorStandardDeviations;
        /**
         * Where the prior was centered: priorValue for a vector quantity, priorPose for a pose (whose value is then unused). Empty when
         * unknown, and the estimate is then taken as independent of the others.
         */
        gtsam::Vector priorValue;
        std::optional<gtsam::Pose3> priorPose;
    };

    /**
     * Combines estimates of one quantity from several runs (segments, or folds) by their information. Every run held the same prior, so
     * each estimate counts it once; the combination keeps it once (their average, when the runs centered it differently), and takes the
     * rest out: otherwise n runs that each learned nothing would combine to a standard deviation n times smaller than the prior's.
     */
    Estimate combineEstimates(const std::vector<Estimate> &estimates);

    /**
     * Combines estimates of one pose, as combineEstimates does: in the tangent space at the first pose, where each is taken as its local
     * coordinates, with its covariance from its own tangent space (the poses are close).
     *
     * @return the combined pose, with its estimate in the tangent space at the result
     */
    std::pair<gtsam::Pose3, Estimate> combinePoses(const std::vector<std::pair<gtsam::Pose3, Estimate>> &poses);

    /**
     * The estimates in information form, with each one's prior taken out: what the data alone said, along the directions where it said
     * at least as much as the prior. Used to check estimates against each other, which their shared prior would make look closer than
     * they are.
     */
    struct DataInformation {
        /** In the coordinates whitened by the average prior: a unit change along any axis is one prior standard deviation. */
        std::vector<gtsam::Matrix> information;
        std::vector<gtsam::Vector> informationVectors;
        bool hasPriors = false;
    };

    /**
     * @param estimates estimates in common coordinates (the tangent space at one pose, for poses), with their prior values there
     */
    DataInformation findDataInformation(const std::vector<Estimate> &estimates);

    /** One estimated quantity of a run, with its prior centered where the run's config had the quantity. */
    struct QuantityEstimate {
        QuantityKind kind = QuantityKind::TAG_POSE;
        int id = 0;
        /** The pose, for a tag or a mount. */
        gtsam::Pose3 pose;
        Estimate estimate;
    };

    /**
     * @param map       a run's map
     * @param runConfig the config the run started from, where its priors were centered
     * @return every tag, mount, time offset and intrinsics the map estimated, with its covariance and prior
     */
    std::vector<QuantityEstimate> collectQuantityEstimates(const MapState &map, const LocalizerConfig &runConfig);

    /** One stage of a staged calibration, and whether its result was kept. */
    struct StageDecision {
        std::string stage;
        /** The robust RMS of the reference tag's residuals before and after the stage, in pixels. */
        double rmsBeforePixels = NAN;
        double rmsAfterPixels = NAN;
        /** The camera's accepted frames of the reference tags after the stage. */
        int frameCount = 0;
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

    /**
     * @return whether two configs' fieldCenter (LocalizerConfig) are of one coordinate system. The variants of one season's field differ by
     * centimeters, so their centers do too; another origin moves the center by meters.
     */
    bool isSameFieldCenter(const gtsam::Pose2 &first, const gtsam::Pose2 &second);

    /**
     * @return a field center as text for a message, as "(8.27, 4.03) m, 180 deg"
     */
    std::string formatFieldCenter(const gtsam::Pose2 &fieldCenter);
}
