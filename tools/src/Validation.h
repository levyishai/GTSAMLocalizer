#pragma once

#include "Calibration.h"
#include "LogSegment.h"

#include "gtsamlocalizer/MapState.h"

#include <nlohmann/json.hpp>

#include <iosfwd>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * Whether independent estimates of one quantity agree within their uncertainties: the chi-square of each estimate's difference from
     * their combination, in its own covariance, against its degrees of freedom.
     */
    struct Consistency {
        /** How many estimates were compared; fewer than two cannot be checked. */
        size_t estimateCount = 0;
        double chiSquare = 0;
        int degreesOfFreedom = 0;
        /** The chance of a chi-square this large if the estimates agree, or NaN when not checked. */
        double pValue = NAN;
        bool isChecked = false;
        bool isConsistent = true;
    };

    /** Estimates disagree when a chi-square this large comes by chance less often than this. */
    constexpr double MINIMUM_CONSISTENCY_P_VALUE = 0.001;

    Consistency checkConsistency(const std::vector<Estimate> &estimates);

    /**
     * Checks poses in the tangent space at their combination, each with its covariance from its own tangent space (the poses are close).
     */
    Consistency checkConsistency(const std::vector<std::pair<gtsam::Pose3, Estimate>> &poses);

    /**
     * @return the chance that a chi-square variable with the degrees of freedom is above the value (Wilson and Hilferty's approximation)
     */
    double calculateChiSquareUpperTail(double value, int degreesOfFreedom);

    /**
     * The logs a result is checked on: its segments, each held out in turn, or with a single segment, its two halves.
     */
    struct ValidationFolds {
        std::vector<LogSegment> segments;
        /** For each fold, the index of the segment it came from, whose config it runs with. */
        std::vector<size_t> segmentIndices;
        bool isSplit = false;
    };

    /**
     * @param segments the calibration's segments
     * @param indices  the segments the calibration used
     */
    ValidationFolds createValidationFolds(const std::vector<LogSegment> &segments, const std::vector<size_t> &indices);

    /**
     * @return a segment's two halves in time, by its batches' cycle times; each starts its own solve
     */
    std::pair<LogSegment, LogSegment> splitInHalves(const LogSegment &segment);

    /**
     * @return "the N segments, each held out in turn" or "the two halves of one segment, each held out in turn"
     */
    std::string describeFolds(const ValidationFolds &folds);

    nlohmann::json toJson(const Consistency &consistency);

    /** One fold's own estimates of a map's quantities: its tags and cameras, each only where the fold tightened it. */
    struct FoldEstimates {
        bool isUsable = false;
        std::map<int, std::pair<gtsam::Pose3, Estimate>> tags;
        std::map<int, std::pair<gtsam::Pose3, Estimate>> mounts;
        std::map<int, Estimate> timeOffsets;
        std::map<int, Estimate> intrinsics;
    };

    /**
     * @return the tightened estimates of a run's map (a camera's time offset and intrinsics only with its tightened mount)
     */
    FoldEstimates collectFoldEstimates(const MapState &map);

    /** A map's values (tags, and cameras when estimated with them) checked on folds they were not fitted on. */
    struct MapValidation {
        std::string folds;
        /** Per tag and per camera, whether the folds that estimated it agree. */
        std::map<int, Consistency> tagConsistency;
        std::map<int, Consistency> mountConsistency;
        std::map<int, Consistency> timeOffsetConsistency;
        /** Every tag's residuals, over every fold, with the values the other folds give, and with the start values. */
        double heldOutRmsPixels = NAN;
        double startHeldOutRmsPixels = NAN;
        bool isConfirmed = false;
        std::string confirmation;
    };

    /**
     * Checks a map on folds it was not fitted on: the folds that estimated a tag or a camera must agree on it within their uncertainties,
     * and each fold, run with every value fixed at what the other folds give (combined by their uncertainties; the start value where no
     * other fold estimated it), must fit the tags at least as well as with the start values.
     *
     * @param folds          the folds
     * @param foldEstimates  each fold's own estimates
     * @param startConfigs   one per segment: the start values, with every quantity fixed or not (they are fixed for the runs)
     */
    MapValidation validateMap(const ValidationFolds &folds, const std::vector<FoldEstimates> &foldEstimates,
                              const std::vector<LocalizerConfig> &startConfigs, const CalibrationSettings &settings, std::ostream &log);

    nlohmann::json toJson(const MapValidation &validation);
}
