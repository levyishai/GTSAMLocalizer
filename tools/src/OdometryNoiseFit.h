#pragma once

#include "Calibration.h"
#include "LogSegment.h"
#include "OdometryNoiseModel.h"
#include "RobotCode.h"

#include <nlohmann/json.hpp>

#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** One value of the noise formula, and what the fit made of it. */
    struct NoiseCoefficient {
        enum class Decision {
            /** The result has the fitted value. */
            FITTED,
            /** The logs have too little to fit it from: too few windows with a slip, a collision or a gyro jump. */
            KEPT_NOT_FITTED,
            /** A floor or a value per square root of a meter or radian, when the logs do not determine that noise as a whole (it is small against the
             * camera fixes' noise): the start value is kept. */
            KEPT_NOT_DETERMINED,
            /** A signal that did not clearly help, but whose start value the logs do not rule out either: the start value is kept. */
            KEPT_NOT_SHOWN,
            /** A signal that did not help, and whose start value the logs rule out (it is above the fit by more than two standard
             * deviations): dropped. */
            DROPPED
        };

        /** The OdometryStepConfig field's name. */
        std::string name;
        bool isSignal = false;
        double startValue = 0;
        /** The maximum-likelihood value, with every value the logs can fit free, and its standard deviation; NaN when not fitted. */
        double fittedValue = NAN;
        double standardDeviation = NAN;
        /** A fitted floor or value per square root of a meter or radian whose standard deviation is over half its value: it and the other value of its
         * noise are better known together than alone. */
        bool isUncertain = false;
        Decision decision = Decision::KEPT_NOT_FITTED;
        /** The result's value: the fitted one refitted with the kept and dropped values held, or the kept or dropped one, or the default. */
        double value = 0;
        /**
         * Whether the value is the library's default, since the fit's or the start's was below it. Only the translation's floor and value per
         * square root of a meter are raised (see fitOdometryNoise).
         */
        bool isRaisedToDefault = false;
        /** Signals only: twice the log-likelihood gained by the signal over dropping it, and its p-value. */
        double likelihoodRatio = NAN;
        double pValue = NAN;
    };

    /** Predicted against actual error, over a group of windows, in translation (per axis) or heading. */
    struct NoiseFitRow {
        std::string label;
        size_t windowCount = 0;
        /** The root mean square of the predicted standard deviations: of the odometry alone, and with the camera fixes' noise. */
        double predictedOdometryStandardDeviation = NAN;
        double predictedStandardDeviation = NAN;
        /** The root mean square of the actual errors. */
        double actualRms = NAN;
        /** The mean squared error in predicted standard deviations, per axis: 1 when the prediction is right, with the fitted values and
         * with the start values. */
        double normalizedSquaredError = NAN;
        double startNormalizedSquaredError = NAN;
    };

    struct NoiseFitResult {
        /** The start values: the --apply'd noise formula, or else the steps' own logged standard deviations. */
        OdometryNoiseModel startModel;
        bool isStartFromSteps = false;
        std::string startDescription;
        /** The recommended values: the fitted ones, with the translation's floor and value per meter raised to the defaults. */
        OdometryNoiseModel model;
        /** The fitted values as they are, which the report's comparisons and the check are of. */
        OdometryNoiseModel fittedModel;
        std::vector<NoiseCoefficient> coefficients;
        /** How much more the camera fixes scatter than their pixel noise predicts (fitted with the odometry noise), and its uncertainty. */
        double fixNoiseFactor = NAN;
        double fixNoiseFactorStandardDeviation = NAN;
        size_t fixCount = 0;
        double medianFixPositionStandardDeviationMeters = NAN;
        double medianFixHeadingStandardDeviationRadians = NAN;
        size_t windowCount = 0;
        /** How well the logs determine the odometry's translation and heading noise as a whole: the relative standard deviation of the
         * mean predicted variance over the windows. Above one half, that noise's values are kept. */
        double translationNoiseUncertainty = NAN;
        double headingNoiseUncertainty = NAN;
        /** Windows left out of the fit because no values explain them (a camera blunder, a bump the signals did not flag). */
        size_t outlierCount = 0;
        std::vector<NoiseFitRow> translationByLength;
        std::vector<NoiseFitRow> translationByPrediction;
        NoiseFitRow heading;
        /** The mean log-likelihood of each half's windows, by values fitted on the other half, with the fitted and with the start values. */
        size_t heldOutWindowCount = 0;
        double heldOutLogLikelihoodPerWindow = NAN;
        double startHeldOutLogLikelihoodPerWindow = NAN;
        std::vector<std::string> usedSegments;
        std::vector<std::string> excludedSegments;
        std::vector<std::string> warnings;
        bool isConfirmed = false;
        std::string confirmation;
    };

    /**
     * Fits the odometry noise formula (OdometryStepConfig's values) to how wrong the odometry really was. Every accepted frame of the
     * calibrated cameras gives a fix: the robot's pose from that frame's corners alone, by least squares with the robot on the floor, and its
     * covariance from the pixel noise. Pairs of fixes 0.5, 1 and 2 s apart (in turn, so no two windows share a step or a fix) give windows:
     * the odometry's motion between the fixes against theirs. The odometry's covariance over a window follows from the formula, step by
     * step, and the fixes' from their own, times a factor fitted with the formula's values, so the fixes' real noise needs no guess. The
     * values come from the maximum likelihood of the windows' errors; each quality signal is tested by the likelihood it adds, and the
     * result is checked on halves of the logs (10 s blocks, in turn) that it was not fitted on.
     * <p>
     * The likelihood takes the steps' errors as independent, so it measures only errors that are random from step to step. A slip pushes many
     * steps the same way, and part of it raises no signal, which the library's default values for a drive without a signal leave room for.
     * The recommended translation floor and value per square root of a meter are therefore never below the defaults.
     *
     * @param configs   the calibrated configs, one per segment: the cameras, the odometry scale and the tags, which must all be where they
     *                  really are (the fixes trust every tag they have)
     * @param settings  the settings, whose odometryNoise (when given) is the start the fit compares with and keeps values at
     * @param pathNoise the noise formula for the hindsight path the fixes are checked against, when it is not the start's, as in a later
     *                  pass that has a fitted one
     */
    std::optional<NoiseFitResult> fitOdometryNoise(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &configs,
                                                   const CalibrationSettings &settings, std::ostream &log, std::string &errorMessage,
                                                   const std::optional<OdometryNoiseModel> &pathNoise = std::nullopt);

    /**
     * @return the recommended values as Java lines for the library's OdometryStepConfig
     */
    std::vector<RobotCode> createRobotCode(const NoiseFitResult &result);

    std::string formatNoiseFitReport(const NoiseFitResult &result);

    /**
     * @return the fit's details, for a result file; the recommended values go beside it as "odometryNoise", which --apply reads
     */
    nlohmann::json toJson(const NoiseFitResult &result);

    /**
     * @return every value of the result, by OdometryStepConfig's field names: what goes into the robot code, and what --apply reads as
     * "odometryNoise". A value the fit kept is its start value: the robot code's own when the start came from the steps or from --apply.
     */
    nlohmann::json toNoiseValuesJson(const NoiseFitResult &result);
}
