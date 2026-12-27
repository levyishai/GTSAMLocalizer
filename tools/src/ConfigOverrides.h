#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"

#include <nlohmann/json.hpp>

#include <string>

namespace gtsamlocalizer::tools {
    /** What a --priors file may change. */
    enum class OverrideScope {
        /**
         * A calibration's priors and solver settings. How the solve is set up is the command's and its flags' (--gauge, --tag, --hold,
         * --lag), so the gauge, the reference tag, its hold and the smoother's window cannot be set here: a file would undo them silently.
         */
        CALIBRATION,
        /** The benchmark's settings to compare: those, and the gauge, the reference tag, its hold and the smoother's window. */
        BENCHMARK
    };

    /**
     * Changes a config's priors and solver settings from JSON with the Java config's field names, as a --priors file gives them:
     * <pre>
     * {
     *   "odometryScalePriorStandardDeviation": 0.02,
     *   "tagEstimation": {"priorPositionStandardDeviationMeters": 0.05},
     *   "cameras": {
     *     "all": {"mountPriorStandardDeviations": {"x": 0.03, "y": 0.03, "z": 0.03, "roll": 0.05, "pitch": 0.05, "yaw": 0.05}},
     *     "2": {"timeOffsetPriorStandardDeviationSeconds": 0.02}
     *   }
     * }
     * </pre>
     * Under "cameras", "all" applies to every camera before the cameras named by their ID. "odometrySteps" holds the step builder's
     * settings, by OdometryStepConfig's field names, for building the odometry steps again (see OdometryRebuild.h); it is checked here and
     * changes nothing in the config. What is estimated is the tool's mode's choice, so
     * the estimation modes cannot be set here, and neither can the layout or the cameras' values, which come from the batch file and from
     * earlier results. Every standard deviation, rate and threshold must be above zero (an interval or a wait may be zero, and a
     * probability is below one).
     *
     * @return false with the reason, leaving the config unchanged, if a field is unknown or not allowed in the scope, has the wrong type
     * or an impossible value, or names a camera the config does not have
     */
    bool applyConfigOverrides(const nlohmann::json &overrides, LocalizerConfig &config, std::string &errorMessage,
                              OverrideScope scope = OverrideScope::CALIBRATION);
}
