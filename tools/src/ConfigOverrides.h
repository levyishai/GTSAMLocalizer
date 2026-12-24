#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"

#include <nlohmann/json.hpp>

#include <string>

namespace gtsamlocalizer::tools {
    /**
     * Changes a config's priors and solver settings from JSON with the Java config's field names, as a --priors file gives them:
     * <pre>
     * {
     *   "odometryScalePriorStandardDeviation": 0.02,
     *   "smootherLagSeconds": 10,
     *   "tagEstimation": {"priorPositionStandardDeviationMeters": 0.05, "gauge": "REFERENCE_TAG", "referenceTagID": 8},
     *   "cameras": {
     *     "all": {"mountPriorStandardDeviations": {"x": 0.03, "y": 0.03, "z": 0.03, "roll": 0.05, "pitch": 0.05, "yaw": 0.05}},
     *     "2": {"timeOffsetPriorStandardDeviationSeconds": 0.02}
     *   }
     * }
     * </pre>
     * Under "cameras", "all" applies to every camera before the cameras named by their ID. What is estimated is the tool's mode's choice, so
     * the estimation modes cannot be set here, and neither can the layout or the cameras' values, which come from the batch file and from
     * earlier results.
     *
     * @return false with the reason, leaving the config unchanged, if a field is unknown, has the wrong type or names a camera the config
     * does not have
     */
    bool applyConfigOverrides(const nlohmann::json &overrides, LocalizerConfig &config, std::string &errorMessage);
}
