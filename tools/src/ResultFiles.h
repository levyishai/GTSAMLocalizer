#pragma once

#include "OdometryNoiseModel.h"

#include "gtsamlocalizer/LocalizerConfig.h"

#include <nlohmann/json.hpp>

#include <optional>
#include <string>

namespace gtsamlocalizer::tools {
    /**
     * Applies an earlier command's result (a cameras.json, an odometry.json, a robot.json or a tags.json) to a config, as --apply does:
     * every camera's mount, time offset and intrinsics under "cameras", the "odometryScale", every tag under "tags", and the noise formula
     * under "odometryNoise". A cameras result's "otherTags" are left out, since they are placed relative to a tag at home, not on a field.
     * Cameras and tags the config does not have are skipped.
     *
     * @param result        the result's JSON
     * @param config        the config to change
     * @param odometryNoise set to the result's noise formula, when it has one
     * @return false with the reason, leaving everything unchanged, if the JSON is not a result this tool wrote
     */
    bool applyResult(const nlohmann::json &result, LocalizerConfig &config, std::optional<OdometryNoiseModel> &odometryNoise,
                     std::string &errorMessage);
}
