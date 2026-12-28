/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "OdometryNoiseModel.h"

#include "gtsamlocalizer/LocalizerConfig.h"

#include <nlohmann/json.hpp>

#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * Applies an earlier command's result (a cameras.json, an odometry.json, a robot.json or a tags.json) to a config, as --apply does:
     * every calibrated camera's mount, time offset and intrinsics under "cameras", the "odometryScale", every tag under "tags", and the
     * noise formula under "odometryNoise". A cameras result's "otherTags" are left out, since they are placed relative to a tag at home, not
     * on a field. What is skipped gets a note: a camera the result did not calibrate, a camera or tag the config does not have, a noise
     * value the result does not have (it keeps the earlier or the default one), and a file this tool did not write.
     *
     * @param result        the result's JSON
     * @param config        the config to change
     * @param odometryNoise set to the result's noise formula, when it has one
     * @param notes         gets what was skipped, to print
     * @return false with the reason, leaving everything unchanged, if the JSON is not a result this tool wrote, a camera or a tag has a
     * field a result does not have, or a value is impossible
     */
    bool applyResult(const nlohmann::json &result, LocalizerConfig &config, std::optional<OdometryNoiseModel> &odometryNoise,
                     std::vector<std::string> &notes, std::string &errorMessage);

    /**
     * @return the JSON as text, with any text that is not UTF-8 (a path in another code page) replaced rather than failing the write
     */
    std::string dumpJson(const nlohmann::json &json);
}
