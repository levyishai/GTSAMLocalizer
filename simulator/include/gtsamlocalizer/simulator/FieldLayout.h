/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"

#include <map>
#include <string>

namespace gtsamlocalizer::simulator {
    struct FieldLayout {
        std::map<int, TagConfig> tags;
        double lengthMeters = 0;
        double widthMeters = 0;

        /**
         * Loads a layout from the simulator's CSV format: comment lines start with '#', one comment holds the field's length and width,
         * and every other line is "id,x,y,z,qw,qx,qy,qz".
         */
        static FieldLayout load(const std::string &csvPath);
    };
}
