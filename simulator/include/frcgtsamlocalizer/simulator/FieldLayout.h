#pragma once

#include "frcgtsamlocalizer/LocalizerConfig.h"

#include <map>
#include <string>

namespace frcgtsamlocalizer::simulator {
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
