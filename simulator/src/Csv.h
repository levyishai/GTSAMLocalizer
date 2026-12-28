/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <sstream>
#include <string>
#include <vector>

namespace gtsamlocalizer::simulator {
    /**
     * @return the numbers in the text, split by the separator, skipping empty fields
     */
    inline std::vector<double> parseNumbers(const std::string &text, char separator) {
        std::vector<double> numbers;
        std::stringstream stream(text);
        std::string token;
        while (std::getline(stream, token, separator))
            if (!token.empty())
                numbers.push_back(std::stod(token));
        return numbers;
    }
}
