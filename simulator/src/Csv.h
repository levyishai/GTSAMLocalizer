#pragma once

#include <sstream>
#include <string>
#include <vector>

namespace frcgtsamlocalizer::simulator {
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
