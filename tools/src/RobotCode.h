#pragma once

#include <nlohmann/json.hpp>

#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * Results that belong together as Java lines for robot code, such as a camera's mount with its time offset. The report prints them, and
     * the calibrator's page has a button that copies them.
     */
    struct RobotCode {
        /** What they are, such as "camera 0". */
        std::string name;
        std::string code;
        /** Why the values are not confirmed, or empty when they are. */
        std::string unconfirmedReason;
        /** What to know before pasting them, or empty. */
        std::string note;
    };

    inline std::vector<RobotCode> join(std::vector<RobotCode> first, const std::vector<RobotCode> &second) {
        first.insert(first.end(), second.begin(), second.end());
        return first;
    }

    inline nlohmann::json toJson(const std::vector<RobotCode> &robotCode) {
        nlohmann::json json = nlohmann::json::array();
        for (const RobotCode &lines : robotCode)
            json.push_back({{"name", lines.name}, {"code", lines.code}, {"confirmed", lines.unconfirmedReason.empty()},
                            {"unconfirmedReason", lines.unconfirmedReason}, {"note", lines.note}});
        return json;
    }
}
