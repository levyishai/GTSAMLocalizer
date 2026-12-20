#pragma once

#include "frcgtsamlocalizer/MapState.h"

#include <optional>
#include <string>

namespace frcgtsamlocalizer {
    /**
     * Converts maps to and from text. The core never touches files: robot code reads and writes them, and logs the text it loaded as an
     * input, so a replay loads the same map.
     * <p>
     * The map format is plain lines of words and numbers, with a version, so it needs no parser library. Numbers are written in their
     * shortest exact form, independent of the locale, so they read back exactly; a rotation goes through its quaternion, so it reads back to
     * within rounding. Windows line ends are accepted. The exports are JSON, written only.
     */
    class MapFile {
    public:
        static constexpr int FORMAT_VERSION = 1;

        static std::string serialize(const MapState &map);

        /**
         * Reads a map. It never throws: a corrupt or hostile text, of any size, gives nothing and the reason.
         *
         * @param text         a map, as {@link serialize} writes it
         * @param errorMessage set to the reason when the text is not a valid map
         * @return the map, or nothing if the text is not a valid map of this version
         */
        static std::optional<MapState> parse(const std::string &text, std::string &errorMessage);

        /**
         * @return the map's tags in WPILib's AprilTagFieldLayout JSON format, which robot code and PhotonVision can load
         */
        static std::string exportLayoutJson(const MapState &map, double fieldLengthMeters, double fieldWidthMeters);

        /**
         * Writes every quantity in a form to review and paste into robot code: mounts as robot-to-camera transforms (x, y, z, roll, pitch,
         * yaw), intrinsics in PhotonVision's layout (the row-major camera matrix and 8 distortion coefficients), time offsets, the odometry
         * scale and the tags. Each has its start value, its estimate, its standard deviations and whether the data tightened it, or is marked
         * fixed. Nothing is applied automatically.
         *
         * @param map      the learned map
         * @param startMap the values the learning started from
         * @return the JSON, or an empty string if the map is not consistent
         */
        static std::string exportCalibrationJson(const MapState &map, const MapState &startMap);

    private:
        static std::optional<MapState> parseLines(const std::string &text, std::string &errorMessage);
    };
}
