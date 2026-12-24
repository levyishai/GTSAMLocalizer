#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerTypes.h"

#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * One localizer's run from a batch file: the config and map it was created with, and every batch it received, in order. A batch file
     * holds one segment for each localizer the robot code created, for example two when it restarted the localizer.
     */
    struct LogSegment {
        /** The file it came from, and the segment's number in it when the file holds more than one, as "match.batches#2". */
        std::string name;
        std::string libraryVersion;
        LocalizerConfig config;
        /** The saved map the localizer started from, as MapFile text, or empty for none. */
        std::string mapText;
        std::vector<CycleBatch> batches;
    };

    struct LoadedFile {
        std::vector<LogSegment> segments;
        /** Problems that did not stop the file from being read, such as a last entry cut off by a writer that stopped. */
        std::vector<std::string> warnings;
    };

    /**
     * Reads a batch file into its segments.
     *
     * @param path         the file
     * @param errorMessage set to the reason when the file cannot be read, or is not a batch file this tool reads
     * @return the file's segments, or nothing
     */
    std::optional<LoadedFile> loadBatchFile(const std::string &path, std::string &errorMessage);

    /**
     * Estimates a tag's distance from the camera by its size in the image: the focal length times the tag's size over its longest edge
     * in pixels. The longest edge is the one a turned tag shortens least.
     *
     * @param tag               the detected tag
     * @param focalLengthPixels the camera's focal length, in pixels
     * @param tagSizeMeters     the tag's size, the edge of its black square
     * @return the distance, in meters
     */
    double estimateTagDistanceMeters(const TagObservation &tag, double focalLengthPixels, double tagSizeMeters);

    /**
     * Leaves out every tag estimated (by estimateTagDistanceMeters) to be farther than the distance from its camera, and the frames left
     * without tags. Tags and cameras the config does not know are kept, for the localizer to count.
     *
     * @return how many tags were left out
     */
    int removeFarTags(LogSegment &segment, double maximumDistanceMeters);
}
