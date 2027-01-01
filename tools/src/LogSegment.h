#pragma once

#include "gtsamlocalizer/CameraModel.h"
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
     * Estimates a tag's distance from the camera by its size as the camera sees it: the angle between the rays to two neighboring corners,
     * for the edge that spans the widest angle (the one a turned tag shortens least), is the tag's size over its distance. Angles, unlike
     * pixels, do not grow toward the edge of the image: a wide camera's pixels would show a tag there at about 0.7 of its distance. The lens
     * distortion is not undone, which is plenty for leaving far tags out.
     *
     * @param tag           the detected tag
     * @param intrinsics    the camera's intrinsics: the focal lengths and the principal point
     * @param tagSizeMeters the tag's size, the edge of its black square
     * @return the distance, in meters
     */
    double estimateTagDistanceMeters(const TagObservation &tag, const CameraModel::Intrinsics &intrinsics, double tagSizeMeters);

    /**
     * Leaves out every tag estimated (by estimateTagDistanceMeters) to be farther than the distance from its camera, the frames that left
     * without tags, and the pose candidates of the frames that lost tags (the localizer checks a candidate against its frame, which no longer
     * has the tags it was solved with). Tags and cameras the config does not know are kept, for the localizer to count, and so are frames
     * that were logged without tags.
     *
     * @return how many tags were left out
     */
    int removeFarTags(LogSegment &segment, double maximumDistanceMeters);

    /** A robot that leans by more than this, in degrees, is tilting: more than driving hard on a flat floor does. */
    constexpr double TILTING_DEGREES = 3;
    /** A frame this close in time to a tilting robot, in seconds, counts as taken while it tilts: it lands from a bump and sways after it. */
    constexpr double TILTING_MARGIN_SECONDS = 0.5;

    struct TiltingFrames {
        /** The frames with tags, and how many of them were taken while the robot tilts. */
        int frameCount = 0;
        int tiltingFrameCount = 0;
        /** Whether any odometry step carries the gyro's roll and pitch. Without them no frame counts. */
        bool isTiltKnown = false;
    };

    /**
     * Counts the frames taken while the robot tilts, by the gyro's roll and pitch on its odometry steps. The tilt is measured from the log's
     * median roll and pitch, so a gyro mounted a little off level does not count as a leaning robot.
     */
    TiltingFrames countTiltingFrames(const LogSegment &segment);

    /**
     * Leaves out the frames that countTiltingFrames counts, with their pose candidates. A calibration takes the robot as level, so in these
     * frames a lean would look like a wrong mount. The odometry stays.
     *
     * @return the counts before the frames were left out
     */
    TiltingFrames removeTiltingFrames(LogSegment &segment);
}
