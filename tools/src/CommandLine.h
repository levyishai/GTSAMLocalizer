#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"

#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    enum class Command {
        ODOMETRY,
        CAMERAS,
        ROBOT,
        TAGS,
        ALL,
        BENCHMARK,
        INSPECT
    };

    /** What the command line asked for. Values that were not given are empty, so each command uses its own default. */
    struct Options {
        /** Empty when only the general help was asked for. */
        std::optional<Command> command;
        bool shouldShowHelp = false;
        std::vector<std::string> batchFiles;

        std::optional<std::string> outputDirectory;
        std::optional<std::string> priorsFile;
        /** Earlier results to apply to the batches, in order. */
        std::vector<std::string> applyFiles;
        std::optional<double> lagSeconds;
        std::optional<double> maximumTagDistanceMeters;

        /** The trusted tag of cameras, robot and all, or the reference tag of tags. */
        std::optional<int> tagID;
        std::optional<double> tagHeightMeters;
        std::optional<double> tagRollDegrees;
        std::optional<double> tagPitchDegrees;
        bool shouldRefineIntrinsics = false;
        bool shouldEstimateTimeOffsets = false;
        bool shouldIgnoreOtherTags = false;

        bool shouldFitNoise = false;

        std::optional<TagGauge> gauge;
        std::optional<ReferenceTagHold> referenceTagHold;
        bool isFromScratch = false;
    };

    /**
     * Reads the command line: the command, then options and batch files in any order. An option's value follows it, or is joined to it
     * with "=".
     *
     * @param arguments    the arguments after the program's name
     * @param errorMessage set to the reason when the command line is wrong
     * @return the options, or nothing
     */
    std::optional<Options> parseCommandLine(const std::vector<std::string> &arguments, std::string &errorMessage);

    /**
     * @param command the command to explain, or nothing for the overview of every command
     */
    std::string getHelpText(std::optional<Command> command);

    std::string getCommandName(Command command);
}
