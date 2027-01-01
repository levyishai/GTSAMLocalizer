#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"

#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    enum class Command {
        ODOMETRY,
        SWERVE,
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
        /** The --priors files: at most one for a calibration; for the benchmark, each is a setting to compare with the batch files' own. */
        std::vector<std::string> priorsFiles;
        /** Earlier results to apply to the batches, in order. */
        std::vector<std::string> applyFiles;
        std::optional<double> lagSeconds;
        std::optional<double> maximumTagDistanceMeters;
        /** Whether a calibration uses the frames taken while the robot tilts, with the gyro's tilt as the config has it. */
        bool isTiltingAllowed = false;

        /** The trusted tag of cameras, robot and all, or the reference tag of tags. */
        std::optional<int> tagID;
        std::optional<double> tagHeightMeters;
        std::optional<double> tagRollDegrees;
        std::optional<double> tagPitchDegrees;
        bool shouldRefineIntrinsics = false;
        bool shouldKeepTimeOffsets = false;
        bool shouldIgnoreOtherTags = false;

        bool shouldFitNoise = false;

        std::optional<TagGauge> gauge;
        std::optional<ReferenceTagHold> referenceTagHold;
        bool isFromScratch = false;
        /** Whether the library's own map is written beside the layout, for a localizer that goes on learning. */
        bool shouldWriteMap = false;
    };

    /** Where the results go without --output: a folder of the tool's own, in the current directory. */
    constexpr const char *DEFAULT_OUTPUT_DIRECTORY = "gtsamcalibrator-output";

    /**
     * Reads the command line: the command, then options and batch files in any order. An option's value follows it, or is joined to it
     * with "=". A batch file with * or ? in its name is every file its folder has that matches (no shell on Windows expands them). Each
     * option is given once, except --apply, and --priors for the benchmark.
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

    /** Every command the command line takes, in the order of their names. */
    std::vector<Command> getCommands();

    /** The options a command takes, by name without the dashes, in alphabetical order. */
    std::vector<std::string> getOptionNames(Command command);

    /** Whether an option, by name without the dashes, is followed by a value; one that is not is a flag. */
    bool doesOptionTakeValue(const std::string &name);

    /** Whether a command takes an option more than once. */
    bool isOptionRepeatable(Command command, const std::string &name);
}
