#include "CommandLine.h"
#include "Commands.h"
#include "TestOutput.h"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    std::optional<Options> parse(const std::vector<std::string> &arguments, std::string &errorMessage) {
        return parseCommandLine(arguments, errorMessage);
    }

    /** Makes a link that leads to itself, so asking what it is fails. */
    void createEndlessLink(const std::filesystem::path &link) {
#if defined(_WIN32)
        // A junction, which needs no special rights, unlike a symbolic link.
        ASSERT_EQ(0, std::system(("mklink /J \"" + link.string() + "\" \"" + link.string() + "\" > nul").c_str()));
#else
        std::filesystem::create_symlink(link, link);
#endif
    }
}

TEST(CommandLineTest, optionsAndBatchFilesComeInAnyOrder) {
    std::string errorMessage;
    const std::optional<Options> options = parse({"cameras", "first.batches", "--tag", "8", "--tag-height=0.55", "--refine-intrinsics",
                                                  "second.batches", "--apply", "odometry.json", "--apply", "more.json", "--lag", "12"},
                                                 errorMessage);

    ASSERT_TRUE(options.has_value()) << errorMessage;
    EXPECT_EQ(Command::CAMERAS, options->command);
    EXPECT_EQ((std::vector<std::string>{"first.batches", "second.batches"}), options->batchFiles);
    EXPECT_EQ(8, options->tagID);
    EXPECT_DOUBLE_EQ(0.55, options->tagHeightMeters.value());
    EXPECT_TRUE(options->shouldRefineIntrinsics);
    EXPECT_EQ((std::vector<std::string>{"odometry.json", "more.json"}), options->applyFiles);
    EXPECT_DOUBLE_EQ(12, options->lagSeconds.value());
    EXPECT_FALSE(options->tagRollDegrees.has_value());
}

TEST(CommandLineTest, anOptionOfAnotherCommandIsRefused) {
    std::string errorMessage;
    EXPECT_FALSE(parse({"odometry", "log.batches", "--refine-intrinsics"}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("odometry has no option --refine-intrinsics")) << errorMessage;
    EXPECT_FALSE(parse({"inspect", "log.batches", "--lag", "3"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"tags", "log.batches", "--fit-noise"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"cameras", "log.batches", "--map"}, errorMessage).has_value());
}

TEST(CommandLineTest, wrongValuesAreRefused) {
    std::string errorMessage;
    EXPECT_FALSE(parse({"cameras", "log.batches", "--tag", "eight"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"cameras", "log.batches", "--tag", "8.5"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"cameras", "log.batches", "--lag", "-1"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"cameras", "log.batches", "--lag", "2s"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"cameras", "log.batches", "--lag"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"cameras", "log.batches", "--refine-intrinsics=yes"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"tags", "log.batches", "--gauge", "middle"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"tags", "log.batches", "--hold", "planar"}, errorMessage).has_value()) << "--hold needs --gauge reference";
    EXPECT_TRUE(parse({"tags", "log.batches", "--gauge", "reference", "--hold", "full"}, errorMessage).has_value()) << errorMessage;
}

/**
 * Mistakes that would otherwise run with a value nobody meant: a number in another notation, an option's value taken from the next option,
 * an option given twice (only the last would count), and a smoother window too short for the checks, which read each pose 2 s after it.
 */
TEST(CommandLineTest, valuesNobodyMeantAreRefused) {
    std::string errorMessage;
    EXPECT_FALSE(parse({"cameras", "log.batches", "--tag-height", "0x8"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"cameras", "log.batches", "--tag-height", "inf"}, errorMessage).has_value());
    EXPECT_TRUE(parse({"cameras", "log.batches", "--tag-height", "-.5e-1"}, errorMessage).has_value()) << errorMessage;
    EXPECT_FALSE(parse({"cameras", "log.batches", "--output", "--tag", "8"}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("--output needs a value")) << errorMessage;
    EXPECT_FALSE(parse({"cameras", "log.batches", "--tag", "8", "--tag", "9"}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("more than once")) << errorMessage;
    EXPECT_FALSE(parse({"cameras", "log.batches", "--priors", "a.json", "--priors", "b.json"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"cameras", "log.batches", "--lag", "2"}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("at least 3 s")) << errorMessage;

    const std::optional<Options> benchmark = parse({"benchmark", "log.batches", "--lag", "1", "--priors", "a.json", "--priors", "b.json"},
                                                   errorMessage);
    ASSERT_TRUE(benchmark.has_value()) << errorMessage;
    EXPECT_EQ((std::vector<std::string>{"a.json", "b.json"}), benchmark->priorsFiles) << "each a setting to compare";
}

/**
 * Windows' shells pass a pattern on as it is, so the tool expands it: every matching file of the folder, in order.
 */
TEST(CommandLineTest, batchFilePatternsAreExpanded) {
    const std::filesystem::path directory = getTestCaseOutputPath("patterns");
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    for (const char *name : {"b.batches", "a.batches", "notes.txt"})
        std::ofstream(directory / name) << "x";
    std::string errorMessage;

    const std::optional<Options> options = parse({"inspect", (directory / "*.batches").string()}, errorMessage);

    ASSERT_TRUE(options.has_value()) << errorMessage;
    EXPECT_EQ((std::vector<std::string>{(directory / "a.batches").string(), (directory / "b.batches").string()}), options->batchFiles);
    EXPECT_FALSE(parse({"inspect", (directory / "*.log").string()}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("No file matches")) << errorMessage;
}

/**
 * An entry that cannot be looked at is not a batch file, whether its name matches or not, and does not keep the others from being found.
 */
TEST(CommandLineTest, aPatternSkipsEntriesThatCannotBeLookedAt) {
    const std::filesystem::path directory = getTestCaseOutputPath("links");
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    std::ofstream(directory / "log.batches") << "x";
    createEndlessLink(directory / "link.batches");
    createEndlessLink(directory / "other");
    std::string errorMessage;

    const std::optional<Options> options = parse({"inspect", (directory / "*.batches").string()}, errorMessage);

    ASSERT_TRUE(options.has_value()) << errorMessage;
    EXPECT_EQ(std::vector<std::string>{(directory / "log.batches").string()}, options->batchFiles);
}

#if defined(_WIN32)
/**
 * What goes wrong while the arguments are read is an error message and an exit code, as what goes wrong in the command is. Here it is a
 * file name that is not valid Unicode, which Windows allows and which no text can hold.
 */
TEST(CommandLineTest, aProblemWithTheArgumentsEndsWithAnError) {
    const std::filesystem::path directory = getTestCaseOutputPath("names");
    std::filesystem::create_directories(directory);
    std::ofstream(directory / L"\xD800.batches") << "x";
    std::vector<std::string> writtenFiles;

    EXPECT_EQ(3, runCommandLine({"inspect", (directory / "*.batches").string()}, writtenFiles));
}
#endif

TEST(CommandLineTest, aCommandNeedsBatchFilesAndAKnownName) {
    std::string errorMessage;
    EXPECT_FALSE(parse({"cameras"}, errorMessage).has_value());
    EXPECT_FALSE(parse({"calibrate", "log.batches"}, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("Unknown command calibrate")) << errorMessage;
}

TEST(CommandLineTest, helpNeedsNoBatchFiles) {
    std::string errorMessage;
    const std::optional<Options> overview = parse({}, errorMessage);
    ASSERT_TRUE(overview.has_value());
    EXPECT_TRUE(overview->shouldShowHelp);
    EXPECT_FALSE(overview->command.has_value());

    const std::optional<Options> commandHelp = parse({"tags", "--help"}, errorMessage);
    ASSERT_TRUE(commandHelp.has_value()) << errorMessage;
    EXPECT_TRUE(commandHelp->shouldShowHelp);
    EXPECT_EQ(Command::TAGS, commandHelp->command);

    const std::optional<Options> helpCommand = parse({"help", "robot"}, errorMessage);
    ASSERT_TRUE(helpCommand.has_value());
    EXPECT_EQ(Command::ROBOT, helpCommand->command);
}

/**
 * Every option a command takes is in its help text, so the help never misses one.
 */
TEST(CommandLineTest, everyCommandsHelpNamesItsOptions) {
    const std::vector<std::pair<Command, std::vector<std::string>>> commandOptions = {
            {Command::ODOMETRY, {"--fit-noise", "--output", "--apply", "--priors", "--lag", "--maximum-tag-distance", "--allow-tilting"}},
            {Command::SWERVE, {"--output"}},
            {Command::CAMERAS, {"--tag ", "--tag-height", "--tag-roll", "--tag-pitch", "--refine-intrinsics", "--keep-time-offsets", "--ignore-other-tags",
                                 "--apply"}},
            {Command::ROBOT, {"--fit-noise", "--tag-height", "--keep-time-offsets", "--ignore-other-tags", "--apply"}},
            {Command::TAGS, {"--gauge", "--hold", "--tag ", "--map", "--apply"}},
            {Command::ALL, {"--from-scratch", "--gauge", "--hold", "--map", "--tag-height", "--refine-intrinsics", "--keep-time-offsets"}},
            {Command::BENCHMARK, {"--output", "--priors", "--apply", "--lag", "--maximum-tag-distance"}},
            {Command::INSPECT, {"--maximum-tag-distance"}}
    };
    EXPECT_EQ(getCommands().size(), commandOptions.size()) << "a command is missing here";
    for (const auto &[command, names] : commandOptions) {
        const std::string help = getHelpText(command);
        for (const std::string &name : names)
            EXPECT_NE(std::string::npos, help.find(name)) << getCommandName(command) << " " << name;
    }
}
