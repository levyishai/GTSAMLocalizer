#include "CommandLine.h"

#include <gtest/gtest.h>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    std::optional<Options> parse(const std::vector<std::string> &arguments, std::string &errorMessage) {
        return parseCommandLine(arguments, errorMessage);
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
            {Command::ODOMETRY, {"--fit-noise", "--output", "--apply", "--priors", "--lag", "--maximum-tag-distance"}},
            {Command::CAMERAS, {"--tag ", "--tag-height", "--tag-roll", "--tag-pitch", "--refine-intrinsics", "--keep-time-offsets", "--ignore-other-tags",
                                 "--apply"}},
            {Command::ROBOT, {"--fit-noise", "--tag-height", "--keep-time-offsets", "--ignore-other-tags", "--apply"}},
            {Command::TAGS, {"--gauge", "--hold", "--tag ", "--apply"}},
            {Command::ALL, {"--from-scratch", "--gauge", "--hold", "--tag-height", "--refine-intrinsics", "--keep-time-offsets"}},
            {Command::BENCHMARK, {"--output", "--priors", "--apply", "--lag", "--maximum-tag-distance"}},
            {Command::INSPECT, {"--maximum-tag-distance"}}
    };
    for (const auto &[command, names] : commandOptions) {
        const std::string help = getHelpText(command);
        for (const std::string &name : names)
            EXPECT_NE(std::string::npos, help.find(name)) << getCommandName(command) << " " << name;
    }
}
