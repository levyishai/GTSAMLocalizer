#include "CommandDescriptions.h"

#include "gtsamlocalizer/Version.h"

#include <nlohmann/json.hpp>

namespace gtsamlocalizer::tools {
    namespace {
        OptionDescription createOption(OptionKind kind, const std::string &name, const std::string &placeholder, const std::string &help) {
            OptionDescription option;
            option.name = name;
            option.kind = kind;
            option.placeholder = placeholder;
            option.help = help;
            return option;
        }

        OptionDescription createFlag(const std::string &name, const std::string &help) {
            return createOption(OptionKind::FLAG, name, "", help);
        }

        OptionDescription createNumber(const std::string &name, const std::string &placeholder, const std::string &help) {
            return createOption(OptionKind::NUMBER, name, placeholder, help);
        }

        OptionDescription createFolder(const std::string &name, const std::string &help) {
            return createOption(OptionKind::FOLDER, name, "folder", help);
        }

        OptionDescription createJsonFile(const std::string &name, const std::string &placeholder, const std::string &help) {
            OptionDescription option = createOption(OptionKind::FILE, name, placeholder, help);
            option.extensions = {".json"};
            return option;
        }

        OptionDescription createChoice(const std::string &name, const std::vector<std::string> &choices, const std::string &help) {
            OptionDescription option = createOption(OptionKind::CHOICE, name, "", help);
            option.choices = choices;
            return option;
        }

        OptionDescription createApplyOption() {
            return createJsonFile("apply", "result.json",
                                  "An earlier result to apply first, such as odometry.json before cameras, or robot.json before tags. Later ones "
                                  "win.");
        }

        OptionDescription createMaximumTagDistanceOption(const std::string &help) {
            return createNumber("maximum-tag-distance", "meters", help);
        }

        OptionDescription createRebuildOdometryOption() {
            return createFlag("rebuild-odometry", "Builds the odometry steps again from their module readings, with the priors file's "
                                                  "odometrySteps settings.");
        }

        OptionDescription createIgnoreOtherTagsOption() {
            return createFlag("ignore-other-tags", "Uses the trusted tag only.");
        }

        std::vector<OptionDescription> createCalibrationOptions() {
            return {createFolder("output", "Where the result and the report go (default: gtsamcalibrator-output in the folder the calibrator "
                                           "runs in)."),
                    createApplyOption(),
                    createJsonFile("priors", "file.json", "Changes priors and solver settings, by the Java config's field names."),
                    createNumber("lag", "seconds", "The smoother's window during the solves, at least 3 s (default: each whole log)."),
                    createMaximumTagDistanceOption("Leaves out tags estimated, from their size in the image, to be farther than this from "
                                                   "their camera."),
                    createRebuildOdometryOption()};
        }

        std::vector<OptionDescription> createTrustedTagOptions() {
            return {createNumber("tag", "ID", "The trusted tag (default: the config's reference tag)."),
                    createNumber("tag-height", "meters", "The height of its center above the floor (default: the layout's)."),
                    createNumber("tag-roll", "degrees", "Its roll, as in a WPILib field layout (default: the layout's)."),
                    createNumber("tag-pitch", "degrees", "Its pitch, as in a WPILib field layout (default: the layout's)."),
                    createFlag("refine-intrinsics", "Also estimates each lens calibration, around PhotonVision's."),
                    createFlag("keep-time-offsets", "Keeps the cameras' time offsets as the logs have them; they are only checked.")};
        }

        std::vector<OptionDescription> createGaugeOptions() {
            return {createChoice("gauge", {"average", "reference"}, "What pins the map: the layout's average (the default), or one reference tag."),
                    createChoice("hold", {"planar", "full"}, "With the reference gauge: its x, y and yaw (planar, the default), or its whole pose.")};
        }

        std::vector<OptionDescription> join(std::vector<OptionDescription> first, const std::vector<OptionDescription> &second) {
            first.insert(first.end(), second.begin(), second.end());
            return first;
        }

        std::string getKindName(OptionKind kind) {
            switch (kind) {
                case OptionKind::FLAG:
                    return "flag";
                case OptionKind::NUMBER:
                    return "number";
                case OptionKind::FILE:
                    return "file";
                case OptionKind::FOLDER:
                    return "folder";
                case OptionKind::CHOICE:
                    return "choice";
            }
            return "";
        }
    }

    const std::vector<CommandDescription> &getCommandDescriptions() {
        static const std::vector<CommandDescription> descriptions = {
                {Command::ROBOT, "Robot at home",
                 "The usual calibration at home: the wheel scale from spins, then the cameras against one trusted tag, on the same logs.",
                 join(join(createCalibrationOptions(), createTrustedTagOptions()),
                      {createIgnoreOtherTagsOption(),
                       createFlag("fit-noise", "After the cameras, fits the odometry noise formula and calibrates the cameras again with it.")})},
                {Command::ODOMETRY, "Wheel scale",
                 "The wheel scale, from spinning in place, with the gyro as the reference. No camera is needed.",
                 join(createCalibrationOptions(),
                      {createFlag("fit-noise", "Also fits the odometry noise formula, from driving with tags in view and calibrated cameras.")})},
                {Command::SWERVE, "Swerve modules",
                 "Each module's wheel radius against the others' and its steering offset, from driving and turning. No camera is needed.",
                 {createFolder("output", "Where the result and the report go (default: gtsamcalibrator-output in the folder the calibrator "
                                         "runs in).")}},
                {Command::CAMERAS, "Camera mounts",
                 "Each camera's mount and time offset, against one trusted tag whose height, roll and pitch are known.",
                 join(join(createCalibrationOptions(), createTrustedTagOptions()), {createIgnoreOtherTagsOption()})},
                {Command::TAGS, "Field tags", "A field's tag map, for a robot whose cameras are calibrated (apply its robot.json).",
                 join(join(createCalibrationOptions(), {createNumber("tag", "ID", "The reference tag (default: the config's).")}),
                      createGaugeOptions())},
                {Command::ALL, "Everything",
                 "From field logs with one trusted tag: the wheel scale, the cameras, the tags, then one joint solve of the cameras and tags.",
                 join(join(join(createCalibrationOptions(), createTrustedTagOptions()), createGaugeOptions()),
                      {createFlag("from-scratch", "Frees everything at once instead of in stages; prefer the staged run.")})},
                {Command::BENCHMARK, "Benchmark", "The solver's time per loop and its memory, on these logs, at full speed.",
                 {createFolder("output", "Also writes the report there."),
                  createApplyOption(),
                  createJsonFile("priors", "file.json", "A setting to compare: the logs' config changed by this file. Each one is run."),
                  createNumber("lag", "seconds", "The smoother's window (default: the logs' own)."),
                  createMaximumTagDistanceOption("Leaves out tags estimated to be farther than this from their camera."),
                  createRebuildOdometryOption()}},
                {Command::INSPECT, "Inspect", "What the batch files hold, and which inputs a calibration needs are missing.",
                 {createMaximumTagDistanceOption("Counts the tags as a calibration with this option would see them.")}},
        };
        return descriptions;
    }

    std::string describeCommandsAsJson() {
        nlohmann::json commands = nlohmann::json::array();
        for (const CommandDescription &command : getCommandDescriptions()) {
            nlohmann::json options = nlohmann::json::array();
            for (const OptionDescription &option : command.options)
                options.push_back({{"name", option.name}, {"kind", getKindName(option.kind)}, {"placeholder", option.placeholder},
                                   {"help", option.help}, {"repeatable", isOptionRepeatable(command.command, option.name)},
                                   {"choices", option.choices}, {"extensions", option.extensions}});
            commands.push_back({{"name", getCommandName(command.command)}, {"title", command.title}, {"description", command.help},
                                {"options", options}});
        }
        return nlohmann::json({{"version", LIBRARY_VERSION}, {"commands", commands}}).dump();
    }
}
