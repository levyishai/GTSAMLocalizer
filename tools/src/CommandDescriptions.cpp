#include "CommandDescriptions.h"

#include "gtsamlocalizer/Version.h"

#include <nlohmann/json.hpp>

namespace gtsamlocalizer::tools {
    namespace {
        OptionDescription output(const std::string &help) {
            return {"output", OptionKind::FOLDER, "folder", help};
        }

        OptionDescription apply() {
            return {"apply", OptionKind::FILE, "result.json",
                    "An earlier result to apply first, such as odometry.json before cameras, or robot.json before tags. Later ones win.",
                    true, {}, {".json"}};
        }

        OptionDescription priors() {
            return {"priors", OptionKind::FILE, "file.json", "Changes priors and solver settings, by the Java config's field names.", false, {},
                    {".json"}};
        }

        OptionDescription lag() {
            return {"lag", OptionKind::NUMBER, "seconds", "The smoother's window during the solves, at least 3 s (default: each whole log)."};
        }

        OptionDescription maximumTagDistance(const std::string &help) {
            return {"maximum-tag-distance", OptionKind::NUMBER, "meters", help};
        }

        std::vector<OptionDescription> calibrationOptions() {
            return {output("Where the result and the report go (default: gtsamcalibrator-output in the folder the calibrator runs in)."),
                    apply(), priors(), lag(),
                    maximumTagDistance("Leaves out tags estimated, from their size in the image, to be farther than this from their camera.")};
        }

        std::vector<OptionDescription> trustedTagOptions() {
            return {{"tag", OptionKind::NUMBER, "ID", "The trusted tag (default: the config's reference tag)."},
                    {"tag-height", OptionKind::NUMBER, "meters", "The height of its center above the floor (default: the layout's)."},
                    {"tag-roll", OptionKind::NUMBER, "degrees", "Its roll, as in a WPILib field layout (default: the layout's)."},
                    {"tag-pitch", OptionKind::NUMBER, "degrees", "Its pitch, as in a WPILib field layout (default: the layout's)."},
                    {"refine-intrinsics", OptionKind::FLAG, "", "Also estimates each lens calibration, around PhotonVision's."},
                    {"keep-time-offsets", OptionKind::FLAG, "", "Keeps the cameras' time offsets as the logs have them; they are only checked."}};
        }

        std::vector<OptionDescription> gaugeOptions() {
            return {{"gauge", OptionKind::CHOICE, "", "What pins the map: the layout's average (the default), or one reference tag.", false,
                     {"average", "reference"}},
                    {"hold", OptionKind::CHOICE, "", "With the reference gauge: its x, y and yaw (planar, the default), or its whole pose.", false,
                     {"planar", "full"}}};
        }

        std::vector<OptionDescription> join(std::vector<OptionDescription> first, const std::vector<OptionDescription> &second) {
            first.insert(first.end(), second.begin(), second.end());
            return first;
        }

        const OptionDescription IGNORE_OTHER_TAGS = {"ignore-other-tags", OptionKind::FLAG, "", "Uses the trusted tag only."};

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
            return "text";
        }
    }

    const std::vector<CommandDescription> &getCommandDescriptions() {
        static const std::vector<CommandDescription> descriptions = {
                {Command::ROBOT, "Robot at home",
                 "The usual calibration at home: the wheel scale from spins, then the cameras against one trusted tag, on the same logs.",
                 join(join(calibrationOptions(), trustedTagOptions()),
                      {IGNORE_OTHER_TAGS, {"fit-noise", OptionKind::FLAG, "",
                                           "After the cameras, fits the odometry noise formula and calibrates the cameras again with it."}})},
                {Command::ODOMETRY, "Wheel scale",
                 "The wheel scale, from spinning in place, with the gyro as the reference. No camera is needed.",
                 join(calibrationOptions(), {{"fit-noise", OptionKind::FLAG, "",
                                              "Also fits the odometry noise formula, from driving with tags in view and calibrated cameras."}})},
                {Command::CAMERAS, "Camera mounts",
                 "Each camera's mount and time offset, against one trusted tag whose height, roll and pitch are known.",
                 join(join(calibrationOptions(), trustedTagOptions()), {IGNORE_OTHER_TAGS})},
                {Command::TAGS, "Field tags", "A field's tag map, for a robot whose cameras are calibrated (apply its robot.json).",
                 join(join(calibrationOptions(), {{"tag", OptionKind::NUMBER, "ID", "The reference tag (default: the config's)."}}),
                      gaugeOptions())},
                {Command::ALL, "Everything",
                 "From field logs with one trusted tag: the wheel scale, the cameras, the tags, then one joint solve of the cameras and tags.",
                 join(join(join(calibrationOptions(), trustedTagOptions()), gaugeOptions()),
                      {{"from-scratch", OptionKind::FLAG, "", "Frees everything at once instead of in stages; prefer the staged run."}})},
                {Command::BENCHMARK, "Benchmark", "The solver's time per loop and its memory, on these logs, at full speed.",
                 {output("Also writes the report there."), apply(),
                  {"priors", OptionKind::FILE, "file.json", "A setting to compare: the logs' config changed by this file. Each one is run.", true, {},
                   {".json"}},
                  {"lag", OptionKind::NUMBER, "seconds", "The smoother's window (default: the logs' own)."},
                  maximumTagDistance("Leaves out tags estimated to be farther than this from their camera.")}},
                {Command::INSPECT, "Inspect", "What the batch files hold, and which inputs a calibration needs are missing.",
                 {maximumTagDistance("Counts the tags as a calibration with this option would see them.")}},
        };
        return descriptions;
    }

    std::string describeCommandsAsJson() {
        nlohmann::json commands = nlohmann::json::array();
        for (const CommandDescription &command : getCommandDescriptions()) {
            nlohmann::json options = nlohmann::json::array();
            for (const OptionDescription &option : command.options)
                options.push_back({{"name", option.name}, {"kind", getKindName(option.kind)}, {"placeholder", option.placeholder},
                                   {"help", option.help}, {"repeatable", option.isRepeatable}, {"choices", option.choices},
                                   {"extensions", option.extensions}});
            commands.push_back({{"name", getCommandName(command.command)}, {"title", command.title}, {"description", command.help},
                                {"options", options}});
        }
        return nlohmann::json({{"version", LIBRARY_VERSION}, {"commands", commands}}).dump();
    }
}
