#pragma once

#include "CommandLine.h"

#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** How a value is entered: a checkbox, a number, a file or a folder (with a browser), a choice, or text. */
    enum class OptionKind {
        FLAG,
        NUMBER,
        FILE,
        FOLDER,
        CHOICE
    };

    /** One option of one command, as the calibrator's page shows it. */
    struct OptionDescription {
        std::string name;
        OptionKind kind = OptionKind::FLAG;
        /** What the value is, such as "meters" or "ID". */
        std::string placeholder;
        std::string help;
        bool isRepeatable = false;
        std::vector<std::string> choices;
        /** For a file, the extensions the browser shows. */
        std::vector<std::string> extensions;
    };

    struct CommandDescription {
        Command command;
        std::string title;
        std::string help;
        std::vector<OptionDescription> options;
    };

    /**
     * Every command and its options, short enough for a form; gtsamcalibrator <command> --help has the full text. A test keeps the
     * options the same as the ones the command line takes.
     */
    const std::vector<CommandDescription> &getCommandDescriptions();

    /** The descriptions as JSON, for the page: {"version", "commands": [{"name", "title", "help", "options": [...]}]}. */
    std::string describeCommandsAsJson();
}
