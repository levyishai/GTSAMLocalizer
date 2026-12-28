/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "CommandLine.h"

#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** How a value is entered: a checkbox, a number, a file or a folder (with a browser), or a choice. */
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
        /** For a choice, the values to pick from. */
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
     * commands, their options, and which of those are flags, the same as the command line's.
     */
    const std::vector<CommandDescription> &getCommandDescriptions();

    /**
     * The descriptions as JSON, for the page: {"version", "commands": [{"name", "title", "description", "options": [...]}]}, each option
     * being {"name", "kind", "placeholder", "help", "repeatable", "choices", "extensions"} with the kind in lowercase.
     */
    std::string describeCommandsAsJson();
}
