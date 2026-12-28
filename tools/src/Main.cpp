/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "CalibratorPage.h"
#include "Commands.h"
#include "LargeStack.h"

#include <string>
#include <vector>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

using namespace gtsamlocalizer::tools;

namespace {
    /**
     * Whether the program was opened from File Explorer rather than from a terminal or a script: only then is it the one process of
     * its console window. Linux and macOS give no such sign, so there the page is opened with gui.
     */
    bool isOpenedFromFileManager() {
#if defined(_WIN32)
        DWORD processes[2];
        return GetConsoleProcessList(processes, 2) == 1;
#else
        return false;
#endif
    }
}

int main(int argumentCount, char **argumentValues) {
#if defined(_WIN32)
    // The executable's manifest makes its code page UTF-8 (tools/src/gtsamcalibrator.manifest), so the arguments and the paths are UTF-8;
    // the console shows them so too.
    SetConsoleOutputCP(CP_UTF8);
#endif
    std::vector<std::string> arguments(argumentValues + 1, argumentValues + argumentCount);
    // Without arguments, a terminal or a script gets the help and the program ends, as a script expects. Opened from File Explorer, the
    // help would vanish with the window, so there it is the page.
    if (arguments.empty() && isOpenedFromFileManager())
        arguments = {"gui"};
    if (!arguments.empty() && arguments.front() == "gui")
        return serveCalibratorPage(std::vector<std::string>(arguments.begin() + 1, arguments.end()));
    return runOnLargeStack([&] {
        std::vector<std::string> writtenFiles;
        return runCommandLine(arguments, writtenFiles);
    });
}
