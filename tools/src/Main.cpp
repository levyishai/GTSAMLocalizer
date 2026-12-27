#include "CalibratorPage.h"
#include "Commands.h"
#include "LargeStack.h"

#include <iostream>
#include <string>
#include <vector>

#if defined(_WIN32)
#define NOMINMAX
#include <windows.h>
#endif

using namespace gtsamlocalizer::tools;

int main(int argumentCount, char **argumentValues) {
#if defined(_WIN32)
    // The executable's manifest makes its code page UTF-8 (tools/src/gtsamcalibrator.manifest), so the arguments and the paths are UTF-8;
    // the console shows them so too.
    SetConsoleOutputCP(CP_UTF8);
#endif
    const std::vector<std::string> arguments(argumentValues + 1, argumentValues + argumentCount);
    // Opened without arguments, as from a file manager, it is the page; so it is with gui.
    if (arguments.empty() || arguments.front() == "gui")
        return serveCalibratorPage(arguments.empty() ? arguments : std::vector<std::string>(arguments.begin() + 1, arguments.end()), std::cout);
    std::string warning;
    const int exitCode = runOnLargeStack([&] { return runCommandLine(arguments); }, warning);
    if (!warning.empty())
        std::cerr << "warning: " << warning << "\n";
    return exitCode;
}
