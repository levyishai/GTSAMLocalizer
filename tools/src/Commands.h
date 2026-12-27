#pragma once

#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * Runs one gtsamcalibrator command line: reads it, shows the help it asks for, or runs the command, printing its report to standard
     * output and its errors to standard error. Anything the command throws becomes an error message. Call it on a thread with a large
     * stack (runOnLargeStack), as the solves of long logs recurse deeply.
     *
     * @param arguments    the arguments after the program's name
     * @param writtenFiles the result files the command wrote are added to it, as absolute paths, in the order written
     * @return the exit code: 0 done, 1 the command failed, 2 the command line is wrong, 3 an unexpected problem
     */
    int runCommandLine(const std::vector<std::string> &arguments, std::vector<std::string> &writtenFiles);
}
