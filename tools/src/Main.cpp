#include "Benchmark.h"
#include "CommandLine.h"
#include "ConfigOverrides.h"
#include "Inspect.h"
#include "LogSegment.h"

#include <filesystem>
#include <fstream>
#include <iostream>

using namespace gtsamlocalizer::tools;

namespace {
    bool readJsonFile(const std::string &path, nlohmann::json &json, std::string &errorMessage) {
        std::ifstream file(path);
        if (!file) {
            errorMessage = "Cannot open " + path;
            return false;
        }
        json = nlohmann::json::parse(file, nullptr, false);
        if (json.is_discarded()) {
            errorMessage = path + " is not valid JSON";
            return false;
        }
        return true;
    }

    bool writeTextFile(const std::filesystem::path &path, const std::string &text, std::string &errorMessage) {
        std::error_code error;
        if (path.has_parent_path())
            std::filesystem::create_directories(path.parent_path(), error);
        std::ofstream file(path, std::ios::binary);
        file << text;
        if (!file) {
            errorMessage = "Cannot write " + path.string();
            return false;
        }
        return true;
    }

    /**
     * Loads every batch file and applies the options that change the inputs or the config, the same for every command.
     */
    bool loadSegments(const Options &options, std::vector<LogSegment> &segments, std::string &errorMessage) {
        for (const std::string &path : options.batchFiles) {
            const std::optional<LoadedFile> file = loadBatchFile(path, errorMessage);
            if (!file.has_value())
                return false;
            for (const std::string &warning : file->warnings)
                std::cerr << "warning: " << warning << "\n";
            segments.insert(segments.end(), file->segments.begin(), file->segments.end());
        }
        if (options.priorsFile.has_value()) {
            nlohmann::json overrides;
            if (!readJsonFile(options.priorsFile.value(), overrides, errorMessage))
                return false;
            for (LogSegment &segment : segments) {
                if (!applyConfigOverrides(overrides, segment.config, errorMessage)) {
                    errorMessage = options.priorsFile.value() + ", for " + segment.name + ": " + errorMessage;
                    return false;
                }
            }
        }
        if (!options.applyFiles.empty()) {
            errorMessage = "--apply is not available yet";
            return false;
        }
        for (LogSegment &segment : segments) {
            if (options.lagSeconds.has_value())
                segment.config.smootherLagSeconds = options.lagSeconds.value();
            if (options.maximumTagDistanceMeters.has_value()) {
                const int removedTagCount = removeFarTags(segment, options.maximumTagDistanceMeters.value());
                std::cout << segment.name << ": " << removedTagCount << " tag detections past " << options.maximumTagDistanceMeters.value()
                          << " m left out\n";
            }
        }
        return true;
    }

    int run(const Options &options) {
        std::vector<LogSegment> segments;
        std::string errorMessage;
        if (!loadSegments(options, segments, errorMessage)) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        switch (options.command.value()) {
            case Command::INSPECT:
                std::cout << inspectSegments(segments);
                return 0;
            case Command::BENCHMARK: {
                const std::string report = benchmarkSegments(segments);
                std::cout << report;
                if (options.outputDirectory.has_value() &&
                    !writeTextFile(std::filesystem::path(options.outputDirectory.value()) / "benchmark-report.txt", report, errorMessage)) {
                    std::cerr << "error: " << errorMessage << "\n";
                    return 1;
                }
                return 0;
            }
            default:
                std::cerr << "error: " << getCommandName(options.command.value()) << " is not available yet\n";
                return 1;
        }
    }
}

int main(int argumentCount, char **argumentValues) {
    const std::vector<std::string> arguments(argumentValues + 1, argumentValues + argumentCount);
    std::string errorMessage;
    const std::optional<Options> options = parseCommandLine(arguments, errorMessage);
    if (!options.has_value()) {
        std::cerr << "error: " << errorMessage << "\n";
        return 2;
    }
    if (options->shouldShowHelp) {
        std::cout << getHelpText(options->command);
        return 0;
    }
    return run(options.value());
}
