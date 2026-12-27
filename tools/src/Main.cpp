#include "AllCalibration.h"
#include "Benchmark.h"
#include "CamerasCalibration.h"
#include "CommandLine.h"
#include "ConfigOverrides.h"
#include "Inspect.h"
#include "LogSegment.h"
#include "OdometryCalibration.h"
#include "OdometryNoiseFit.h"
#include "ResultFiles.h"
#include "RobotCalibration.h"
#include "SwerveCalibration.h"
#include "TagsCalibration.h"

#include "gtsamlocalizer/MapFile.h"
#include "gtsamlocalizer/Version.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <set>
#include <sstream>

#if defined(_WIN32)
#define NOMINMAX
#include <windows.h>
#else
#include <pthread.h>
#endif

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    constexpr double PI = 3.14159265358979323846;

    bool readJsonFile(const std::string &path, nlohmann::json &json, std::string &errorMessage) {
        std::ifstream file(path, std::ios::binary);
        if (!file) {
            errorMessage = "Cannot open " + path;
            return false;
        }
        std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
        if (text.size() >= 2 && ((text[0] == '\xFF' && text[1] == '\xFE') || (text[0] == '\xFE' && text[1] == '\xFF'))) {
            errorMessage = path + " is UTF-16 text (as Windows PowerShell 5.1's > writes it): save it as UTF-8, for example with "
                                  "Out-File -Encoding utf8";
            return false;
        }
        if (text.rfind("\xEF\xBB\xBF", 0) == 0)
            text.erase(0, 3);
        try {
            json = nlohmann::json::parse(text);
        } catch (const nlohmann::json::parse_error &error) {
            errorMessage = path + " is not valid JSON: " + error.what();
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

    std::filesystem::path getOutputDirectory(const Options &options) {
        return options.outputDirectory.value_or(DEFAULT_OUTPUT_DIRECTORY);
    }

    /**
     * Checks that the output folder can be written, before a run that can take long: a mistake must show now, not after it.
     */
    bool checkOutputDirectory(const Options &options, std::string &errorMessage) {
        const std::filesystem::path probe = getOutputDirectory(options) / ".gtsamcalibrator-write-check";
        if (!writeTextFile(probe, "", errorMessage)) {
            errorMessage = "The output folder " + getOutputDirectory(options).string() + " cannot be written";
            return false;
        }
        std::error_code error;
        std::filesystem::remove(probe, error);
        return true;
    }

    /**
     * @return whether two batch files are the same file, or copies of it: the same log twice would count as two that agree
     */
    bool isSameBatchFile(const std::string &first, const std::string &second) {
        std::error_code error;
        if (std::filesystem::equivalent(first, second, error))
            return true;
        const auto firstSize = std::filesystem::file_size(first, error);
        if (error)
            return false;
        const auto secondSize = std::filesystem::file_size(second, error);
        if (error || firstSize != secondSize)
            return false;
        std::ifstream firstFile(first, std::ios::binary), secondFile(second, std::ios::binary);
        return std::equal(std::istreambuf_iterator<char>(firstFile), std::istreambuf_iterator<char>(), std::istreambuf_iterator<char>(secondFile));
    }

    /** What every command starts from: the segments, and for each, the config it starts from with the --apply results. */
    struct Inputs {
        std::vector<LogSegment> segments;
        std::vector<LocalizerConfig> startConfigs;
        /** A calibration's --priors file. */
        std::optional<nlohmann::json> priorOverrides;
        /** Every --priors file: the benchmark's settings. */
        std::vector<nlohmann::json> priorsSettings;
        std::optional<OdometryNoiseModel> odometryNoise;
    };

    bool loadInputs(const Options &options, Inputs &inputs, std::string &errorMessage) {
        for (size_t i = 0; i < options.batchFiles.size(); i++) {
            for (size_t j = 0; j < i; j++) {
                if (isSameBatchFile(options.batchFiles[i], options.batchFiles[j])) {
                    errorMessage = options.batchFiles[i] + " is the same log as " + options.batchFiles[j] +
                                   ": a log given twice would count as two logs that agree";
                    return false;
                }
            }
        }
        for (const std::string &path : options.batchFiles) {
            const std::optional<LoadedFile> file = loadBatchFile(path, errorMessage);
            if (!file.has_value())
                return false;
            for (const std::string &warning : file->warnings)
                std::cerr << "warning: " << warning << "\n";
            inputs.segments.insert(inputs.segments.end(), file->segments.begin(), file->segments.end());
        }
        std::vector<nlohmann::json> results;
        for (const std::string &path : options.applyFiles) {
            nlohmann::json result;
            if (!readJsonFile(path, result, errorMessage))
                return false;
            results.push_back(result);
        }
        const bool isBenchmark = options.command == Command::BENCHMARK;
        const OverrideScope scope = isBenchmark ? OverrideScope::BENCHMARK : OverrideScope::CALIBRATION;
        for (const std::string &path : options.priorsFiles) {
            nlohmann::json overrides;
            if (!readJsonFile(path, overrides, errorMessage))
                return false;
            inputs.priorsSettings.push_back(overrides);
        }
        if (!isBenchmark && !inputs.priorsSettings.empty())
            inputs.priorOverrides = inputs.priorsSettings.front();
        std::set<std::string> printedNotes;
        for (LogSegment &segment : inputs.segments) {
            if (options.maximumTagDistanceMeters.has_value()) {
                const int removedTagCount = removeFarTags(segment, options.maximumTagDistanceMeters.value());
                std::cout << segment.name << ": " << removedTagCount << " tag detections past " << options.maximumTagDistanceMeters.value()
                          << " m left out\n";
            }
            std::string mapError;
            LocalizerConfig config = getStartConfig(segment, &mapError);
            if (!mapError.empty())
                std::cerr << "warning: " << segment.name << ": its saved map cannot be read (" << mapError
                          << "), so it starts from its config's values, as the robot did\n";
            for (size_t i = 0; i < results.size(); i++) {
                std::vector<std::string> notes;
                if (!applyResult(results[i], config, inputs.odometryNoise, notes, errorMessage)) {
                    errorMessage = options.applyFiles[i] + ": " + errorMessage;
                    return false;
                }
                for (const std::string &note : notes)
                    if (printedNotes.insert(options.applyFiles[i] + ": " + note).second)
                        std::cerr << "note: " << options.applyFiles[i] << ": " << note << "\n";
            }
            // A --priors file names fields, and a mistake must show before a long run, not after it.
            for (size_t i = 0; i < inputs.priorsSettings.size(); i++) {
                LocalizerConfig checkedConfig = config;
                if (!applyConfigOverrides(inputs.priorsSettings[i], checkedConfig, errorMessage, scope)) {
                    errorMessage = options.priorsFiles[i] + ", for " + segment.name + ": " + errorMessage;
                    return false;
                }
            }
            inputs.startConfigs.push_back(config);
        }
        if (inputs.segments.empty()) {
            errorMessage = "The batch files hold no localizer";
            return false;
        }
        return true;
    }

    CalibrationSettings createSettings(const Options &options, const Inputs &inputs) {
        CalibrationSettings settings;
        settings.lagSeconds = options.lagSeconds;
        settings.priorOverrides = inputs.priorOverrides;
        settings.odometryNoise = inputs.odometryNoise;
        return settings;
    }

    nlohmann::json createToolJson(const Options &options) {
        return {{"tool", "gtsamcalibrator"}, {"version", LIBRARY_VERSION}, {"command", getCommandName(options.command.value())},
                {"batchFiles", options.batchFiles}, {"applied", options.applyFiles}};
    }

    /**
     * Writes a result and its report to the output folder, and prints the report. The report goes first, so a result that cannot be
     * written still leaves it.
     */
    int finish(const Options &options, const std::string &name, nlohmann::json result, const std::string &report) {
        std::cout << report;
        result["createdBy"] = createToolJson(options);
        const std::filesystem::path directory = getOutputDirectory(options);
        std::string errorMessage;
        if (!writeTextFile(directory / (name + "-report.txt"), report, errorMessage) ||
            !writeTextFile(directory / (name + ".json"), dumpJson(result) + "\n", errorMessage)) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        std::cout << "\nWrote " << (directory / (name + ".json")).string() << " and " << (directory / (name + "-report.txt")).string() << "\n";
        return 0;
    }

    int runOdometry(const Options &options, const Inputs &inputs) {
        std::string errorMessage;
        const std::optional<OdometryCalibrationResult> result = calibrateOdometry(inputs.segments, inputs.startConfigs, errorMessage);
        if (!options.shouldFitNoise) {
            if (!result.has_value()) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            return finish(options, "odometry", toJson(result.value()), formatOdometryReport(result.value()));
        }

        // The noise fit, with the scale just calibrated, if it was.
        std::vector<LocalizerConfig> configs = inputs.startConfigs;
        if (result.has_value())
            for (LocalizerConfig &config : configs)
                config.odometryScale = result->odometryScale;
        std::string noiseErrorMessage;
        const std::optional<NoiseFitResult> noiseFit = fitOdometryNoise(inputs.segments, configs, createSettings(options, inputs), std::cout,
                                                                        noiseErrorMessage);
        if (!noiseFit.has_value()) {
            if (!result.has_value())
                std::cerr << "error: " << errorMessage << "\n";
            std::cerr << "error: " << noiseErrorMessage << "\n";
            return 1;
        }
        nlohmann::json json = result.has_value() ? toJson(result.value()) : nlohmann::json::object();
        json["odometryNoise"] = toNoiseValuesJson(noiseFit.value());
        json["noiseFit"] = toJson(noiseFit.value());
        const std::string odometryReport = result.has_value() ? formatOdometryReport(result.value())
                                                              : "warning: the odometry scale was not calibrated: " + errorMessage + "\n";
        const std::string check = "\nThe cameras were calibrated with the earlier odometry noise. To check that the fitted noise does not change "
                                  "them, calibrate them again with --apply of this result as well, and compare (robot --fit-noise does this "
                                  "itself).\n";
        return finish(options, "odometry", json, odometryReport + "\n" + formatNoiseFitReport(noiseFit.value()) + check);
    }

    CamerasOptions createCamerasOptions(const Options &options) {
        CamerasOptions camerasOptions;
        camerasOptions.trustedTagID = options.tagID;
        camerasOptions.tagHeightMeters = options.tagHeightMeters;
        if (options.tagRollDegrees.has_value())
            camerasOptions.tagRollRadians = options.tagRollDegrees.value() * PI / 180;
        if (options.tagPitchDegrees.has_value())
            camerasOptions.tagPitchRadians = options.tagPitchDegrees.value() * PI / 180;
        camerasOptions.shouldRefineIntrinsics = options.shouldRefineIntrinsics;
        camerasOptions.shouldEstimateTimeOffsets = !options.shouldKeepTimeOffsets;
        camerasOptions.shouldUseOtherTags = !options.shouldIgnoreOtherTags;
        return camerasOptions;
    }

    int runCameras(const Options &options, const Inputs &inputs) {
        std::string errorMessage;
        const std::optional<CamerasCalibrationResult> result = calibrateCameras(inputs.segments, inputs.startConfigs, createCamerasOptions(options),
                                                                                createSettings(options, inputs), std::cout, errorMessage);
        if (!result.has_value()) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        return finish(options, "cameras", toJson(result.value()), "\n" + formatCamerasReport(result.value()));
    }

    int runRobot(const Options &options, const Inputs &inputs) {
        std::string errorMessage;
        const std::optional<RobotCalibrationResult> result = calibrateRobot(inputs.segments, inputs.startConfigs, createCamerasOptions(options),
                                                                            createSettings(options, inputs), options.shouldFitNoise, std::cout,
                                                                            errorMessage);
        if (!result.has_value()) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        return finish(options, "robot", toJson(result.value()), "\n" + formatRobotReport(result.value()));
    }

    TagsOptions createTagsOptions(const Options &options) {
        TagsOptions tagsOptions;
        tagsOptions.gauge = options.gauge.value_or(TagGauge::AVERAGE);
        tagsOptions.referenceTagID = options.tagID;
        tagsOptions.referenceTagHold = options.referenceTagHold.value_or(ReferenceTagHold::PLANAR_POSE);
        return tagsOptions;
    }

    /**
     * Writes the learned map as the localizer loads it, and as a WPILib field layout.
     */
    bool writeMapFiles(const Options &options, const MapState &map, double fieldLengthMeters, double fieldWidthMeters) {
        const std::filesystem::path directory = getOutputDirectory(options);
        std::string errorMessage;
        if (!writeTextFile(directory / "map.txt", MapFile::serialize(map), errorMessage) ||
            !writeTextFile(directory / "layout.json", MapFile::exportLayoutJson(map, fieldLengthMeters, fieldWidthMeters), errorMessage)) {
            std::cerr << "error: " << errorMessage << "\n";
            return false;
        }
        std::cout << "Wrote " << (directory / "map.txt").string() << " and " << (directory / "layout.json").string() << "\n";
        return true;
    }

    int runTags(const Options &options, const Inputs &inputs) {
        std::string errorMessage;
        const std::optional<TagsCalibrationResult> result = calibrateTags(inputs.segments, inputs.startConfigs, createTagsOptions(options),
                                                                          createSettings(options, inputs), std::cout, errorMessage);
        if (!result.has_value()) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        const int exitCode = finish(options, "tags", toJson(result.value()), "\n" + formatTagsReport(result.value()));
        if (exitCode != 0 || !writeMapFiles(options, result->map, result->fieldLengthMeters, result->fieldWidthMeters))
            return 1;
        return 0;
    }

    int runAll(const Options &options, const Inputs &inputs) {
        std::string errorMessage;
        const CamerasOptions camerasOptions = createCamerasOptions(options);
        const TagsOptions tagsOptions = createTagsOptions(options);
        const CalibrationSettings settings = createSettings(options, inputs);
        const std::optional<AllCalibrationResult> result = options.isFromScratch
                                                           ? calibrateAllFromScratch(inputs.segments, inputs.startConfigs, camerasOptions, tagsOptions,
                                                                                     settings, std::cout, errorMessage)
                                                           : calibrateAll(inputs.segments, inputs.startConfigs, camerasOptions, tagsOptions, settings,
                                                                          std::cout, errorMessage);
        if (!result.has_value()) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        const int exitCode = finish(options, "all", toJson(result.value()), "\n" + formatAllReport(result.value()));
        if (exitCode != 0 || !writeMapFiles(options, result->refinedTags.map, result->refinedTags.fieldLengthMeters,
                                            result->refinedTags.fieldWidthMeters))
            return 1;
        return 0;
    }

    /**
     * Benchmarks the batch files' own config, and then each --priors file's setting, with a table of them at the end.
     */
    int runBenchmark(const Options &options, const Inputs &inputs) {
        std::vector<std::pair<std::string, std::optional<nlohmann::json>>> settings = {{"the batch files' config", std::nullopt}};
        for (size_t i = 0; i < inputs.priorsSettings.size(); i++)
            settings.emplace_back(options.priorsFiles[i], inputs.priorsSettings[i]);
        std::ostringstream report;
        std::vector<BenchmarkResult> results;
        for (const auto &[name, overrides] : settings) {
            std::vector<LogSegment> segments = inputs.segments;
            for (size_t i = 0; i < segments.size(); i++) {
                LocalizerConfig config = inputs.startConfigs[i];
                if (options.lagSeconds.has_value())
                    config.smootherLagSeconds = options.lagSeconds.value();
                std::string ignoredError;
                if (overrides.has_value())
                    applyConfigOverrides(overrides.value(), config, ignoredError, OverrideScope::BENCHMARK);
                segments[i].config = config;
                segments[i].mapText.clear();
            }
            if (settings.size() > 1)
                report << "=== Setting: " << name << " ===\n";
            results.push_back(benchmarkSegments(segments));
            report << results.back().report;
            std::cout << results.back().report << std::flush;
        }
        if (settings.size() > 1) {
            std::ostringstream table;
            table << "Settings compared (every cycle of every batch file):\n";
            for (size_t i = 0; i < settings.size(); i++) {
                char line[512];
                std::snprintf(line, sizeof(line), "  %-40s mean %8.3f ms, p99 %8.3f ms, max %8.3f ms%s\n", settings[i].first.c_str(),
                              results[i].meanSeconds * 1000, results[i].p99Seconds * 1000, results[i].maximumSeconds * 1000,
                              results[i].hasFault ? ", FAULTED" : "");
                table << line;
            }
            report << table.str();
            std::cout << table.str();
        }
        std::string errorMessage;
        if (options.outputDirectory.has_value() &&
            !writeTextFile(std::filesystem::path(options.outputDirectory.value()) / "benchmark-report.txt", report.str(), errorMessage)) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        for (const BenchmarkResult &result : results) {
            if (result.hasFault) {
                std::cerr << "error: a localizer faulted (see the report), so its timings are not those of a working localizer\n";
                return 1;
            }
        }
        return 0;
    }

    int runSwerve(const Options &options) {
        std::string errorMessage;
        std::vector<RawSwerveLog> logs;
        logs.reserve(options.batchFiles.size());
        for (const std::string &path : options.batchFiles) {
            const std::optional<RawSwerveLog> log = loadRawSwerveLog(path, errorMessage);
            if (!log.has_value()) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            logs.push_back(log.value());
        }
        const std::optional<SwerveCalibrationResult> result = calibrateSwerve(logs, SwerveCalibrationOptions{}, errorMessage);
        if (!result.has_value()) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        return finish(options, "swerve", toJson(result.value()), formatSwerveReport(result.value()));
    }

    int runCommand(const Options &options) {
        Inputs inputs;
        std::string errorMessage;
        const bool isCalibration = options.command != Command::INSPECT && options.command != Command::BENCHMARK;
        if (isCalibration && !checkOutputDirectory(options, errorMessage)) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        if (options.command == Command::SWERVE)
            return runSwerve(options);
        if (!loadInputs(options, inputs, errorMessage)) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        switch (options.command.value()) {
            case Command::INSPECT:
                std::cout << inspectSegments(inputs.segments);
                return 0;
            case Command::BENCHMARK:
                return runBenchmark(options, inputs);
            case Command::ODOMETRY:
                return runOdometry(options, inputs);
            case Command::SWERVE:
                return runSwerve(options);
            case Command::CAMERAS:
                return runCameras(options, inputs);
            case Command::ROBOT:
                return runRobot(options, inputs);
            case Command::TAGS:
                return runTags(options, inputs);
            case Command::ALL:
                return runAll(options, inputs);
        }
        return 1;
    }

    /**
     * Runs the command, turning anything it throws into an error message: a crash would leave nothing to say what went wrong.
     */
    int run(const Options &options) {
        try {
            return runCommand(options);
        } catch (const std::exception &exception) {
            std::cerr << "error: the command stopped on an unexpected problem: " << exception.what() << "\n";
        } catch (...) {
            std::cerr << "error: the command stopped on an unexpected problem\n";
        }
        return 3;
    }
}

int main(int argumentCount, char **argumentValues) {
#if defined(_WIN32)
    // The executable's manifest makes its code page UTF-8 (tools/src/gtsamcalibrator.manifest), so the arguments and the paths are UTF-8;
    // the console shows them so too.
    SetConsoleOutputCP(CP_UTF8);
#endif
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
#if defined(_WIN32)
    // The linker gives the main thread the large stack the solves of long logs need (tools/CMakeLists.txt).
    return run(options.value());
#else
    // The main thread's stack is the shell's limit, often 8 MB, so the command runs in a thread with the large stack the solves of long
    // logs need (tools/CMakeLists.txt): it is only reserved, and costs nothing until a solve uses it.
    constexpr size_t STACK_BYTES = 512 * 1024 * 1024;
    struct Call {
        const Options *options;
        int exitCode;
    } call{&options.value(), 1};
    pthread_attr_t attributes;
    pthread_attr_init(&attributes);
    const int stackError = pthread_attr_setstacksize(&attributes, STACK_BYTES);
    pthread_t thread;
    const int createError = stackError != 0 ? stackError : pthread_create(&thread, &attributes, [](void *argument) -> void * {
        Call *runningCall = static_cast<Call *>(argument);
        runningCall->exitCode = run(*runningCall->options);
        return nullptr;
    }, &call);
    pthread_attr_destroy(&attributes);
    if (createError != 0) {
        std::cerr << "warning: no thread with a large stack could be started (error " << createError << "), so a long log may overflow "
                     "the stack; raise the shell's limit (ulimit -s unlimited) if it does\n";
        return run(options.value());
    }
    pthread_join(thread, nullptr);
    return call.exitCode;
#endif
}
