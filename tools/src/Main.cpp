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
#include "TagsCalibration.h"

#include "gtsamlocalizer/MapFile.h"
#include "gtsamlocalizer/Version.h"

#include <filesystem>
#include <fstream>
#include <iostream>

#if !defined(_WIN32)
#include <pthread.h>
#endif

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    constexpr double PI = 3.14159265358979323846;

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

    /** What every command starts from: the segments, and for each, the config it starts from with the --apply results. */
    struct Inputs {
        std::vector<LogSegment> segments;
        std::vector<LocalizerConfig> startConfigs;
        std::optional<nlohmann::json> priorOverrides;
        std::optional<OdometryNoiseModel> odometryNoise;
    };

    bool loadInputs(const Options &options, Inputs &inputs, std::string &errorMessage) {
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
        if (options.priorsFile.has_value()) {
            nlohmann::json overrides;
            if (!readJsonFile(options.priorsFile.value(), overrides, errorMessage))
                return false;
            inputs.priorOverrides = overrides;
        }
        for (LogSegment &segment : inputs.segments) {
            if (options.maximumTagDistanceMeters.has_value()) {
                const int removedTagCount = removeFarTags(segment, options.maximumTagDistanceMeters.value());
                std::cout << segment.name << ": " << removedTagCount << " tag detections past " << options.maximumTagDistanceMeters.value()
                          << " m left out\n";
            }
            LocalizerConfig config = getStartConfig(segment);
            for (size_t i = 0; i < results.size(); i++) {
                if (!applyResult(results[i], config, inputs.odometryNoise, errorMessage)) {
                    errorMessage = options.applyFiles[i] + ": " + errorMessage;
                    return false;
                }
            }
            // A --priors file names fields, and a mistake must show before a long run, not after it.
            if (inputs.priorOverrides.has_value()) {
                LocalizerConfig checkedConfig = config;
                if (!applyConfigOverrides(inputs.priorOverrides.value(), checkedConfig, errorMessage)) {
                    errorMessage = options.priorsFile.value() + ", for " + segment.name + ": " + errorMessage;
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
     * Writes a result and its report to the output folder, and prints the report.
     */
    int finish(const Options &options, const std::string &name, nlohmann::json result, const std::string &report) {
        std::cout << report;
        result["createdBy"] = createToolJson(options);
        const std::filesystem::path directory = options.outputDirectory.value_or(".");
        std::string errorMessage;
        if (!writeTextFile(directory / (name + ".json"), result.dump(2) + "\n", errorMessage) ||
            !writeTextFile(directory / (name + "-report.txt"), report, errorMessage)) {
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
        const std::filesystem::path directory = options.outputDirectory.value_or(".");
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

    int runBenchmark(const Options &options, Inputs &inputs) {
        for (size_t i = 0; i < inputs.segments.size(); i++) {
            LocalizerConfig config = inputs.startConfigs[i];
            if (inputs.priorOverrides.has_value()) {
                std::string ignoredError;
                applyConfigOverrides(inputs.priorOverrides.value(), config, ignoredError);
            }
            if (options.lagSeconds.has_value())
                config.smootherLagSeconds = options.lagSeconds.value();
            inputs.segments[i].config = config;
            inputs.segments[i].mapText.clear();
        }
        const std::string report = benchmarkSegments(inputs.segments);
        std::cout << report;
        std::string errorMessage;
        if (options.outputDirectory.has_value() &&
            !writeTextFile(std::filesystem::path(options.outputDirectory.value()) / "benchmark-report.txt", report, errorMessage)) {
            std::cerr << "error: " << errorMessage << "\n";
            return 1;
        }
        return 0;
    }

    int run(const Options &options) {
        Inputs inputs;
        std::string errorMessage;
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
    pthread_attr_setstacksize(&attributes, STACK_BYTES);
    pthread_t thread;
    const int createError = pthread_create(&thread, &attributes, [](void *argument) -> void * {
        Call *runningCall = static_cast<Call *>(argument);
        runningCall->exitCode = run(*runningCall->options);
        return nullptr;
    }, &call);
    pthread_attr_destroy(&attributes);
    if (createError != 0)
        return run(options.value());
    pthread_join(thread, nullptr);
    return call.exitCode;
#endif
}
