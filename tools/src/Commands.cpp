#include "Commands.h"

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

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <set>
#include <sstream>

namespace gtsamlocalizer::tools {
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

        /** Writes one of a command's results, and adds it to the files the command wrote. */
        bool writeResultFile(const std::filesystem::path &path, const std::string &text, std::vector<std::string> &writtenFiles,
                             std::string &errorMessage) {
            if (!writeTextFile(path, text, errorMessage))
                return false;
            std::error_code error;
            const std::filesystem::path absolutePath = std::filesystem::absolute(path, error);
            writtenFiles.push_back((error ? path : absolutePath).string());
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
            if (std::filesystem::equivalent(first, second, error) && !error)
                return true;
            error.clear();
            const auto firstSize = std::filesystem::file_size(first, error);
            if (error)
                return false;
            const auto secondSize = std::filesystem::file_size(second, error);
            if (error || firstSize != secondSize)
                return false;
            std::ifstream firstFile(first, std::ios::binary), secondFile(second, std::ios::binary);
            if (!firstFile || !secondFile)
                return false;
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

        /** With more than this share of a log's frames taken while the robot leans, what is left may not be enough. */
        constexpr double MUCH_TILTING_SHARE = 0.5;

        void leaveOutTiltingFrames(LogSegment &segment) {
            const TiltingFrames frames = removeTiltingFrames(segment);
            if (!frames.isTiltKnown && frames.frameCount > 0)
                std::cerr << "note: " << segment.name << ": its steps do not carry the gyro's pitch and roll, so frames taken while the robot "
                          << "leaned cannot be left out\n";
            if (frames.tiltingFrameCount > 0)
                std::cout << segment.name << ": " << frames.tiltingFrameCount << " of " << frames.frameCount
                          << " frames with tags left out, taken while the robot leans\n";
            if (frames.tiltingFrameCount > MUCH_TILTING_SHARE * frames.frameCount)
                std::cerr << "warning: " << segment.name << ": the robot leans in much of this log. Calibrate from a drive on flat floor\n";
        }

        void describeAllowedTilting(const LogSegment &segment, const LocalizerConfig &config) {
            if (config.gyroTilt.isEnabled) {
                std::cout << segment.name << ": the cameras tilt with the gyro, so their angles can only be as exact as the gyro is level\n";
                return;
            }
            const TiltingFrames frames = countTiltingFrames(segment);
            if (frames.tiltingFrameCount > 0)
                std::cerr << "warning: " << segment.name << ": the robot leans in " << frames.tiltingFrameCount << " of " << frames.frameCount
                          << " frames with tags, and the config has the gyro's tilt off, so they are taken as level. Leave out --allow-tilting, "
                          << "or turn gyroTilt on in a --priors file\n";
        }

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
            // The other calibration, swerve, uses no frames.
            const bool isCalibration = !isBenchmark && options.command != Command::INSPECT && options.command != Command::SWERVE;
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
                if (isCalibration && !options.isTiltingAllowed)
                    leaveOutTiltingFrames(segment);
                std::string mapError;
                LocalizerConfig config = getStartConfig(segment, &mapError);
                if (!mapError.empty())
                    std::cerr << "warning: " << segment.name << ": its saved map cannot be read (" << mapError
                              << "), so it starts from its config's values, as the robot did\n";
                if (!isBenchmark) {
                    const bool hasOwnTimingNoise = std::any_of(config.cameras.begin(), config.cameras.end(), [](const auto &camera) {
                        return camera.second.captureTimeStandardDeviationSeconds != 0 &&
                               camera.second.captureTimeStandardDeviationSeconds != CameraConfig().captureTimeStandardDeviationSeconds;
                    });
                    if (hasOwnTimingNoise)
                        std::cerr << "note: " << segment.name << ": a calibration leaves out the cameras' timing noise "
                                  << "(captureTimeStandardDeviationSeconds). To calibrate with it, set it in a --priors file\n";
                    holdToCalibrationConditions(config, options.isTiltingAllowed);
                }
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
                if (isCalibration && options.isTiltingAllowed) {
                    LocalizerConfig configWithPriors = config;
                    std::string ignoredError;
                    // A --priors file that cannot be applied is reported by the calibration.
                    if (inputs.priorOverrides.has_value())
                        applyConfigOverrides(inputs.priorOverrides.value(), configWithPriors, ignoredError, scope);
                    describeAllowedTilting(segment, configWithPriors);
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
        int finish(const Options &options, const std::string &name, nlohmann::json result, const std::string &report,
                   std::vector<std::string> &writtenFiles) {
            std::cout << report;
            result["createdBy"] = createToolJson(options);
            const std::filesystem::path directory = getOutputDirectory(options);
            std::string errorMessage;
            if (!writeResultFile(directory / (name + "-report.txt"), report, writtenFiles, errorMessage) ||
                !writeResultFile(directory / (name + ".json"), dumpJson(result) + "\n", writtenFiles, errorMessage)) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            std::cout << "\nWrote " << (directory / (name + ".json")).string() << " and " << (directory / (name + "-report.txt")).string() << "\n";
            return 0;
        }

        int runOdometry(const Options &options, const Inputs &inputs, std::vector<std::string> &writtenFiles) {
            std::string errorMessage;
            const std::optional<OdometryCalibrationResult> result = calibrateOdometry(inputs.segments, inputs.startConfigs, errorMessage);
            if (!options.shouldFitNoise) {
                if (!result.has_value()) {
                    std::cerr << "error: " << errorMessage << "\n";
                    return 1;
                }
                return finish(options, "odometry", toJson(result.value()), formatOdometryReport(result.value()), writtenFiles);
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
            const std::vector<RobotCode> noiseCode = createRobotCode(noiseFit.value());
            json["robotCode"] = toJson(result.has_value() ? join(createRobotCode(result.value()), noiseCode) : noiseCode);
            const std::string odometryReport = result.has_value() ? formatOdometryReport(result.value())
                                                                  : "warning: the odometry scale was not calibrated: " + errorMessage + "\n";
            const std::string check = "\nThe cameras were calibrated with the earlier odometry noise. To check that the fitted noise does not change "
                                      "them, calibrate them again with --apply of this result as well, and compare (robot --fit-noise does this "
                                      "itself).\n";
            return finish(options, "odometry", json, odometryReport + "\n" + formatNoiseFitReport(noiseFit.value()) + check, writtenFiles);
        }

        int runSwerve(const Options &options, const Inputs &inputs, std::vector<std::string> &writtenFiles) {
            std::string errorMessage;
            const std::optional<SwerveCalibrationResult> result = calibrateSwerveModules(inputs.segments, errorMessage);
            if (!result.has_value()) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            return finish(options, "swerve", toJson(result.value()), formatSwerveReport(result.value()), writtenFiles);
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

        int runCameras(const Options &options, const Inputs &inputs, std::vector<std::string> &writtenFiles) {
            std::string errorMessage;
            const std::optional<CamerasCalibrationResult> result = calibrateCameras(inputs.segments, inputs.startConfigs, createCamerasOptions(options),
                                                                                    createSettings(options, inputs), std::cout, errorMessage);
            if (!result.has_value()) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            return finish(options, "cameras", toJson(result.value()), "\n" + formatCamerasReport(result.value()), writtenFiles);
        }

        int runRobot(const Options &options, const Inputs &inputs, std::vector<std::string> &writtenFiles) {
            std::string errorMessage;
            const std::optional<RobotCalibrationResult> result = calibrateRobot(inputs.segments, inputs.startConfigs, createCamerasOptions(options),
                                                                                createSettings(options, inputs), options.shouldFitNoise, std::cout,
                                                                                errorMessage);
            if (!result.has_value()) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            return finish(options, "robot", toJson(result.value()), "\n" + formatRobotReport(result.value()), writtenFiles);
        }

        TagsOptions createTagsOptions(const Options &options) {
            TagsOptions tagsOptions;
            tagsOptions.gauge = options.gauge.value_or(TagGauge::AVERAGE);
            tagsOptions.referenceTagID = options.tagID;
            tagsOptions.referenceTagHold = options.referenceTagHold.value_or(ReferenceTagHold::PLANAR_POSE);
            return tagsOptions;
        }

        /**
         * Writes the learned tags as a WPILib field layout, and with --map also as the library's own map.
         */
        bool writeMapFiles(const Options &options, const MapState &map, double fieldLengthMeters, double fieldWidthMeters,
                           std::vector<std::string> &writtenFiles) {
            const std::filesystem::path directory = getOutputDirectory(options);
            std::string errorMessage;
            if (!writeResultFile(directory / "layout.json", MapFile::exportLayoutJson(map, fieldLengthMeters, fieldWidthMeters), writtenFiles,
                                 errorMessage) ||
                (options.shouldWriteMap && !writeResultFile(directory / "map.txt", MapFile::serialize(map), writtenFiles, errorMessage))) {
                std::cerr << "error: " << errorMessage << "\n";
                return false;
            }
            std::cout << "Wrote " << (directory / "layout.json").string()
                      << (options.shouldWriteMap ? " and " + (directory / "map.txt").string() : "") << "\n";
            return true;
        }

        int runTags(const Options &options, const Inputs &inputs, std::vector<std::string> &writtenFiles) {
            std::string errorMessage;
            const std::optional<TagsCalibrationResult> result = calibrateTags(inputs.segments, inputs.startConfigs, createTagsOptions(options),
                                                                              createSettings(options, inputs), std::cout, errorMessage);
            if (!result.has_value()) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            const int exitCode = finish(options, "tags", toJson(result.value()), "\n" + formatTagsReport(result.value()), writtenFiles);
            if (exitCode != 0 || !writeMapFiles(options, result->map, result->fieldLengthMeters, result->fieldWidthMeters, writtenFiles))
                return 1;
            return 0;
        }

        int runAll(const Options &options, const Inputs &inputs, std::vector<std::string> &writtenFiles) {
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
            const int exitCode = finish(options, "all", toJson(result.value()), "\n" + formatAllReport(result.value()), writtenFiles);
            if (exitCode != 0 || !writeMapFiles(options, result->refinedTags.map, result->refinedTags.fieldLengthMeters,
                                                result->refinedTags.fieldWidthMeters, writtenFiles))
                return 1;
            return 0;
        }

        /**
         * Benchmarks the batch files' own config, and then each --priors file's setting, with a table of them at the end.
         */
        int runBenchmark(const Options &options, const Inputs &inputs, std::vector<std::string> &writtenFiles) {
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
                    if (inputs.odometryNoise.has_value())
                        for (CycleBatch &batch : segments[i].batches)
                            inputs.odometryNoise->applyTo(batch);
                    segments[i].config = config;
                    if (!options.applyFiles.empty())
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
                !writeResultFile(std::filesystem::path(options.outputDirectory.value()) / "benchmark-report.txt", report.str(), writtenFiles,
                                 errorMessage)) {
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

        int runCommand(const Options &options, std::vector<std::string> &writtenFiles) {
            Inputs inputs;
            std::string errorMessage;
            const bool isCalibration = options.command != Command::INSPECT && options.command != Command::BENCHMARK;
            if (isCalibration && !checkOutputDirectory(options, errorMessage)) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            if (!loadInputs(options, inputs, errorMessage)) {
                std::cerr << "error: " << errorMessage << "\n";
                return 1;
            }
            switch (options.command.value()) {
                case Command::INSPECT:
                    std::cout << inspectSegments(inputs.segments);
                    return 0;
                case Command::BENCHMARK:
                    return runBenchmark(options, inputs, writtenFiles);
                case Command::ODOMETRY:
                    return runOdometry(options, inputs, writtenFiles);
                case Command::SWERVE:
                    return runSwerve(options, inputs, writtenFiles);
                case Command::CAMERAS:
                    return runCameras(options, inputs, writtenFiles);
                case Command::ROBOT:
                    return runRobot(options, inputs, writtenFiles);
                case Command::TAGS:
                    return runTags(options, inputs, writtenFiles);
                case Command::ALL:
                    return runAll(options, inputs, writtenFiles);
            }
            return 1;
        }

        /**
         * A command that failed leaves the result of an earlier run in the output folder, where it looks like this run's.
         */
        void warnAboutEarlierResult(const Options &options, const std::vector<std::string> &writtenFiles) {
            std::error_code error;
            const std::filesystem::path result =
                    std::filesystem::absolute(getOutputDirectory(options) / (std::string(getCommandName(options.command.value())) + ".json"), error);
            if (!error && std::find(writtenFiles.begin(), writtenFiles.end(), result.string()) == writtenFiles.end() && std::filesystem::exists(result, error))
                std::cerr << "warning: " << result.string() << " and the files beside it are from an earlier run, not from this one\n";
        }

        int parseAndRun(const std::vector<std::string> &arguments, std::vector<std::string> &writtenFiles) {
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
            const int exitCode = runCommand(options.value(), writtenFiles);
            if (exitCode != 0)
                warnAboutEarlierResult(options.value(), writtenFiles);
            return exitCode;
        }
    }

    int runCommandLine(const std::vector<std::string> &arguments, std::vector<std::string> &writtenFiles) {
        // Anything thrown becomes an error message: a crash would leave nothing to say what went wrong.
        try {
            return parseAndRun(arguments, writtenFiles);
        } catch (const std::exception &exception) {
            std::cerr << "error: the command stopped on an unexpected problem: " << exception.what() << "\n";
        } catch (...) {
            std::cerr << "error: the command stopped on an unexpected problem\n";
        }
        return 3;
    }
}
