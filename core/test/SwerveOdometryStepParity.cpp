/*
 * A prototype's check, not a shipped program and not a test ctest runs: builds the odometry steps of real match logs with
 * SwerveOdometryStepBuilder, compares them with the steps the Java library's GTSAMOdometryStepBuilder wrote from the same samples, and
 * times the builder.
 *
 * gtsamlocalizer_swerve_odometry_parity <jobs file> [timing repetitions] [details]
 *
 * With a third argument, every value that would print differently is listed on the error output, except the midpoint variant's, whose
 * difference is known.
 *
 * Each line of the jobs file is "<samples.csv>|<steps-stack.csv>|<x,y;x,y;...>" (the module locations). The samples file's columns are
 * loop_time, time, enabled, gyro_yaw, then the distance and the angle of each module; the rows that share a loop time are one robot
 * loop, and are given to the builder in one call. The Java steps of each variant are read from steps-<variant>.csv next to the samples.
 */
#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using gtsamlocalizer::OdometryStep;
using gtsamlocalizer::OdometryStepConfig;
using gtsamlocalizer::SwerveModuleLocation;
using gtsamlocalizer::SwerveOdometrySample;
using gtsamlocalizer::SwerveOdometryStepBuilder;

namespace {
    constexpr size_t COLUMN_COUNT = 11;
    constexpr size_t GYRO_JUMP_COLUMN = 10;
    const char *const COLUMN_NAMES[COLUMN_COUNT] = {"start", "end", "x", "y", "yaw", "std_x", "std_y", "std_yaw", "wheel_yaw_change",
                                                    "kinematic_residual", "is_gyro_jump"};
    /** A difference above half the last printed digit prints differently. The slack is for the parsing's own rounding. */
    constexpr double PRINTED_DIFFERENTLY_UNITS = 0.5 + 1e-3;

    struct Variant {
        const char *name;
        /** The Java steps it is compared with. */
        const char *referenceName;
        bool isMidpointSteeringAngleEnabled;
        double moduleSlipRobustScaleMeters;
    };

    /**
     * The last one explains the midpoint variant's difference: the pull request's code always takes the gyro's yaw change for the
     * translation, as the plain mean of the modules' implied translations, which a slip rejection with a scale no slip reaches is too.
     */
    const Variant VARIANTS[] = {
            {"default", "stack", false, 0},
            {"midpoint", "midpoint", true, 0},
            {"midpoint+slip0.002", "slip0.002", true, 0.002},
            {"midpoint+slip0.01", "slip0.01", true, 0.01},
            {"midpoint+slip1e6", "midpoint", true, 1e6}
    };

    /** One value of the Java steps file: the number, and the size of its last printed digit. */
    struct PrintedValue {
        double value = 0;
        double unit = 0;
    };

    using ReferenceStep = std::array<PrintedValue, COLUMN_COUNT>;

    struct ColumnDifference {
        double largestAbsolute = 0;
        double largestUnits = 0;
        long long printedDifferentlyCount = 0;
    };

    struct Comparison {
        long long stepCount = 0;
        long long referenceStepCount = 0;
        long long gyroJumpCount = 0;
        std::array<ColumnDifference, COLUMN_COUNT> columns{};

        void add(const Comparison &other) {
            stepCount += other.stepCount;
            referenceStepCount += other.referenceStepCount;
            gyroJumpCount += other.gyroJumpCount;
            for (size_t i = 0; i < COLUMN_COUNT; i++) {
                columns[i].largestAbsolute = std::max(columns[i].largestAbsolute, other.columns[i].largestAbsolute);
                columns[i].largestUnits = std::max(columns[i].largestUnits, other.columns[i].largestUnits);
                columns[i].printedDifferentlyCount += other.columns[i].printedDifferentlyCount;
            }
        }
    };

    std::vector<std::string> split(const std::string &text, char separator) {
        std::vector<std::string> parts;
        size_t start = 0;
        while (true) {
            const size_t end = text.find(separator, start);
            parts.push_back(text.substr(start, end == std::string::npos ? std::string::npos : end - start));
            if (end == std::string::npos)
                return parts;
            start = end + 1;
        }
    }

    std::vector<SwerveModuleLocation> parseModuleLocations(const std::string &text) {
        std::vector<SwerveModuleLocation> locations;
        for (const std::string &module : split(text, ';')) {
            const std::vector<std::string> coordinates = split(module, ',');
            locations.push_back({std::strtod(coordinates[0].c_str(), nullptr), std::strtod(coordinates[1].c_str(), nullptr)});
        }
        return locations;
    }

    /** @return the samples of each robot loop, in order */
    std::vector<std::vector<SwerveOdometrySample>> readLoops(const std::string &path, size_t moduleCount) {
        std::vector<std::vector<SwerveOdometrySample>> loops;
        std::ifstream file(path);
        std::string line;
        std::getline(file, line);
        double loopTimeSeconds = 0;
        while (std::getline(file, line)) {
            const char *cursor = line.c_str();
            char *end = nullptr;
            const auto readNumber = [&cursor, &end]() {
                const double value = std::strtod(cursor, &end);
                cursor = *end == ',' ? end + 1 : end;
                return value;
            };
            const double sampleLoopTimeSeconds = readNumber();
            SwerveOdometrySample sample;
            sample.timeSeconds = readNumber();
            readNumber();
            sample.gyroYawRadians = readNumber();
            sample.modulePositions.resize(moduleCount);
            for (size_t i = 0; i < moduleCount; i++) {
                sample.modulePositions[i].distanceMeters = readNumber();
                sample.modulePositions[i].angleRadians = readNumber();
            }
            if (loops.empty() || sampleLoopTimeSeconds != loopTimeSeconds)
                loops.emplace_back();
            loopTimeSeconds = sampleLoopTimeSeconds;
            loops.back().push_back(std::move(sample));
        }
        return loops;
    }

    /** @return the size of the last digit of a number printed as text: ten to its exponent, divided by ten per digit after its point */
    double calculatePrintedUnit(const char *text, const char *textEnd) {
        int digitsAfterPoint = 0;
        int exponent = 0;
        bool isAfterPoint = false;
        for (const char *cursor = text; cursor < textEnd; cursor++) {
            if (*cursor == 'e' || *cursor == 'E') {
                exponent = std::atoi(cursor + 1);
                break;
            }
            if (*cursor == '.')
                isAfterPoint = true;
            else if (isAfterPoint)
                digitsAfterPoint++;
        }
        return std::pow(10.0, exponent - digitsAfterPoint);
    }

    std::vector<ReferenceStep> readReferenceSteps(const std::string &path) {
        std::vector<ReferenceStep> steps;
        std::ifstream file(path);
        std::string line;
        std::getline(file, line);
        while (std::getline(file, line)) {
            ReferenceStep step;
            const char *cursor = line.c_str();
            for (size_t i = 0; i < COLUMN_COUNT; i++) {
                char *end = nullptr;
                step[i].value = std::strtod(cursor, &end);
                step[i].unit = calculatePrintedUnit(cursor, end);
                cursor = *end == ',' ? end + 1 : end;
            }
            steps.push_back(step);
        }
        return steps;
    }

    OdometryStepConfig createConfig(const Variant &variant) {
        OdometryStepConfig config;
        config.isMidpointSteeringAngleEnabled = variant.isMidpointSteeringAngleEnabled;
        config.moduleSlipRobustScaleMeters = variant.moduleSlipRobustScaleMeters;
        return config;
    }

    std::vector<OdometryStep> buildSteps(const std::vector<std::vector<SwerveOdometrySample>> &loops,
                                         const std::vector<SwerveModuleLocation> &moduleLocations, const OdometryStepConfig &config) {
        SwerveOdometryStepBuilder builder(moduleLocations, config);
        std::vector<OdometryStep> steps;
        for (const std::vector<SwerveOdometrySample> &loop : loops)
            builder.addSamples(loop, steps);
        return steps;
    }

    std::array<double, COLUMN_COUNT> toColumns(const OdometryStep &step) {
        return {step.startTimeSeconds, step.endTimeSeconds, step.motion.x(), step.motion.y(), step.motion.rotation().yaw(),
                step.standardDeviations.x, step.standardDeviations.y, step.standardDeviations.yaw, step.wheelYawChangeRadians,
                step.kinematicResidualMeters, step.isGyroJump ? 1.0 : 0.0};
    }

    /**
     * @param detailsLabel when not empty, every value that would print differently is listed on the error output after this label
     */
    Comparison compare(const std::vector<OdometryStep> &steps, const std::vector<ReferenceStep> &referenceSteps,
                       const std::string &detailsLabel) {
        Comparison comparison;
        comparison.stepCount = static_cast<long long>(steps.size());
        comparison.referenceStepCount = static_cast<long long>(referenceSteps.size());
        const size_t comparedCount = std::min(steps.size(), referenceSteps.size());
        for (size_t stepIndex = 0; stepIndex < comparedCount; stepIndex++) {
            const std::array<double, COLUMN_COUNT> values = toColumns(steps[stepIndex]);
            comparison.gyroJumpCount += steps[stepIndex].isGyroJump ? 1 : 0;
            for (size_t i = 0; i < COLUMN_COUNT; i++) {
                const PrintedValue &reference = referenceSteps[stepIndex][i];
                const double absolute = std::abs(values[i] - reference.value);
                const double units = absolute / reference.unit;
                ColumnDifference &column = comparison.columns[i];
                column.largestAbsolute = std::max(column.largestAbsolute, absolute);
                column.largestUnits = std::max(column.largestUnits, units);
                if (!(units > PRINTED_DIFFERENTLY_UNITS))
                    continue;
                column.printedDifferentlyCount++;
                if (!detailsLabel.empty())
                    std::fprintf(stderr, "%s,step %zu,start %.6f,gyro jump %d,%s,%.17g,java %.17g\n", detailsLabel.c_str(), stepIndex,
                                 steps[stepIndex].startTimeSeconds, steps[stepIndex].isGyroJump ? 1 : 0, COLUMN_NAMES[i], values[i],
                                 reference.value);
            }
        }
        return comparison;
    }

    void print(const std::string &logName, const Variant &variant, const Comparison &comparison) {
        std::printf("%s,%s,%lld,%lld,%lld", logName.c_str(), variant.name, comparison.stepCount, comparison.referenceStepCount,
                    comparison.gyroJumpCount);
        for (const ColumnDifference &column : comparison.columns)
            std::printf(",%.3g,%.3g,%lld", column.largestAbsolute, column.largestUnits, column.printedDifferentlyCount);
        std::printf("\n");
    }

    /** @return the median, over the repetitions, of the seconds one pass over the log takes, a builder call per robot loop */
    double measureMedianSeconds(const std::vector<std::vector<SwerveOdometrySample>> &loops,
                                const std::vector<SwerveModuleLocation> &moduleLocations, const OdometryStepConfig &config, int repetitions) {
        std::vector<double> seconds;
        std::vector<OdometryStep> steps;
        double checksum = 0;
        for (int repetition = 0; repetition < repetitions; repetition++) {
            SwerveOdometryStepBuilder builder(moduleLocations, config);
            const auto start = std::chrono::steady_clock::now();
            for (const std::vector<SwerveOdometrySample> &loop : loops) {
                steps.clear();
                builder.addSamples(loop, steps);
                if (!steps.empty())
                    checksum += steps.back().motion.x();
            }
            seconds.push_back(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
        }
        if (!std::isfinite(checksum))
            std::fprintf(stderr, "The timed steps are not finite\n");
        std::sort(seconds.begin(), seconds.end());
        return seconds[seconds.size() / 2];
    }
}

int main(int argumentCount, char **arguments) {
    if (argumentCount < 2) {
        std::fprintf(stderr, "gtsamlocalizer_swerve_odometry_parity <jobs file> [timing repetitions] [details]\n");
        return 2;
    }
    const int timingRepetitions = argumentCount > 2 ? std::atoi(arguments[2]) : 0;
    const bool shouldListDetails = argumentCount > 3;
    const size_t variantCount = std::size(VARIANTS);

    std::printf("log,variant,steps,java_steps,gyro_jumps");
    for (const char *name : COLUMN_NAMES)
        std::printf(",%s_largest,%s_largest_last_digits,%s_printed_differently", name, name, name);
    std::printf("\n");

    std::vector<Comparison> totals(variantCount);
    std::vector<double> totalSeconds(variantCount, 0);
    long long totalSampleCount = 0;
    std::ifstream jobs(arguments[1]);
    std::string job;
    while (std::getline(jobs, job)) {
        if (!job.empty() && job.back() == '\r')
            job.pop_back();
        if (job.empty())
            continue;
        const std::vector<std::string> parts = split(job, '|');
        const std::string folder = parts[0].substr(0, parts[0].find_last_of("/\\"));
        const std::string logName = folder.substr(folder.find_last_of("/\\") + 1);
        const std::vector<SwerveModuleLocation> moduleLocations = parseModuleLocations(parts[2]);
        const std::vector<std::vector<SwerveOdometrySample>> loops = readLoops(parts[0], moduleLocations.size());
        for (const std::vector<SwerveOdometrySample> &loop : loops)
            totalSampleCount += static_cast<long long>(loop.size());

        for (size_t i = 0; i < variantCount; i++) {
            const OdometryStepConfig config = createConfig(VARIANTS[i]);
            const std::vector<ReferenceStep> referenceSteps =
                    readReferenceSteps(folder + "/steps-" + VARIANTS[i].referenceName + ".csv");
            const bool isDifferenceKnown = std::string(VARIANTS[i].name) == "midpoint";
            const std::string detailsLabel = shouldListDetails && !isDifferenceKnown ? logName + "," + VARIANTS[i].name : "";
            const Comparison comparison = compare(buildSteps(loops, moduleLocations, config), referenceSteps, detailsLabel);
            print(logName, VARIANTS[i], comparison);
            totals[i].add(comparison);
            if (timingRepetitions > 0)
                totalSeconds[i] += measureMedianSeconds(loops, moduleLocations, config, timingRepetitions);
        }
        std::fflush(stdout);
    }

    for (size_t i = 0; i < variantCount; i++)
        print("ALL", VARIANTS[i], totals[i]);
    if (timingRepetitions > 0) {
        std::printf("\nvariant,samples,nanoseconds_per_sample (each log's median of %d passes, summed)\n", timingRepetitions);
        for (size_t i = 0; i < variantCount; i++)
            std::printf("%s,%lld,%.1f\n", VARIANTS[i].name, totalSampleCount, totalSeconds[i] * 1e9 / static_cast<double>(totalSampleCount));
    }
    return 0;
}
