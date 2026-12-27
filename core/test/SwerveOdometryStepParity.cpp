/*
 * A check for a developer, not a shipped program and not a test ctest runs, since it needs real match logs: builds the odometry steps
 * of the logs with SwerveOdometryStepBuilder, compares every value with the steps the Java library's step builder made from the same
 * samples, to the last bit, and times the builder.
 *
 * gtsamlocalizer_swerve_odometry_parity <jobs file> <reference folder> [timing repetitions]
 *
 * Each line of the jobs file is "<samples.csv>|<unused>|<x,y;x,y;...>" (the module locations). The samples file's columns are
 * loop_time, time, enabled, gyro_yaw, then the distance and the angle of each module; the rows that share a loop time are one robot
 * loop, and are given to the builder in one call. The Java steps of each variant are read from
 * <reference folder>/<the samples file's folder name>/steps-<variant>.bin: per step, 13 little-endian doubles (start, end, x, y, the
 * rotation quaternion's w and z, the translation and rotation standard deviations, the wheel yaw change, the kinematic residual, the
 * collision flag, the gyro jump flag, the gyro's yaw change).
 */
#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

using gtsamlocalizer::OdometryStep;
using gtsamlocalizer::OdometryStepConfig;
using gtsamlocalizer::PlanarRotation;
using gtsamlocalizer::SwerveModuleLocation;
using gtsamlocalizer::SwerveOdometrySample;
using gtsamlocalizer::SwerveOdometryStepBuilder;

namespace {
    constexpr size_t REFERENCE_VALUE_COUNT = 13;
    constexpr size_t COLUMN_COUNT = 12;
    /** The yaw is compared as an angle: Java holds it as a quaternion, so its bits are not those of the angle it was made from. */
    constexpr size_t YAW_COLUMN = 4;
    const char *const COLUMN_NAMES[COLUMN_COUNT] = {"start", "end", "x", "y", "yaw", "std_translation", "std_rotation", "wheel_yaw_change",
                                                    "kinematic_residual", "is_collision", "is_gyro_jump", "gyro_yaw_change"};

    struct Variant {
        const char *name;
        bool isMidpointSteeringAngleEnabled;
        double moduleSlipRejectionSpeedMetersPerSecond;
    };

    const Variant VARIANTS[] = {{"default", false, 0}, {"midpoint", true, 0}, {"slip", false, 0.5}, {"midpoint-slip", true, 0.5}};

    using Columns = std::array<double, COLUMN_COUNT>;

    struct ColumnDifference {
        long long differentBitsCount = 0;
        double largestAbsolute = 0;
        long long largestUnitsInTheLastPlace = 0;
    };

    struct Comparison {
        long long stepCount = 0;
        long long referenceStepCount = 0;
        long long rebuiltDifferentlyCount = 0;
        std::array<ColumnDifference, COLUMN_COUNT> columns{};

        void add(const Comparison &other) {
            stepCount += other.stepCount;
            referenceStepCount += other.referenceStepCount;
            rebuiltDifferentlyCount += other.rebuiltDifferentlyCount;
            for (size_t i = 0; i < COLUMN_COUNT; i++) {
                columns[i].differentBitsCount += other.columns[i].differentBitsCount;
                columns[i].largestAbsolute = std::max(columns[i].largestAbsolute, other.columns[i].largestAbsolute);
                columns[i].largestUnitsInTheLastPlace = std::max(columns[i].largestUnitsInTheLastPlace, other.columns[i].largestUnitsInTheLastPlace);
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
            sample.setGyroYaw(readNumber());
            sample.modulePositions.resize(moduleCount);
            for (size_t i = 0; i < moduleCount; i++) {
                sample.modulePositions[i].distanceMeters = readNumber();
                sample.modulePositions[i].steeringAngle = PlanarRotation::fromRadians(readNumber());
            }
            if (loops.empty() || sampleLoopTimeSeconds != loopTimeSeconds)
                loops.emplace_back();
            loopTimeSeconds = sampleLoopTimeSeconds;
            loops.back().push_back(std::move(sample));
        }
        return loops;
    }

    std::vector<Columns> readReferenceSteps(const std::string &path) {
        std::vector<Columns> steps;
        std::ifstream file(path, std::ios::binary);
        std::array<double, REFERENCE_VALUE_COUNT> values{};
        while (file.read(reinterpret_cast<char *>(values.data()), sizeof(values))) {
            const double yawRadians = 2 * std::atan2(values[5], values[4]);
            steps.push_back({values[0], values[1], values[2], values[3], yawRadians, values[6], values[7], values[8], values[9], values[10],
                             values[11], values[12]});
        }
        return steps;
    }

    OdometryStepConfig createConfig(const Variant &variant) {
        OdometryStepConfig config;
        config.isMidpointSteeringAngleEnabled = variant.isMidpointSteeringAngleEnabled;
        config.moduleSlipRejectionSpeedMetersPerSecond = variant.moduleSlipRejectionSpeedMetersPerSecond;
        return config;
    }

    Columns toColumns(const OdometryStep &step) {
        return {step.startTimeSeconds, step.endTimeSeconds, step.motion.x(), step.motion.y(), step.motion.rotation().yaw(),
                step.standardDeviations.x, step.standardDeviations.yaw, step.wheelYawChangeRadians, step.kinematicResidualMeters,
                step.isCollisionDetected ? 1.0 : 0.0, step.isGyroJump ? 1.0 : 0.0, step.gyroYawChangeRadians};
    }

    int64_t toBits(double value) {
        int64_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        return bits;
    }

    /** @return how many doubles lie between the two values, which is their difference in units in the last place */
    long long countUnitsInTheLastPlace(double first, double second) {
        if (std::signbit(first) != std::signbit(second))
            return first == second ? 0 : std::llabs(toBits(std::abs(first))) + std::llabs(toBits(std::abs(second)));
        return std::llabs(toBits(first) - toBits(second));
    }

    /** @return how many of the steps, built again from their own raw readings with the same config, are not the same to the last bit */
    long long countStepsRebuiltDifferently(SwerveOdometryStepBuilder &builder, const std::vector<OdometryStep> &steps) {
        long long count = 0;
        for (const OdometryStep &step : steps) {
            OdometryStep rebuilt = step;
            const Columns before = toColumns(step);
            if (!builder.rebuildStep(rebuilt) || std::memcmp(before.data(), toColumns(rebuilt).data(), sizeof(Columns)) != 0)
                count++;
        }
        return count;
    }

    Comparison compare(const std::vector<OdometryStep> &steps, const std::vector<Columns> &referenceSteps) {
        Comparison comparison;
        comparison.stepCount = static_cast<long long>(steps.size());
        comparison.referenceStepCount = static_cast<long long>(referenceSteps.size());
        const size_t comparedCount = std::min(steps.size(), referenceSteps.size());
        for (size_t stepIndex = 0; stepIndex < comparedCount; stepIndex++) {
            const Columns values = toColumns(steps[stepIndex]);
            for (size_t i = 0; i < COLUMN_COUNT; i++) {
                const double reference = referenceSteps[stepIndex][i];
                ColumnDifference &column = comparison.columns[i];
                column.largestAbsolute = std::max(column.largestAbsolute, std::abs(values[i] - reference));
                if (i == YAW_COLUMN || toBits(values[i]) == toBits(reference))
                    continue;
                column.differentBitsCount++;
                column.largestUnitsInTheLastPlace = std::max(column.largestUnitsInTheLastPlace, countUnitsInTheLastPlace(values[i], reference));
            }
        }
        return comparison;
    }

    void print(const std::string &logName, const Variant &variant, const Comparison &comparison) {
        std::printf("%s,%s,%lld,%lld,%lld", logName.c_str(), variant.name, comparison.stepCount, comparison.referenceStepCount,
                    comparison.rebuiltDifferentlyCount);
        for (const ColumnDifference &column : comparison.columns)
            std::printf(",%lld,%.3g,%lld", column.differentBitsCount, column.largestAbsolute, column.largestUnitsInTheLastPlace);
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
    if (argumentCount < 3) {
        std::fprintf(stderr, "gtsamlocalizer_swerve_odometry_parity <jobs file> <reference folder> [timing repetitions]\n");
        return 2;
    }
    const std::string referenceFolder = arguments[2];
    const int timingRepetitions = argumentCount > 3 ? std::atoi(arguments[3]) : 0;
    const size_t variantCount = std::size(VARIANTS);

    std::printf("log,variant,steps,java_steps,rebuilt_differently");
    for (const char *name : COLUMN_NAMES)
        std::printf(",%s_different_bits,%s_largest_difference,%s_largest_units_in_the_last_place", name, name, name);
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
            SwerveOdometryStepBuilder builder(moduleLocations, config);
            std::vector<OdometryStep> steps;
            for (const std::vector<SwerveOdometrySample> &loop : loops)
                builder.addSamples(loop, steps);
            Comparison comparison = compare(steps, readReferenceSteps(referenceFolder + "/" + logName + "/steps-" + VARIANTS[i].name + ".bin"));
            comparison.rebuiltDifferentlyCount = countStepsRebuiltDifferently(builder, steps);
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
