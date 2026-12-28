/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "Benchmark.h"

#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/MapFile.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <numeric>
#include <sstream>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#endif

namespace gtsamlocalizer::tools {
    namespace {
        /** A spike is a cycle that takes more than this many times the median. */
        constexpr double SPIKE_MEDIAN_FACTOR = 2;
        /** A cycle with more than this many times the mean frame count counts as one with many frames. */
        constexpr double MANY_FRAMES_FACTOR = 2;

        /** A cycle as the benchmark saw it: how long it took and what happened in it. */
        struct CycleTiming {
            size_t index = 0;
            double cycleTimeSeconds = 0;
            double solveSeconds = 0;
            size_t frameCount = 0;
            size_t acceptedFrameCount = 0;
            size_t reinitCount = 0;
            bool hasEstimationReport = false;
            /** Whether the pose covariance was computed again in the cycle (its age went down). */
            bool hasNewCovariance = false;
            uint64_t variableCount = 0;
        };

        std::string formatMilliseconds(double seconds) {
            char text[32];
            std::snprintf(text, sizeof(text), "%.3f ms", seconds * 1000);
            return text;
        }

        /**
         * @return what most likely made a cycle slow: the first of a reinitialization, a covariance, an estimation report and many frames
         * that happened in it, or the smoother's own work (a relinearization, or a large update)
         */
        std::string findCause(const CycleTiming &timing, double meanFrameCount) {
            if (timing.reinitCount > 0)
                return "a reinitialization";
            if (timing.hasNewCovariance)
                return "a covariance";
            if (timing.hasEstimationReport)
                return "an estimation report";
            if (static_cast<double>(timing.frameCount) > MANY_FRAMES_FACTOR * std::max(1.0, meanFrameCount))
                return "many frames";
            return "the smoother's own work (a relinearization, or a large update)";
        }

        /**
         * @return the segment's timings, with what it printed added to the report
         */
        std::vector<CycleTiming> benchmarkSegment(const LogSegment &segment, std::ostringstream &out, bool &hasFault) {
            std::optional<MapState> map;
            if (!segment.mapText.empty()) {
                std::string mapError;
                map = MapFile::parse(segment.mapText, mapError);
                if (!map.has_value())
                    out << "  its map cannot be read (" << mapError << "), so it runs without it\n";
            }
            Localizer localizer(segment.config, map);
            std::vector<CycleTiming> timings;
            timings.reserve(segment.batches.size());
            double previousCovarianceAgeSeconds = INFINITY;
            for (size_t index = 0; index < segment.batches.size(); index++) {
                const CycleBatch &batch = segment.batches[index];
                const auto start = std::chrono::steady_clock::now();
                const CycleResult result = localizer.process(batch);
                const auto end = std::chrono::steady_clock::now();

                CycleTiming timing;
                timing.index = index;
                timing.cycleTimeSeconds = batch.cycleTimeSeconds;
                timing.solveSeconds = std::chrono::duration<double>(end - start).count();
                timing.frameCount = batch.tagFrames.size();
                timing.acceptedFrameCount = static_cast<size_t>(std::count_if(result.frameReports.begin(), result.frameReports.end(),
                                                                              [](const FrameReport &report) {
                                                                                  return report.decision == FrameDecision::ACCEPTED;
                                                                              }));
                timing.reinitCount = result.reinitEvents.size();
                timing.hasEstimationReport = result.estimationReport.has_value();
                timing.hasNewCovariance = result.hasCovariance && result.covarianceAgeSeconds < previousCovarianceAgeSeconds - 1e-9;
                previousCovarianceAgeSeconds = result.hasCovariance ? result.covarianceAgeSeconds : INFINITY;
                timing.variableCount = result.variableCount;
                timings.push_back(timing);
            }
            if (localizer.isFaulted()) {
                hasFault = true;
                out << "  FAULTED: " << localizer.getFaultMessage() << "; the timings after the fault are of a localizer that stopped working\n";
            }
            if (timings.empty()) {
                out << "  no batches\n";
                return timings;
            }

            std::vector<double> sortedSeconds;
            for (const CycleTiming &timing : timings)
                sortedSeconds.push_back(timing.solveSeconds);
            std::sort(sortedSeconds.begin(), sortedSeconds.end());
            const double totalSeconds = std::accumulate(sortedSeconds.begin(), sortedSeconds.end(), 0.0);
            out << "  " << timings.size() << " cycles in " << formatMilliseconds(totalSeconds) << ": mean "
                << formatMilliseconds(totalSeconds / static_cast<double>(timings.size())) << ", p99 "
                << formatMilliseconds(findPercentile(sortedSeconds, 0.99)) << ", max " << formatMilliseconds(sortedSeconds.back()) << "\n";

            const double medianSeconds = findPercentile(sortedSeconds, 0.5);
            double frameSum = 0;
            for (const CycleTiming &timing : timings)
                frameSum += static_cast<double>(timing.frameCount);
            const double meanFrameCount = frameSum / static_cast<double>(timings.size());
            std::map<std::string, std::pair<size_t, double>> spikesByCause;
            for (const CycleTiming &timing : timings) {
                if (!(timing.solveSeconds > SPIKE_MEDIAN_FACTOR * medianSeconds))
                    continue;
                auto &[count, seconds] = spikesByCause[findCause(timing, meanFrameCount)];
                count++;
                seconds += timing.solveSeconds;
            }
            out << "  spikes (over " << SPIKE_MEDIAN_FACTOR << " times the median, " << formatMilliseconds(medianSeconds) << "), by what happened in them:";
            if (spikesByCause.empty())
                out << " none";
            out << "\n";
            for (const auto &[cause, spikes] : spikesByCause)
                out << "    " << cause << ": " << spikes.first << " cycles, mean "
                    << formatMilliseconds(spikes.second / static_cast<double>(spikes.first)) << "\n";

            std::vector<CycleTiming> slowest = timings;
            std::sort(slowest.begin(), slowest.end(), [](const CycleTiming &first, const CycleTiming &second) {
                return first.solveSeconds > second.solveSeconds || (first.solveSeconds == second.solveSeconds && first.index < second.index);
            });
            slowest.resize(std::min<size_t>(10, slowest.size()));
            out << "  slowest cycles:\n";
            for (const CycleTiming &timing : slowest) {
                char line[256];
                std::snprintf(line, sizeof(line), "    cycle %zu at %.3f s: %s, %zu frames (%zu accepted), %llu variables%s%s%s\n", timing.index,
                              timing.cycleTimeSeconds, formatMilliseconds(timing.solveSeconds).c_str(), timing.frameCount,
                              timing.acceptedFrameCount, static_cast<unsigned long long>(timing.variableCount),
                              timing.reinitCount > 0 ? ", a reinitialization" : "", timing.hasNewCovariance ? ", a covariance" : "",
                              timing.hasEstimationReport ? ", an estimation report" : "");
                out << line;
            }
            return timings;
        }
    }

    BenchmarkResult benchmarkSegments(const std::vector<LogSegment> &segments) {
        BenchmarkResult result;
        std::ostringstream out;
        std::vector<double> allSeconds;
        for (const LogSegment &segment : segments) {
            out << segment.name << "\n";
            for (const CycleTiming &timing : benchmarkSegment(segment, out, result.hasFault))
                allSeconds.push_back(timing.solveSeconds);
            char memory[64];
            std::snprintf(memory, sizeof(memory), "  peak memory of the process so far: %.1f MB\n", static_cast<double>(getPeakMemoryBytes()) / 1e6);
            out << memory << "\n";
        }
        std::sort(allSeconds.begin(), allSeconds.end());
        result.cycleCount = allSeconds.size();
        if (!allSeconds.empty()) {
            result.meanSeconds = std::accumulate(allSeconds.begin(), allSeconds.end(), 0.0) / static_cast<double>(allSeconds.size());
            result.p99Seconds = findPercentile(allSeconds, 0.99);
            result.maximumSeconds = allSeconds.back();
        }
        result.report = out.str();
        return result;
    }

    double findPercentile(const std::vector<double> &sortedValues, double fraction) {
        if (sortedValues.empty())
            return NAN;
        // Less a hair, so a product that rounding puts just above a whole number does not take the next rank.
        const double rank = std::ceil(fraction * static_cast<double>(sortedValues.size()) - 1e-9);
        const size_t index = static_cast<size_t>(std::clamp(rank, 1.0, static_cast<double>(sortedValues.size()))) - 1;
        return sortedValues[index];
    }

    size_t getPeakMemoryBytes() {
#ifdef _WIN32
        PROCESS_MEMORY_COUNTERS counters;
        if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)))
            return counters.PeakWorkingSetSize;
        return 0;
#else
        rusage usage{};
        if (getrusage(RUSAGE_SELF, &usage) == 0) {
#if defined(__APPLE__)
            return static_cast<size_t>(usage.ru_maxrss);
#else
            return static_cast<size_t>(usage.ru_maxrss) * 1024;
#endif
        }
        return 0;
#endif
    }
}
