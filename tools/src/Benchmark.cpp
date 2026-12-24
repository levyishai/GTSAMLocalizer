#include "Benchmark.h"

#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/MapFile.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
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
        /** A cycle as the benchmark saw it: how long it took and what happened in it. */
        struct CycleTiming {
            size_t index = 0;
            double cycleTimeSeconds = 0;
            double solveSeconds = 0;
            size_t frameCount = 0;
            size_t acceptedFrameCount = 0;
            size_t reinitCount = 0;
            bool hasEstimationReport = false;
            uint64_t variableCount = 0;
        };

        std::string formatMilliseconds(double seconds) {
            char text[32];
            std::snprintf(text, sizeof(text), "%.3f ms", seconds * 1000);
            return text;
        }

        void benchmarkSegment(const LogSegment &segment, std::ostringstream &out) {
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
                timing.variableCount = result.variableCount;
                timings.push_back(timing);
            }
            if (localizer.isFaulted())
                out << "  the localizer faulted: " << localizer.getFaultMessage() << "\n";
            if (timings.empty()) {
                out << "  no batches\n";
                return;
            }

            std::vector<double> seconds;
            for (const CycleTiming &timing : timings)
                seconds.push_back(timing.solveSeconds);
            std::vector<double> sortedSeconds = seconds;
            std::sort(sortedSeconds.begin(), sortedSeconds.end());
            const double totalSeconds = std::accumulate(seconds.begin(), seconds.end(), 0.0);
            const size_t p99Index = std::min(sortedSeconds.size() - 1, static_cast<size_t>(0.99 * static_cast<double>(sortedSeconds.size())));
            out << "  " << timings.size() << " cycles in " << formatMilliseconds(totalSeconds) << ": mean "
                << formatMilliseconds(totalSeconds / static_cast<double>(timings.size())) << ", p99 " << formatMilliseconds(sortedSeconds[p99Index])
                << ", max " << formatMilliseconds(sortedSeconds.back()) << "\n";

            std::vector<CycleTiming> slowest = timings;
            std::sort(slowest.begin(), slowest.end(), [](const CycleTiming &first, const CycleTiming &second) {
                return first.solveSeconds > second.solveSeconds || (first.solveSeconds == second.solveSeconds && first.index < second.index);
            });
            slowest.resize(std::min<size_t>(10, slowest.size()));
            out << "  slowest cycles:\n";
            for (const CycleTiming &timing : slowest) {
                char line[256];
                std::snprintf(line, sizeof(line), "    cycle %zu at %.3f s: %s, %zu frames (%zu accepted), %llu variables%s%s\n", timing.index,
                              timing.cycleTimeSeconds, formatMilliseconds(timing.solveSeconds).c_str(), timing.frameCount,
                              timing.acceptedFrameCount, static_cast<unsigned long long>(timing.variableCount),
                              timing.reinitCount > 0 ? ", a reinitialization" : "",
                              timing.hasEstimationReport ? ", an estimation report" : "");
                out << line;
            }
        }
    }

    std::string benchmarkSegments(const std::vector<LogSegment> &segments) {
        std::ostringstream out;
        for (const LogSegment &segment : segments) {
            out << segment.name << "\n";
            benchmarkSegment(segment, out);
            char memory[64];
            std::snprintf(memory, sizeof(memory), "  peak memory of the process so far: %.1f MB\n", static_cast<double>(getPeakMemoryBytes()) / 1e6);
            out << memory << "\n";
        }
        return out.str();
    }

    size_t getPeakMemoryBytes() {
#ifdef _WIN32
        PROCESS_MEMORY_COUNTERS counters;
        if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)))
            return counters.PeakWorkingSetSize;
        return 0;
#else
        rusage usage{};
        if (getrusage(RUSAGE_SELF, &usage) == 0)
            return static_cast<size_t>(usage.ru_maxrss) * 1024;
        return 0;
#endif
    }
}
