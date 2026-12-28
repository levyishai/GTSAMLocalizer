/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "LogSegment.h"

#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** A benchmark of segments with one setting. */
    struct BenchmarkResult {
        std::string report;
        /** Whether a localizer faulted, which makes its timings those of a localizer that stopped working. */
        bool hasFault = false;
        /** Over every cycle of every segment. */
        size_t cycleCount = 0;
        double meanSeconds = 0;
        double p99Seconds = 0;
        double maximumSeconds = 0;
    };

    /**
     * Runs each segment's batches through a localizer at full speed, with the segment's config and map, and reports the time per cycle
     * (mean, 99th percentile and maximum), the spikes (cycles over twice the median) by what happened in them, the slowest cycles, and the
     * process's peak memory.
     */
    BenchmarkResult benchmarkSegments(const std::vector<LogSegment> &segments);

    /**
     * @return the value at a fraction of the sorted values, by the nearest rank: the smallest value with at least that fraction of the
     * values at or below it
     */
    double findPercentile(const std::vector<double> &sortedValues, double fraction);

    /**
     * @return the process's peak memory so far, in bytes, or 0 where it cannot be read
     */
    size_t getPeakMemoryBytes();
}
