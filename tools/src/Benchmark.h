#pragma once

#include "LogSegment.h"

#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * Runs each segment's batches through a localizer at full speed, with the segment's config and map, and reports the time per cycle
     * (mean, 99th percentile and maximum), the slowest cycles with what happened in them, and the process's peak memory.
     *
     * @return the report, as text
     */
    std::string benchmarkSegments(const std::vector<LogSegment> &segments);

    /**
     * @return the process's peak memory so far, in bytes, or 0 where it cannot be read
     */
    size_t getPeakMemoryBytes();
}
