package com.levyishai.gtsamlocalizer.runner;

import java.util.Arrays;

/**
 * The times the most recent solves took, for the statistics in a {@link RunnerStatus}. It is not thread-safe.
 */
final class SolveTimeWindow {
    /** How many recent solves the statistics cover: 5 seconds of a 50 Hz loop. */
    static final int SIZE = 250;

    private final double[] recentTimesSeconds = new double[SIZE];
    private long count = 0;

    void add(double seconds) {
        recentTimesSeconds[(int) (count % SIZE)] = seconds;
        count++;
    }

    /**
     * @return the statistics of the times in the window, all zero while it is empty
     */
    Statistics createStatistics() {
        final int size = (int) Math.min(count, SIZE);
        if (size == 0)
            return new Statistics(0, 0, 0);
        final double[] timesSeconds = Arrays.copyOf(recentTimesSeconds, size);
        Arrays.sort(timesSeconds);
        final double meanSeconds = Arrays.stream(timesSeconds).sum() / size;
        final double p99Seconds = timesSeconds[(int) Math.ceil(0.99 * size) - 1];
        return new Statistics(meanSeconds, p99Seconds, timesSeconds[size - 1]);
    }

    record Statistics(double meanSeconds, double p99Seconds, double maximumSeconds) {
    }
}
