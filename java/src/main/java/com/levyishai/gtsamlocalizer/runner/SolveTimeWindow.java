/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
    /** The statistics of the times so far, or null when they are not up to date. */
    private Statistics statistics = new Statistics(0, 0, 0);

    void add(double seconds) {
        recentTimesSeconds[(int) (count % SIZE)] = seconds;
        count++;
        statistics = null;
    }

    /**
     * @return the statistics of the times in the window, all zero while it is empty
     */
    Statistics getStatistics() {
        if (statistics == null)
            statistics = calculateStatistics();
        return statistics;
    }

    private Statistics calculateStatistics() {
        final int size = (int) Math.min(count, SIZE);
        final double[] timesSeconds = Arrays.copyOf(recentTimesSeconds, size);
        Arrays.sort(timesSeconds);
        final double meanSeconds = Arrays.stream(timesSeconds).sum() / size;
        final double p99Seconds = timesSeconds[(int) Math.ceil(0.99 * size) - 1];
        return new Statistics(meanSeconds, p99Seconds, timesSeconds[size - 1]);
    }

    record Statistics(double meanSeconds, double p99Seconds, double maximumSeconds) {
    }
}
