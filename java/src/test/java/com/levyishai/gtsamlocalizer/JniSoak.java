/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner;
import com.sun.management.OperatingSystemMXBean;

import java.lang.management.ManagementFactory;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * A soak of the JNI path, run by hand (gradlew jniSoak): rounds of creating a localizer, replaying the native tests' simulator run with live
 * learning through it, exporting, and closing it, alternating the synchronous localizer and the threaded runner. It prints the process's
 * committed memory, which includes native allocations, after each round: it must stop growing after the first rounds.
 */
public final class JniSoak {
    private static final long BYTES_PER_MEGABYTE = 1024 * 1024;

    private JniSoak() {
    }

    public static void main(String[] arguments) throws Exception {
        final int roundCount = arguments.length > 0 ? Integer.parseInt(arguments[0]) : 100;
        final List<byte[]> messages = TestFiles.readBatchFileMessages(TestFiles.getTestOutputPath("simulator-run.batches"));
        final OperatingSystemMXBean system = ManagementFactory.getPlatformMXBean(OperatingSystemMXBean.class);
        for (int round = 1; round <= roundCount; round++) {
            if (round % 2 == 1)
                runSynchronousRound(messages);
            else
                runThreadedRound(messages);
            System.gc();
            System.out.printf("round %d: committed %d MB, Java heap used %d MB%n", round, system.getCommittedVirtualMemorySize() / BYTES_PER_MEGABYTE,
                    (Runtime.getRuntime().totalMemory() - Runtime.getRuntime().freeMemory()) / BYTES_PER_MEGABYTE);
        }
    }

    private static void runSynchronousRound(List<byte[]> messages) {
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(messages.get(0), messages.get(1))) {
            for (int i = 2; i < messages.size(); i++)
                localizer.processMessage(messages.get(i));
            localizer.exportMap();
            localizer.exportLayoutJson();
            localizer.exportCalibrationJson();
            localizer.createEstimationReport();
            localizer.getWarnings();
        }
    }

    /**
     * The threaded runner gets the same run as Java batches would arrive: it replays the messages through a synchronous localizer of its own
     * here, since the runner takes GTSAMCycleBatch objects, so this round checks the runner's thread, queue and futures around one more localizer.
     */
    private static void runThreadedRound(List<byte[]> messages) throws Exception {
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(10, 1000, 2000, System::nanoTime)) {
            runner.start(new com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig(), "");
            for (long cycle = 1; cycle <= messages.size() - 2; cycle++)
                runner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
            runner.exportMap().get(10, TimeUnit.SECONDS);
            runner.createEstimationReport().get(10, TimeUnit.SECONDS);
        }
        runSynchronousRound(messages);
    }
}
