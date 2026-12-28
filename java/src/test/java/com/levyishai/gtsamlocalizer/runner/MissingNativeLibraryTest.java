/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * A missing native library must give a fault in the status, never an exception or a crash. A JVM loads a native library once, so this
 * runs in a JVM of its own, whose library path holds no native library.
 */
class MissingNativeLibraryTest {
    /**
     * Run in the other JVM: starts a runner, submits a batch, and prints the fault code.
     */
    public static void main(String[] arguments) {
        try (GTSAMInlineRunner runner = new GTSAMInlineRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.submit(com.levyishai.gtsamlocalizer.TestBatches.createDrivingBatch(1, 1));
            System.out.print(runner.getStatus().faultCode().name());
        }
    }

    @Test
    void missingLibraryIsAFaultNotACrash(@TempDir Path emptyFolder) throws IOException, InterruptedException {
        final Process process = new ProcessBuilder(Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "-Djava.library.path=" + emptyFolder, "-cp", System.getProperty("java.class.path"), MissingNativeLibraryTest.class.getName())
                .redirectErrorStream(true)
                .start();
        assertTrue(process.waitFor(60, TimeUnit.SECONDS));
        final String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);

        assertEquals(0, process.exitValue(), output);
        assertEquals(FaultCode.NATIVE_LIBRARY_UNAVAILABLE.name(), output.trim());
    }
}
