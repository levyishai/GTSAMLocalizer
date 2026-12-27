package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.TestBatches;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import edu.wpi.first.networktables.NetworkTableInstance;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.CompletableFuture;
import java.util.function.BooleanSupplier;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The coprocessor runner against the real coprocessor program, run on this computer and connected over NetworkTables, as a robot and a
 * coprocessor would be. Skipped when the program was not built (-PcoprocessorProgram=<path>).
 */
class GTSAMCoprocessorRunnerTest {
    private static final int PORT = 58110;
    private static final long WAIT_TIMEOUT_MILLISECONDS = 20_000;

    private static void waitUntil(BooleanSupplier condition, String what) throws InterruptedException {
        final long deadlineMillis = System.currentTimeMillis() + WAIT_TIMEOUT_MILLISECONDS;
        while (!condition.getAsBoolean()) {
            if (System.currentTimeMillis() > deadlineMillis)
                throw new AssertionError(what + " did not happen in time");
            Thread.sleep(2);
        }
    }

    private static Path findProgram() {
        final String program = System.getProperty("gtsamlocalizer.coprocessorProgram");
        Assumptions.assumeTrue(program != null && Files.isRegularFile(Path.of(program)), "the coprocessor program was not built");
        return Path.of(program);
    }

    private static Process startProgram(Path program, Path log) throws IOException {
        return new ProcessBuilder(program.toString(), "--server", "127.0.0.1", "--port", String.valueOf(PORT), "--name", "test")
                .redirectErrorStream(true).redirectOutput(ProcessBuilder.Redirect.appendTo(log.toFile())).start();
    }

    private static NetworkTableInstance startRobotServer(Path folder) {
        final NetworkTableInstance robot = NetworkTableInstance.create();
        robot.startServer(folder.resolve("networktables.json").toString(), "127.0.0.1", PORT + 1, PORT);
        return robot;
    }

    private static <T> T await(GTSAMCoprocessorRunner runner, CompletableFuture<T> future) throws InterruptedException {
        waitUntil(() -> {
            runner.getStatus();
            return future.isDone();
        }, "the answer");
        return future.join();
    }

    private static boolean hasCycle(GTSAMCoprocessorRunner runner, long cycleID) {
        final GTSAMLocalizerResult result = runner.getStatus().latestResult();
        return result != null && result.cycleID() == cycleID;
    }

    /**
     * The program runs the same localizer on the same batches, in order, so its results are the inline runner's byte for byte, and so are
     * its answers to the exports.
     */
    @Test
    void theCoprocessorGivesTheInlineRunnersResults(@TempDir Path folder) throws Exception {
        final Path program = findProgram();
        final NetworkTableInstance robot = startRobotServer(folder);
        final Process process = startProgram(program, folder.resolve("program.log"));
        try (GTSAMInlineRunner inlineRunner = new GTSAMInlineRunner();
             GTSAMCoprocessorRunner coprocessorRunner = new GTSAMCoprocessorRunner(robot, "test", 10, 1000, System::nanoTime)) {
            waitUntil(() -> robot.getConnections().length > 0, "the program's connection");
            inlineRunner.start(new GTSAMLocalizerConfig(), "");
            coprocessorRunner.start(new GTSAMLocalizerConfig(), "");
            for (long cycle = 1; cycle <= 60; cycle++) {
                inlineRunner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
                coprocessorRunner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
            }
            robot.flush();
            waitUntil(() -> hasCycle(coprocessorRunner, 60), "the last result");

            final RunnerStatus status = coprocessorRunner.getStatus();
            assertArrayEquals(inlineRunner.getStatus().latestResultMessage(), status.latestResultMessage());
            assertEquals(FaultCode.NONE, status.faultCode(), status.faultMessage());
            assertFalse(status.isStalled());
            assertEquals(0, status.queueDepth());
            assertTrue(status.maximumSolveTimeSeconds() > 0, "the round trips are timed");
            assertEquals(inlineRunner.exportMap().join(), await(coprocessorRunner, coprocessorRunner.exportMap()));
            assertEquals(inlineRunner.exportCalibrationJson().join(), await(coprocessorRunner, coprocessorRunner.exportCalibrationJson()));
            assertEquals(inlineRunner.getWarnings().join(), await(coprocessorRunner, coprocessorRunner.getWarnings()));
            assertEquals(inlineRunner.createEstimationReport().join() != null,
                    await(coprocessorRunner, coprocessorRunner.createEstimationReport()) != null);
        } finally {
            process.destroyForcibly().waitFor();
            robot.close();
        }
    }

    /**
     * While the program is gone, results stop and the status reports a stall; once it is back, it has lost the localizer's history, so the
     * status reports a fault, which the fallback policy answers with a restart; after it, results come again.
     */
    @Test
    void aRestartedCoprocessorIsAFaultThatARestartClears(@TempDir Path folder) throws Exception {
        final Path program = findProgram();
        final Path log = folder.resolve("program.log");
        final NetworkTableInstance robot = startRobotServer(folder);
        Process process = startProgram(program, log);
        try (GTSAMCoprocessorRunner runner = new GTSAMCoprocessorRunner(robot, "test", 0.5, 1000, System::nanoTime)) {
            waitUntil(() -> robot.getConnections().length > 0, "the program's connection");
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.submit(TestBatches.createDrivingBatch(1, 1, true));
            robot.flush();
            waitUntil(() -> hasCycle(runner, 1), "the first result");

            process.destroyForcibly().waitFor();
            runner.submit(TestBatches.createDrivingBatch(2, 1, true));
            robot.flush();
            waitUntil(() -> runner.getStatus().isStalled(), "the stall");

            process = startProgram(program, log);
            waitUntil(() -> runner.getStatus().faultCode() == FaultCode.NATIVE_CALL_FAILED, "the restart's fault");
            final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy();
            assertTrue(policy.update(true, runner.getStatus()).shouldRestart(), "the policy asks for a restart");

            runner.start(new GTSAMLocalizerConfig(), "");
            runner.submit(TestBatches.createDrivingBatch(1, 1, true));
            robot.flush();
            waitUntil(() -> hasCycle(runner, 1), "a result after the restart");
            assertEquals(FaultCode.NONE, runner.getStatus().faultCode());
        } finally {
            process.destroyForcibly().waitFor();
            robot.close();
        }
    }
}
