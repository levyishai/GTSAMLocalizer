package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.ResultBits;
import com.levyishai.gtsamlocalizer.TestBatches;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import edu.wpi.first.networktables.NetworkTableInstance;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.net.ServerSocket;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.CompletableFuture;
import java.util.function.BooleanSupplier;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The coprocessor runner against the real coprocessor program, run on this computer and connected over NetworkTables, as a robot and a
 * coprocessor would be. The program's path comes from -PcoprocessorProgram=&lt;path&gt;; without it the tests are skipped, or fail when
 * -PrequireCoprocessorProgram says the program must be there, as CI does. {@link GTSAMCoprocessorRunnerTest} tests the runner's logic
 * without the program.
 */
class GTSAMCoprocessorProgramTest {
    private static final String NAME = "test";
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
        final boolean isProgramThere = program != null && Files.isRegularFile(Path.of(program));
        if (Boolean.getBoolean("gtsamlocalizer.requireCoprocessorProgram"))
            assertTrue(isProgramThere, "The coprocessor program is required and is not at " + program);
        Assumptions.assumeTrue(isProgramThere, "the coprocessor program was not built");
        return Path.of(program);
    }

    /**
     * @return a port nothing listens on now, so tests that run one after another, or beside other programs, do not meet on one port
     */
    private static int findFreePort() throws IOException {
        try (ServerSocket socket = new ServerSocket(0)) {
            return socket.getLocalPort();
        }
    }

    private static Process startProgram(Path program, int port, Path log) throws IOException {
        return new ProcessBuilder(program.toString(), "--server", "127.0.0.1", "--port", String.valueOf(port), "--name", NAME,
                "--allow-fault-injection").redirectErrorStream(true).redirectOutput(ProcessBuilder.Redirect.appendTo(log.toFile())).start();
    }

    private static boolean hasLostSession(GTSAMCoprocessorRunner runner) {
        return runner.getStatus().faultCode() == FaultCode.NATIVE_CALL_FAILED;
    }

    private static NetworkTableInstance startRobotServer(Path folder, int port) throws IOException {
        final NetworkTableInstance robot = NetworkTableInstance.create();
        robot.startServer(folder.resolve("networktables.json").toString(), "127.0.0.1", findFreePort(), port);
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
     * The program runs the same localizer on the same batches, in order, so its results are the inline runner's bit for bit, and so are
     * its answers to the exports. A fault injected into it comes back as a faulted result, as with the other runners.
     */
    @Test
    void theCoprocessorGivesTheInlineRunnersResults(@TempDir Path folder) throws Exception {
        final Path program = findProgram();
        final int port = findFreePort();
        final NetworkTableInstance robot = startRobotServer(folder, port);
        final Process process = startProgram(program, port, folder.resolve("program.log"));
        try (GTSAMInlineRunner inlineRunner = new GTSAMInlineRunner();
             GTSAMCoprocessorRunner coprocessorRunner = new GTSAMCoprocessorRunner(robot, NAME, 10, 1000, System::nanoTime)) {
            inlineRunner.start(new GTSAMLocalizerConfig(), "");
            coprocessorRunner.start(new GTSAMLocalizerConfig(), "");
            for (long cycle = 1; cycle <= 60; cycle++) {
                inlineRunner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
                coprocessorRunner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
            }
            waitUntil(() -> hasCycle(coprocessorRunner, 60), "the last result");

            final RunnerStatus status = coprocessorRunner.getStatus();
            ResultBits.assertSameBits(inlineRunner.getStatus().latestResult(), status.latestResult(), "the newest result");
            assertEquals(FaultCode.NONE, status.faultCode(), status.faultMessage());
            assertFalse(status.isStalled());
            assertEquals(0, status.queueDepth());
            assertTrue(status.maximumSolveTimeSeconds() > 0, "the round trips are timed");
            assertEquals(inlineRunner.exportMap().join(), await(coprocessorRunner, coprocessorRunner.exportMap()));
            assertEquals(inlineRunner.exportLayoutJson().join(), await(coprocessorRunner, coprocessorRunner.exportLayoutJson()));
            assertEquals(inlineRunner.exportCalibrationJson().join(), await(coprocessorRunner, coprocessorRunner.exportCalibrationJson()));
            assertEquals(inlineRunner.getWarnings().join(), await(coprocessorRunner, coprocessorRunner.getWarnings()));
            assertEquals(inlineRunner.createEstimationReport().join(), await(coprocessorRunner, coprocessorRunner.createEstimationReport()));

            // Requests are answered in order, so once the warnings came back, the injection before them has been taken.
            coprocessorRunner.injectNativeFault();
            await(coprocessorRunner, coprocessorRunner.getWarnings());
            coprocessorRunner.submit(TestBatches.createDrivingBatch(61, 1));
            waitUntil(() -> hasCycle(coprocessorRunner, 61), "the result after the injected fault");
            assertTrue(coprocessorRunner.getStatus().latestResult().isFaulted());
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
        final int port = findFreePort();
        final NetworkTableInstance robot = startRobotServer(folder, port);
        Process process = startProgram(program, port, log);
        try (GTSAMCoprocessorRunner runner = new GTSAMCoprocessorRunner(robot, NAME, 0.5, 1000, System::nanoTime)) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.submit(TestBatches.createDrivingBatch(1, 1, true));
            waitUntil(() -> hasCycle(runner, 1), "the first result");

            process.destroyForcibly().waitFor();
            runner.submit(TestBatches.createDrivingBatch(2, 1, true));
            waitUntil(() -> runner.getStatus().isStalled(), "the stall");

            process = startProgram(program, port, log);
            waitUntil(() -> hasLostSession(runner), "the restart's fault");
            final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy();
            assertTrue(policy.update(true, runner.getStatus()).shouldRestart(), "the policy asks for a restart");

            runner.start(new GTSAMLocalizerConfig(), "");
            runner.submit(TestBatches.createDrivingBatch(1, 1, true));
            waitUntil(() -> hasCycle(runner, 1) && runner.getStatus().faultCode() == FaultCode.NONE, "a result after the restart");
            assertTrue(runner.getStatus().latestResult().hasPose(), "the new session's reset reached the program");
        } finally {
            process.destroyForcibly().waitFor();
            robot.close();
        }
    }

    /**
     * NetworkTables connects again about a second after a connection ended, and then sends only the newest batch, so the localizer lacks
     * the odometry in between, or a reset. The program keeps running with that localizer, so nothing but the skipped batches shows it. The
     * outage lasts until the batches are submitted, however long that takes, so nothing here depends on the computer's speed.
     */
    @Test
    void batchesLostWithTheConnectionAreAFaultThatARestartClears(@TempDir Path folder) throws Exception {
        final Path program = findProgram();
        final int port = findFreePort();
        final NetworkTableInstance robot = startRobotServer(folder, port);
        try (CuttableConnection connection = new CuttableConnection(port)) {
            final Process process = startProgram(program, connection.getPort(), folder.resolve("program.log"));
            try (GTSAMCoprocessorRunner runner = new GTSAMCoprocessorRunner(robot, NAME, 0.5, 1000, System::nanoTime)) {
                runner.start(new GTSAMLocalizerConfig(), "");
                runner.submit(TestBatches.createDrivingBatch(1, 1, true));
                waitUntil(() -> hasCycle(runner, 1), "the first result");

                connection.cut();
                for (long cycle = 2; cycle <= 150; cycle++)
                    runner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
                assertEquals(FaultCode.NONE, runner.getStatus().faultCode(), "while the connection is down, only a stall is reported");
                connection.restore();

                waitUntil(() -> hasLostSession(runner), "the lost batches' fault");
                final RunnerStatus status = runner.getStatus();
                assertEquals(148, status.droppedBatchCount(), "batches 2 to 149");
                assertTrue(new GTSAMFallbackPolicy().update(true, status).shouldRestart(), "the policy asks for a restart");

                runner.start(new GTSAMLocalizerConfig(), "");
                runner.submit(TestBatches.createDrivingBatch(1, 1, true));
                waitUntil(() -> hasCycle(runner, 1), "a result after the restart");
                assertEquals(FaultCode.NONE, runner.getStatus().faultCode());
                assertTrue(runner.getStatus().latestResult().hasPose(), "the new session's reset reached the program");
            } finally {
                process.destroyForcibly().waitFor();
            }
        } finally {
            robot.close();
        }
    }
}
