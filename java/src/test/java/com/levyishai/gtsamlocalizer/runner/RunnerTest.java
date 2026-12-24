package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMLocalizer;
import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.TagObservation;
import com.levyishai.gtsamlocalizer.TestBatches;
import com.levyishai.gtsamlocalizer.TestFiles;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.BooleanSupplier;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The inline and threaded runners, with the native localizer.
 */
class RunnerTest {
    private static final long WAIT_TIMEOUT_MILLISECONDS = 10_000;

    private static void waitUntil(BooleanSupplier condition) throws InterruptedException {
        final long deadlineMillis = System.currentTimeMillis() + WAIT_TIMEOUT_MILLISECONDS;
        while (!condition.getAsBoolean()) {
            if (System.currentTimeMillis() > deadlineMillis)
                throw new AssertionError("The condition did not become true in time");
            Thread.sleep(1);
        }
    }

    private static void waitForCycle(GTSAMLocalizerRunner runner, long cycleID) throws InterruptedException {
        waitUntil(() -> {
            final GTSAMLocalizerResult result = runner.getStatus().latestResult();
            return result != null && result.cycleID() == cycleID;
        });
    }

    /**
     * The solver thread solves every batch in order, so after the same batches its newest result is the inline runner's, byte for byte. The
     * batches arrive faster than a robot loop, so the backlog limit is raised, or the runner would rightly drop their frames.
     */
    @Test
    void threadedRunnerGivesTheInlineRunnersResults() throws InterruptedException {
        try (GTSAMInlineRunner inlineRunner = new GTSAMInlineRunner(); GTSAMAsyncRunner asyncRunner = new GTSAMAsyncRunner(10, 100, 200, System::nanoTime)) {
            inlineRunner.start(new GTSAMLocalizerConfig(), "");
            asyncRunner.start(new GTSAMLocalizerConfig(), "");
            for (long cycle = 1; cycle <= 50; cycle++) {
                inlineRunner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
                asyncRunner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
            }
            waitForCycle(asyncRunner, 50);

            assertArrayEquals(inlineRunner.getStatus().latestResultMessage(), asyncRunner.getStatus().latestResultMessage());
            assertEquals(TestBatches.START_X_METERS + 1.0, asyncRunner.getStatus().latestResult().fieldToRobot().getX(), 1e-3);
            assertEquals(FaultCode.NONE, asyncRunner.getStatus().faultCode());
        }
    }

    /**
     * A solver that fell behind gets the new batches without their tag frames, but with all their odometry, so the pose stays right.
     */
    @Test
    void backlogDropsVisionButNotOdometry() throws InterruptedException {
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(10, 2, 50, System::nanoTime)) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.injectSolverDelay(0.3);
            final List<SubmitReport> reports = new ArrayList<>();
            for (long cycle = 1; cycle <= 5; cycle++)
                reports.add(runner.submit(TestBatches.createDrivingBatch(cycle, 1, true)));
            waitForCycle(runner, 5);

            assertFalse(reports.get(0).wasVisionDropped());
            assertTrue(reports.get(4).wasVisionDropped());
            assertFalse(reports.get(4).wasBatchDropped());
            assertTrue(runner.getStatus().droppedVisionCycleCount() >= 1);
            assertTrue(runner.getStatus().latestResult().frameReports().isEmpty());
            assertEquals(TestBatches.START_X_METERS + 0.1, runner.getStatus().latestResult().fieldToRobot().getX(), 1e-3);
        }
    }

    @Test
    void fullQueueDropsWholeBatchesAndReportsOverload() throws InterruptedException {
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(10, 2, 3, System::nanoTime)) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.injectSolverDelay(0.3);
            final List<SubmitReport> reports = new ArrayList<>();
            for (long cycle = 1; cycle <= 6; cycle++)
                reports.add(runner.submit(TestBatches.createDrivingBatch(cycle, 1)));

            assertTrue(reports.get(5).wasBatchDropped());
            assertTrue(runner.getStatus().isOverloaded());
            assertTrue(runner.getStatus().droppedBatchCount() >= 1);

            waitUntil(() -> runner.getStatus().queueDepth() == 0);
            runner.submit(TestBatches.createDrivingBatch(7, 1));
            assertFalse(runner.getStatus().isOverloaded());
        }
    }

    /**
     * Batches waiting longer than the stall limit make the runner report a stall, by the runner's clock, which the test controls.
     */
    @Test
    void waitingBatchesReportAStall() throws InterruptedException {
        final AtomicLong clockNanos = new AtomicLong();
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(0.2, 5, 50, clockNanos::get)) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.injectSolverDelay(0.5);
            runner.submit(TestBatches.createDrivingBatch(1, 1));

            assertFalse(runner.getStatus().isStalled());
            clockNanos.addAndGet(TimeUnit.MILLISECONDS.toNanos(300));
            assertTrue(runner.getStatus().isStalled());

            waitForCycle(runner, 1);
            assertFalse(runner.getStatus().isStalled());
        }
    }

    @Test
    void nativeFailureShowsAsAFaultResultAndARestartClearsIt() throws InterruptedException {
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.submit(TestBatches.createDrivingBatch(1, 1));
            runner.injectNativeFault();
            runner.submit(TestBatches.createDrivingBatch(2, 1));
            waitForCycle(runner, 2);
            assertTrue(runner.getStatus().latestResult().isFaulted());

            runner.start(new GTSAMLocalizerConfig(), "");
            waitUntil(() -> runner.getStatus().latestResult() == null);
            runner.submit(TestBatches.createDrivingBatch(1, 1));
            waitForCycle(runner, 1);
            assertFalse(runner.getStatus().latestResult().isFaulted());
        }
    }

    @Test
    void exportsRunOnTheSolverThread() throws Exception {
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.submit(TestBatches.createDrivingBatch(1, 1));

            assertTrue(runner.exportMap().get(WAIT_TIMEOUT_MILLISECONDS, TimeUnit.MILLISECONDS).startsWith("GTSAMLocalizer map"));
            assertNotNull(runner.createEstimationReport().get(WAIT_TIMEOUT_MILLISECONDS, TimeUnit.MILLISECONDS));
        }
    }

    /**
     * The batch file holds the config, the map and every batch processed, so the same localizer run on it again gives the same results.
     */
    @Test
    void batchFileReplaysToTheSameResults(@TempDir Path folder) {
        final Path path = folder.resolve("run.batches");
        final List<byte[]> resultMessages = new ArrayList<>();
        try (GTSAMInlineRunner runner = new GTSAMInlineRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.startWritingBatches(path);
            for (long cycle = 1; cycle <= 20; cycle++) {
                runner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
                resultMessages.add(runner.getStatus().latestResultMessage());
            }
            assertEquals("", runner.getStatus().batchFileError());
        }

        final List<byte[]> messages = TestFiles.readBatchFileMessages(path);
        assertEquals(22, messages.size());
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(messages.get(0), messages.get(1))) {
            for (int i = 2; i < messages.size(); i++)
                assertArrayEquals(resultMessages.get(i - 2), localizer.processMessage(messages.get(i)), "batch " + (i - 2));
        }
    }

    /**
     * A config or batch that cannot be encoded is robot code's mistake, and must show as a fault, never as an exception in the loop.
     */
    @Test
    void unencodableInputIsAFaultNotAnException() {
        final GTSAMLocalizerConfig badConfig = new GTSAMLocalizerConfig();
        final CameraConfig camera = new CameraConfig();
        camera.intrinsics = new double[8];
        badConfig.cameras.put(0, camera);
        final GTSAMCycleBatch badBatch = new GTSAMCycleBatch(1, 0.02);
        badBatch.addPoseCandidate(new PoseCandidate(0, 0, null, 0, 1));
        try (GTSAMAsyncRunner asyncRunner = new GTSAMAsyncRunner(); GTSAMInlineRunner inlineRunner = new GTSAMInlineRunner()) {
            for (GTSAMLocalizerRunner runner : List.of(asyncRunner, inlineRunner)) {
                runner.start(badConfig, "");
                assertEquals(FaultCode.UNEXPECTED_EXCEPTION, runner.getStatus().faultCode());

                runner.start(new GTSAMLocalizerConfig(), "");
                assertTrue(runner.submit(badBatch).wasBatchDropped());
                assertEquals(FaultCode.UNEXPECTED_EXCEPTION, runner.getStatus().faultCode());
            }
        }
    }

    @Test
    void closedRunnerDropsBatchesAndFailsExports() {
        final GTSAMAsyncRunner runner = new GTSAMAsyncRunner();
        runner.start(new GTSAMLocalizerConfig(), "");
        runner.close();

        assertTrue(runner.submit(TestBatches.createDrivingBatch(1, 1)).wasBatchDropped());
        assertTrue(runner.exportMap().isCompletedExceptionally());
        assertTrue(runner.createEstimationReport().isCompletedExceptionally());
        runner.close();
    }

    @Test
    void closedInlineRunnerDropsBatches() {
        final GTSAMInlineRunner runner = new GTSAMInlineRunner();
        runner.start(new GTSAMLocalizerConfig(), "");
        runner.close();

        assertTrue(runner.submit(TestBatches.createDrivingBatch(1, 1)).wasBatchDropped());
        runner.start(new GTSAMLocalizerConfig(), "");
        assertTrue(runner.submit(TestBatches.createDrivingBatch(2, 1)).wasBatchDropped());
        assertNull(runner.getStatus().latestResult());
        runner.close();
    }

    /**
     * A map that cannot be read is replaced by the config's tags, which robot code learns from the runner's warnings.
     */
    @Test
    void unreadableMapShowsInTheWarnings() throws Exception {
        try (GTSAMAsyncRunner asyncRunner = new GTSAMAsyncRunner(); GTSAMInlineRunner inlineRunner = new GTSAMInlineRunner()) {
            for (GTSAMLocalizerRunner runner : List.of(asyncRunner, inlineRunner)) {
                runner.start(new GTSAMLocalizerConfig(), "");
                assertTrue(runner.getWarnings().get(WAIT_TIMEOUT_MILLISECONDS, TimeUnit.MILLISECONDS).isEmpty());

                runner.start(new GTSAMLocalizerConfig(), "not a map");
                final List<String> warnings = runner.getWarnings().get(WAIT_TIMEOUT_MILLISECONDS, TimeUnit.MILLISECONDS);
                assertEquals(1, warnings.size());
                assertTrue(warnings.get(0).contains("could not be read"), warnings.get(0));
            }
        }
    }

    /**
     * Each batch goes into the batch file before it is processed, so a batch that makes the native code fail is in the file.
     */
    @Test
    void batchThatFailsIsInTheBatchFile(@TempDir Path folder) {
        final Path path = folder.resolve("failing.batches");
        try (GTSAMInlineRunner runner = new GTSAMInlineRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.startWritingBatches(path);
            runner.submit(TestBatches.createDrivingBatch(1, 1));
            runner.injectNativeFault();
            runner.submit(TestBatches.createDrivingBatch(2, 1));
            assertTrue(runner.getStatus().latestResult().isFaulted());

            assertEquals(4, TestFiles.readBatchFileMessages(path).size());
        }
    }

    @Test
    void inlineRunnerHasNoResultBeforeItsFirstBatch() {
        try (GTSAMInlineRunner runner = new GTSAMInlineRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");

            assertNull(runner.getStatus().latestResult());
            assertEquals(FaultCode.NONE, runner.getStatus().faultCode());
        }
    }

    @Test
    void invalidConfigDoesNotTriggerFallbackRestarts() {
        final GTSAMLocalizerConfig badConfig = new GTSAMLocalizerConfig();
        final CameraConfig camera = new CameraConfig();
        camera.intrinsics[0] = 0; // invalid fx=0
        badConfig.cameras.put(0, camera);
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy();
        try (GTSAMInlineRunner runner = new GTSAMInlineRunner()) {
            runner.start(badConfig, "");
            for (long cycle = 1; cycle <= 5; cycle++) {
                runner.submit(TestBatches.createDrivingBatch(cycle, 1));
                final FallbackDecision decision = policy.update(true, runner.getStatus());
                assertFalse(decision.shouldRestart());
            }
            assertEquals(FaultCode.CREATE_FAILED, runner.getStatus().faultCode());
            assertEquals(0, policy.getRestartCount());
        }
    }

    @Test
    void overloadClearsWithoutExtraSubmitAndClosedInlineRunnerIgnoresBatchWriter(@TempDir Path folder) throws InterruptedException {
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(10, 2, 3, System::nanoTime)) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.injectSolverDelay(0.2);
            for (long cycle = 1; cycle <= 6; cycle++)
                runner.submit(TestBatches.createDrivingBatch(cycle, 1));
            assertTrue(runner.getStatus().isOverloaded());

            waitUntil(() -> runner.getStatus().queueDepth() == 0);
            assertFalse(runner.getStatus().isOverloaded());
        }

        final Path batchPath = folder.resolve("should-not-exist.batches");
        final GTSAMInlineRunner inlineRunner = new GTSAMInlineRunner();
        inlineRunner.close();
        inlineRunner.startWritingBatches(batchPath);
        inlineRunner.submit(TestBatches.createDrivingBatch(1, 1));
        assertFalse(java.nio.file.Files.exists(batchPath));
        assertEquals(1, inlineRunner.getStatus().droppedBatchCount());

        // Value-based equality on TagObservation & defensive copy on RunnerStatus.latestResultMessage().
        final double[] corners = {1, 2, 3, 4, 5, 6, 7, 8};
        assertEquals(new TagObservation(8, corners), new TagObservation(8, corners.clone()));
        final byte[] msg = {1, 2, 3};
        final RunnerStatus status1 = new RunnerStatus(null, msg, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "");
        msg[0] = 99;
        final byte[] readBack = status1.latestResultMessage();
        assertEquals(1, readBack[0]);
        readBack[0] = 77;
        assertEquals(1, status1.latestResultMessage()[0]);
    }
}
