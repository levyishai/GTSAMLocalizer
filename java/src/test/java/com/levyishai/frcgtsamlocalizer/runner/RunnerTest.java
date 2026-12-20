package com.levyishai.frcgtsamlocalizer.runner;

import com.levyishai.frcgtsamlocalizer.CycleBatch;
import com.levyishai.frcgtsamlocalizer.Localizer;
import com.levyishai.frcgtsamlocalizer.PoseCandidate;
import com.levyishai.frcgtsamlocalizer.TestBatches;
import com.levyishai.frcgtsamlocalizer.TestFiles;
import com.levyishai.frcgtsamlocalizer.config.CameraConfig;
import com.levyishai.frcgtsamlocalizer.config.LocalizerConfig;
import com.levyishai.frcgtsamlocalizer.result.LocalizerResult;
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

    private static void waitForCycle(LocalizerRunner runner, long cycleID) throws InterruptedException {
        waitUntil(() -> {
            final LocalizerResult result = runner.getStatus().latestResult();
            return result != null && result.cycleID() == cycleID;
        });
    }

    /**
     * The solver thread solves every batch in order, so after the same batches its newest result is the inline runner's, byte for byte. The
     * batches arrive faster than a robot loop, so the backlog limit is raised, or the runner would rightly drop their frames.
     */
    @Test
    void threadedRunnerGivesTheInlineRunnersResults() throws InterruptedException {
        try (InlineRunner inlineRunner = new InlineRunner(); AsyncRunner asyncRunner = new AsyncRunner(10, 100, 200, System::nanoTime)) {
            inlineRunner.start(new LocalizerConfig(), "");
            asyncRunner.start(new LocalizerConfig(), "");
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
        try (AsyncRunner runner = new AsyncRunner(10, 2, 50, System::nanoTime)) {
            runner.start(new LocalizerConfig(), "");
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
        try (AsyncRunner runner = new AsyncRunner(10, 2, 3, System::nanoTime)) {
            runner.start(new LocalizerConfig(), "");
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
        try (AsyncRunner runner = new AsyncRunner(0.2, 5, 50, clockNanos::get)) {
            runner.start(new LocalizerConfig(), "");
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
        try (AsyncRunner runner = new AsyncRunner()) {
            runner.start(new LocalizerConfig(), "");
            runner.submit(TestBatches.createDrivingBatch(1, 1));
            runner.injectNativeFault();
            runner.submit(TestBatches.createDrivingBatch(2, 1));
            waitForCycle(runner, 2);
            assertTrue(runner.getStatus().latestResult().isFaulted());

            runner.start(new LocalizerConfig(), "");
            waitUntil(() -> runner.getStatus().latestResult() == null);
            runner.submit(TestBatches.createDrivingBatch(1, 1));
            waitForCycle(runner, 1);
            assertFalse(runner.getStatus().latestResult().isFaulted());
        }
    }

    @Test
    void exportsRunOnTheSolverThread() throws Exception {
        try (AsyncRunner runner = new AsyncRunner()) {
            runner.start(new LocalizerConfig(), "");
            runner.submit(TestBatches.createDrivingBatch(1, 1));

            assertTrue(runner.exportMap().get(WAIT_TIMEOUT_MILLISECONDS, TimeUnit.MILLISECONDS).startsWith("FRCGtsamLocalizer map"));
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
        try (InlineRunner runner = new InlineRunner()) {
            runner.start(new LocalizerConfig(), "");
            runner.startWritingBatches(path);
            for (long cycle = 1; cycle <= 20; cycle++) {
                runner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
                resultMessages.add(runner.getStatus().latestResultMessage());
            }
            assertEquals("", runner.getStatus().batchFileError());
        }

        final List<byte[]> messages = TestFiles.readBatchFileMessages(path);
        assertEquals(22, messages.size());
        try (Localizer localizer = new Localizer(messages.get(0), messages.get(1))) {
            for (int i = 2; i < messages.size(); i++)
                assertArrayEquals(resultMessages.get(i - 2), localizer.processMessage(messages.get(i)), "batch " + (i - 2));
        }
    }

    /**
     * A config or batch that cannot be encoded is robot code's mistake, and must show as a fault, never as an exception in the loop.
     */
    @Test
    void unencodableInputIsAFaultNotAnException() {
        final LocalizerConfig badConfig = new LocalizerConfig();
        final CameraConfig camera = new CameraConfig();
        camera.intrinsics = new double[8];
        badConfig.cameras.put(0, camera);
        final CycleBatch badBatch = new CycleBatch(1, 0.02);
        badBatch.addPoseCandidate(new PoseCandidate(0, 0, null, 0, 1));
        try (AsyncRunner asyncRunner = new AsyncRunner(); InlineRunner inlineRunner = new InlineRunner()) {
            for (LocalizerRunner runner : List.of(asyncRunner, inlineRunner)) {
                runner.start(badConfig, "");
                assertEquals(FaultCode.UNEXPECTED_EXCEPTION, runner.getStatus().faultCode());

                runner.start(new LocalizerConfig(), "");
                assertTrue(runner.submit(badBatch).wasBatchDropped());
                assertEquals(FaultCode.UNEXPECTED_EXCEPTION, runner.getStatus().faultCode());
            }
        }
    }

    @Test
    void closedRunnerDropsBatchesAndFailsExports() {
        final AsyncRunner runner = new AsyncRunner();
        runner.start(new LocalizerConfig(), "");
        runner.close();

        assertTrue(runner.submit(TestBatches.createDrivingBatch(1, 1)).wasBatchDropped());
        assertTrue(runner.exportMap().isCompletedExceptionally());
        assertTrue(runner.createEstimationReport().isCompletedExceptionally());
        runner.close();
    }

    /**
     * Each batch goes into the batch file before it is processed, so a batch that makes the native code fail is in the file.
     */
    @Test
    void batchThatFailsIsInTheBatchFile(@TempDir Path folder) {
        final Path path = folder.resolve("failing.batches");
        try (InlineRunner runner = new InlineRunner()) {
            runner.start(new LocalizerConfig(), "");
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
        try (InlineRunner runner = new InlineRunner()) {
            runner.start(new LocalizerConfig(), "");

            assertNull(runner.getStatus().latestResult());
            assertEquals(FaultCode.NONE, runner.getStatus().faultCode());
        }
    }
}
