package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMLocalizer;
import com.levyishai.gtsamlocalizer.PoseCandidate;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.ResultBits;
import com.levyishai.gtsamlocalizer.TestBatches;
import com.levyishai.gtsamlocalizer.TestFiles;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.InputProblemCounts;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.BooleanSupplier;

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
     * The solver thread solves every batch in order, so after the same batches its newest result is the inline runner's, bit for bit. The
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

            ResultBits.assertSameBits(inlineRunner.getStatus().latestResult(), asyncRunner.getStatus().latestResult(), "the newest result");
            assertEquals(TestBatches.START_X_METERS + 1.0, asyncRunner.getStatus().latestResult().fieldToRobot().getX(), 1e-3);
            assertEquals(FaultCode.NONE, asyncRunner.getStatus().faultCode());
            assertFalse(inlineRunner.getStatus().wasLatestVisionDropped(), "the inline runner solves every batch whole, frames included");
            assertFalse(inlineRunner.getStatus().wasLatestBatchDropped());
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
            assertTrue(runner.getStatus().wasLatestVisionDropped(), "the status reports the latest batch's submit report");
            assertFalse(runner.getStatus().wasLatestBatchDropped());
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
            assertTrue(runner.getStatus().wasLatestBatchDropped());
            assertFalse(runner.getStatus().wasLatestVisionDropped());
            assertTrue(runner.getStatus().isOverloaded());
            assertTrue(runner.getStatus().droppedBatchCount() >= 1);

            waitUntil(() -> runner.getStatus().queueDepth() == 0);
            runner.submit(TestBatches.createDrivingBatch(7, 1));
            assertFalse(runner.getStatus().isOverloaded());
            assertFalse(runner.getStatus().wasLatestBatchDropped());
        }
    }

    /**
     * A reset in a batch that is dropped for a full queue reaches the localizer with the next batch the runner takes: once, unchanged, and
     * in order. So the results are those of a runner that never dropped the reset: one given only the batches that were taken, with the
     * reset added to the first one taken after the drop.
     */
    @Test
    void aDroppedBatchsResetGoesIntoTheNextBatchTaken() throws InterruptedException {
        final long resetCycle = 5, lastCycle = 12;
        final PoseReset reset = new PoseReset(resetCycle * TestBatches.LOOP_PERIOD_SECONDS, new Pose3d(6, 1, 0, new Rotation3d()),
                new PoseStandardDeviations(0.02, 0.02, 0.001, 0.001, 0.001, 0.02));
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(10, 100, 3, System::nanoTime); GTSAMInlineRunner expected = new GTSAMInlineRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");
            expected.start(new GTSAMLocalizerConfig(), "");
            runner.injectSolverDelay(0.3);
            boolean isResetWaiting = false;
            for (long cycle = 1; cycle <= lastCycle; cycle++) {
                final GTSAMCycleBatch batch = TestBatches.createDrivingBatch(cycle, 1);
                if (cycle == resetCycle)
                    batch.addReset(reset);
                final boolean wasDropped = runner.submit(batch).wasBatchDropped();
                if (cycle == resetCycle) {
                    assertTrue(wasDropped, "the queue is full when the reset's batch is submitted");
                    isResetWaiting = true;
                    waitUntil(() -> runner.getStatus().queueDepth() == 0);
                }
                if (wasDropped)
                    continue;
                final GTSAMCycleBatch takenBatch = TestBatches.createDrivingBatch(cycle, 1);
                if (isResetWaiting)
                    takenBatch.addReset(reset);
                isResetWaiting = false;
                expected.submit(takenBatch);
                // After the queue filled up, each batch waits for the one before it, so no later batch is dropped.
                if (cycle > resetCycle)
                    waitForCycle(runner, cycle);
            }

            final GTSAMLocalizerResult result = runner.getStatus().latestResult();
            assertEquals(lastCycle, result.cycleID());
            ResultBits.assertSameBits(expected.getStatus().latestResult(), result, "the newest result");
            assertEquals(reset.fieldToRobot().getY(), result.fieldToRobot().getY(), 0.05, "the pose is the reset's, not the start's");
            assertTrue(runner.getStatus().droppedBatchCount() >= 1);
            assertEquals(FaultCode.NONE, runner.getStatus().faultCode());
        }
    }

    /**
     * A new localizer does not get what was kept of the batches dropped before it started. Its first batch here has no reset of its own,
     * which would replace a kept one, so with the kept reset it would have a pose, and without it, it has none.
     */
    @Test
    void aStartForgetsADroppedBatchsReset() throws Exception {
        final PoseReset reset = new PoseReset(0.03, new Pose3d(6, 1, 0, new Rotation3d()),
                new PoseStandardDeviations(0.02, 0.02, 0.001, 0.001, 0.001, 0.02));
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(10, 100, 1, System::nanoTime); GTSAMInlineRunner expected = new GTSAMInlineRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.injectSolverDelay(0.3);
            runner.submit(TestBatches.createDrivingBatch(1, 1));
            final GTSAMCycleBatch droppedBatch = TestBatches.createDrivingBatch(2, 1);
            droppedBatch.addReset(reset);
            assertTrue(runner.submit(droppedBatch).wasBatchDropped());

            runner.start(new GTSAMLocalizerConfig(), "");
            expected.start(new GTSAMLocalizerConfig(), "");
            // The first batch, when the solver already has it, fills the queue of one until it is solved.
            waitUntil(() -> runner.getStatus().queueDepth() == 0);
            assertFalse(runner.submit(TestBatches.createDrivingBatch(2, 1)).wasBatchDropped());
            expected.submit(TestBatches.createDrivingBatch(2, 1));
            // The export runs after the batch, so the result read next is the new localizer's, not the replaced one's.
            runner.exportMap().get();

            assertEquals(expected.getStatus().latestResult(), runner.getStatus().latestResult());
            assertFalse(runner.getStatus().latestResult().hasPose());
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
        final List<GTSAMLocalizerResult> results = new ArrayList<>();
        try (GTSAMInlineRunner runner = new GTSAMInlineRunner()) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.startWritingBatches(path);
            for (long cycle = 1; cycle <= 20; cycle++) {
                runner.submit(TestBatches.createDrivingBatch(cycle, 1, true));
                results.add(runner.getStatus().latestResult());
            }
            assertEquals("", runner.getStatus().batchFileError());
        }

        final List<byte[]> messages = TestFiles.readBatchFileMessages(path);
        assertEquals(22, messages.size());
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(messages.get(0), messages.get(1))) {
            for (int i = 2; i < messages.size(); i++)
                ResultBits.assertSameBits(results.get(i - 2), WireFormat.decodeResult(localizer.processMessage(messages.get(i))), "batch " + (i - 2));
        }
    }

    /**
     * A config or batch that cannot be encoded is robot code's mistake, and must show as a fault, never as an exception in the loop.
     */
    @Test
    void unencodableInputIsAFaultNotAnException() throws InterruptedException {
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
                // The threaded runner's fault is set by its solver thread.
                waitUntil(() -> runner.getStatus().faultCode() == FaultCode.UNEXPECTED_EXCEPTION);
                assertTrue(runner.getStatus().faultMessage().startsWith("A batch could not be encoded"), runner.getStatus().faultMessage());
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
        assertFalse(runner.getStatus().wasLatestBatchDropped());
        runner.close();

        assertTrue(runner.submit(TestBatches.createDrivingBatch(1, 1)).wasBatchDropped());
        assertTrue(runner.getStatus().wasLatestBatchDropped());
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

    /**
     * A map the localizer cannot be created from is as unfixable as such a config. No map text reaches the native localizer in that state,
     * since a map that cannot be read is replaced by the config's layout, so the result is built here with the native fault message.
     */
    @Test
    void invalidMapDoesNotTriggerFallbackRestarts() {
        final GTSAMLocalizerResult invalidMapResult = new GTSAMLocalizerResult(1, false, 0, new Pose3d(), false, Collections.nCopies(36, 0.0),
                0, 0, 0, 0, Health.LOST, 0, true, "Invalid map: tag 8 has an invalid pose", List.of(), List.of(), 0, Optional.empty(),
                new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0, List.of());
        final RunnerStatus status = new RunnerStatus(invalidMapResult, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "", false, false);
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy();

        assertTrue(invalidMapResult.isCreationFault());
        assertFalse(policy.update(true, status).shouldRestart());
        assertEquals(0, policy.getRestartCount());
    }

    @Test
    void overloadClearsOnceTheQueueDrains() throws InterruptedException {
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(10, 2, 3, System::nanoTime)) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.injectSolverDelay(0.2);
            for (long cycle = 1; cycle <= 6; cycle++)
                runner.submit(TestBatches.createDrivingBatch(cycle, 1));
            assertTrue(runner.getStatus().isOverloaded());

            waitUntil(() -> runner.getStatus().queueDepth() == 0);
            assertFalse(runner.getStatus().isOverloaded());
        }
    }

    @Test
    void closedInlineRunnerIgnoresTheBatchWriter(@TempDir Path folder) {
        final Path batchPath = folder.resolve("should-not-exist.batches");
        final GTSAMInlineRunner runner = new GTSAMInlineRunner();
        runner.close();

        runner.startWritingBatches(batchPath);
        runner.submit(TestBatches.createDrivingBatch(1, 1));

        assertFalse(Files.exists(batchPath));
        assertEquals(1, runner.getStatus().droppedBatchCount());
    }

    /**
     * A new start drops the batches still queued, which are the newest, and not the batch being solved. That batch's wait still counts
     * towards the stall, by its own submit time.
     */
    @Test
    void startDropsQueuedBatchesAndKeepsTheStallOfTheBatchBeingSolved() throws Exception {
        final AtomicLong clockNanos = new AtomicLong();
        try (GTSAMAsyncRunner runner = new GTSAMAsyncRunner(0.2, 5, 50, clockNanos::get)) {
            runner.start(new GTSAMLocalizerConfig(), "");
            runner.getWarnings().get(WAIT_TIMEOUT_MILLISECONDS, TimeUnit.MILLISECONDS);
            runner.injectSolverDelay(1);
            runner.submit(TestBatches.createDrivingBatch(1, 1));
            // The solver thread takes the first batch off the queue at once, and then holds it for the injected delay.
            Thread.sleep(200);
            clockNanos.set(TimeUnit.MILLISECONDS.toNanos(100));
            runner.submit(TestBatches.createDrivingBatch(2, 1));
            runner.submit(TestBatches.createDrivingBatch(3, 1));
            clockNanos.set(TimeUnit.MILLISECONDS.toNanos(300));
            assertEquals(3, runner.getStatus().queueDepth());

            runner.start(new GTSAMLocalizerConfig(), "");

            assertEquals(1, runner.getStatus().queueDepth());
            assertTrue(runner.getStatus().isStalled());
            waitUntil(() -> runner.getStatus().queueDepth() == 0);
            assertFalse(runner.getStatus().isStalled());
        }
    }
}
