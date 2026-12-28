/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMLocalizer;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;
import com.levyishai.gtsamlocalizer.TestBatches;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.networktables.NetworkTableInstance;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.stream.LongStream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The coprocessor runner's own logic, against {@link InProcessCoprocessor} on the runner's NetworkTables instance: no program, no network
 * and a clock the test moves, so each test decides exactly what the runner sees. {@link GTSAMCoprocessorProgramTest} runs the runner
 * against the real program.
 */
class GTSAMCoprocessorRunnerTest {
    private static final String NAME = "test";
    private static final double STALL_LIMIT_SECONDS = 0.5;
    private static final int BACKLOG_LIMIT = 25;
    private static final long
            FIRST_INSTANCE_ID = 11,
            SECOND_INSTANCE_ID = 12;

    private NetworkTableInstance instance;
    private InProcessCoprocessor coprocessor;
    private GTSAMCoprocessorRunner runner;
    private long nowNanos = 0;

    private static byte[] createStateOfAnotherFormatVersion(String libraryVersion) {
        final byte[] message = CoprocessorMessages.encode(new CoprocessorMessages.State(libraryVersion, FIRST_INSTANCE_ID, 0, 1, ""));
        message[2] = CoprocessorMessages.FORMAT_VERSION + 1;
        return message;
    }

    private static byte[] createResultMessage(long cycleID) {
        try (GTSAMLocalizer localizer = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "")) {
            return localizer.processMessage(WireFormat.encodeBatch(TestBatches.createDrivingBatch(cycleID, 1)));
        }
    }

    @BeforeEach
    void createRunner() {
        instance = NetworkTableInstance.create();
        coprocessor = new InProcessCoprocessor(instance, NAME);
        runner = new GTSAMCoprocessorRunner(instance, NAME, STALL_LIMIT_SECONDS, BACKLOG_LIMIT, () -> nowNanos);
    }

    @AfterEach
    void closeRunner() {
        runner.close();
        coprocessor.close();
        instance.close();
    }

    private void submitCycles(long firstCycle, long lastCycle) {
        for (long cycle = firstCycle; cycle <= lastCycle; cycle++)
            runner.submit(TestBatches.createDrivingBatch(cycle, 1));
    }

    private void advanceSeconds(double seconds) {
        nowNanos += (long) (seconds * 1e9);
    }

    /**
     * A program whose messages have another format cannot be read at all, apart from the start of its state. The fault names both
     * versions, and is one a restart cannot fix.
     */
    @Test
    void aProgramOfAnotherFormatVersionIsAFaultThatNamesItsVersion() {
        runner.start(new GTSAMLocalizerConfig(), "");
        coprocessor.publishStateMessage(createStateOfAnotherFormatVersion("27.1.0"));

        final RunnerStatus status = runner.getStatus();
        assertEquals(FaultCode.NATIVE_LIBRARY_UNAVAILABLE, status.faultCode());
        assertTrue(status.faultMessage().contains("27.1.0"), status.faultMessage());
        assertTrue(status.faultMessage().contains(GTSAMLocalizerVersion.VERSION), status.faultMessage());
        assertTrue(status.faultMessage().contains("message format " + (CoprocessorMessages.FORMAT_VERSION + 1)), status.faultMessage());
        assertFalse(new GTSAMFallbackPolicy().update(true, status).shouldRestart(), "a restart cannot fix another version");
    }

    @Test
    void aStateThatCannotBeReadAtAllIsAFault() {
        runner.start(new GTSAMLocalizerConfig(), "");
        coprocessor.publishStateMessage(new byte[]{1, 2, 3, 4});

        final RunnerStatus status = runner.getStatus();
        assertEquals(FaultCode.NATIVE_LIBRARY_UNAVAILABLE, status.faultCode());
        assertTrue(status.faultMessage().contains("cannot be read"), status.faultMessage());
    }

    @Test
    void aProgramOfAnotherLibraryVersionIsAFaultThatNamesItsVersion() {
        runner.start(new GTSAMLocalizerConfig(), "");
        coprocessor.publishStateMessage(CoprocessorMessages.encode(new CoprocessorMessages.State("27.1.0", FIRST_INSTANCE_ID, 0, 1, "")));

        final RunnerStatus status = runner.getStatus();
        assertEquals(FaultCode.NATIVE_LIBRARY_UNAVAILABLE, status.faultCode());
        assertTrue(status.faultMessage().contains("27.1.0"), status.faultMessage());
    }

    /**
     * Batches submitted before the program has started the session wait on the robot, and then reach the program in order, the first one
     * with its reset, over several cycles instead of in one burst.
     */
    @Test
    void batchesWaitForTheProgramAndReachItInOrder() {
        runner.start(new GTSAMLocalizerConfig(), "");
        submitCycles(1, 120);
        runner.getStatus();
        assertTrue(coprocessor.solveBatches().isEmpty(), "nothing is sent to a program that has not started the session");

        coprocessor.startSession(FIRST_INSTANCE_ID);
        final List<Long> arrivedCycles = new ArrayList<>();
        int statusCount = 0;
        while (arrivedCycles.size() < 120 && statusCount < 20) {
            runner.getStatus();
            statusCount++;
            arrivedCycles.addAll(coprocessor.solveBatches());
        }
        submitCycles(121, 121);
        arrivedCycles.addAll(coprocessor.solveBatches());

        assertEquals(LongStream.rangeClosed(1, 121).boxed().toList(), arrivedCycles);
        assertTrue(statusCount >= 3, "the held batches left over " + statusCount + " cycles");
        final RunnerStatus status = runner.getStatus();
        assertEquals(FaultCode.NONE, status.faultCode(), status.faultMessage());
        assertEquals(121, status.latestResult().cycleID());
        assertTrue(status.latestResult().hasPose(), "the first batch's reset reached the localizer");
        assertEquals(0, status.queueDepth());
        assertEquals(0, status.droppedBatchCount());
    }

    /**
     * A program that starts after more batches than the runner holds cannot get the session's first batches, the reset among them. The
     * runner sends it none: the status stays stalled, and once the program is there a fault asks for a restart, which starts a session the
     * program gets from its first batch.
     */
    @Test
    void aProgramThatStartsTooLateIsAFaultAndTheRestartKeepsTheReset() {
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy();
        runner.start(new GTSAMLocalizerConfig(), "");
        submitCycles(1, GTSAMCoprocessorRunner.MAXIMUM_HELD_BATCHES + 10);
        advanceSeconds(STALL_LIMIT_SECONDS + 0.1);

        final RunnerStatus statusWithoutProgram = runner.getStatus();
        assertEquals(FaultCode.NONE, statusWithoutProgram.faultCode(), "no restart is asked for while no program could take it");
        assertTrue(statusWithoutProgram.isStalled());
        assertEquals(GTSAMCoprocessorRunner.MAXIMUM_HELD_BATCHES + 10, statusWithoutProgram.droppedBatchCount());
        assertFalse(policy.update(true, statusWithoutProgram).shouldRestart());

        coprocessor.startSession(FIRST_INSTANCE_ID);
        final RunnerStatus statusWithProgram = runner.getStatus();
        assertEquals(FaultCode.NATIVE_CALL_FAILED, statusWithProgram.faultCode());
        assertTrue(policy.update(true, statusWithProgram).shouldRestart(), "the policy asks for a restart");
        assertTrue(coprocessor.solveBatches().isEmpty(), "a session without its first batches is not sent");

        runner.start(new GTSAMLocalizerConfig(), "");
        submitCycles(1, 2);
        coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        assertEquals(List.of(1L, 2L), coprocessor.solveBatches());
        final RunnerStatus statusAfterRestart = runner.getStatus();
        assertEquals(FaultCode.NONE, statusAfterRestart.faultCode(), statusAfterRestart.faultMessage());
        assertTrue(statusAfterRestart.latestResult().hasPose(), "the reset reached the new session's localizer");
    }

    /**
     * A program that restarts runs the session again from robot code's start message, with a new localizer that has none of the history. It
     * is told by its instance ID, whatever its heartbeat count: a program that restarted soon after its start has a higher count than
     * before.
     */
    @Test
    void aRestartOfTheProgramIsAFaultHoweverSoonItHadStarted() {
        runner.start(new GTSAMLocalizerConfig(), "");
        submitCycles(1, 1);
        final long sessionID = coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        coprocessor.solveBatches();
        assertEquals(FaultCode.NONE, runner.getStatus().faultCode());

        coprocessor.startSession(SECOND_INSTANCE_ID);
        final RunnerStatus status = runner.getStatus();
        assertEquals(FaultCode.NATIVE_CALL_FAILED, status.faultCode());
        assertTrue(new GTSAMFallbackPolicy().update(true, status).shouldRestart(), "the policy asks for a restart");

        // Until the restart, the new localizer gets no batches, and whatever it answers is not taken for the session's result.
        assertTrue(runner.submit(TestBatches.createDrivingBatch(2, 1)).wasBatchDropped());
        assertTrue(runner.getStatus().wasLatestBatchDropped(), "the status reports the latest batch's submit report");
        coprocessor.publishResult(sessionID, createResultMessage(7));
        assertEquals(1, runner.getStatus().latestResult().cycleID());

        runner.start(new GTSAMLocalizerConfig(), "");
        submitCycles(1, 1);
        coprocessor.startSession(SECOND_INSTANCE_ID);
        runner.getStatus();
        coprocessor.solveBatches();
        final RunnerStatus statusAfterRestart = runner.getStatus();
        assertEquals(FaultCode.NONE, statusAfterRestart.faultCode(), statusAfterRestart.faultMessage());
        assertTrue(statusAfterRestart.latestResult().hasPose());
    }

    @Test
    void aStartTheProgramRefusesIsAFaultWithItsReason() {
        runner.start(new GTSAMLocalizerConfig(), "");
        coprocessor.startSession(FIRST_INSTANCE_ID);
        coprocessor.publishState(FIRST_INSTANCE_ID, "The config message could not be read: why");

        final RunnerStatus status = runner.getStatus();
        assertEquals(FaultCode.CREATE_FAILED, status.faultCode());
        assertEquals("The config message could not be read: why", status.faultMessage());
    }

    /**
     * A result of a batch that is not waiting, such as a repeated one, leaves the waiting batches as they are, so the stall they report
     * is not lost.
     */
    @Test
    void aResultOfABatchThatIsNotWaitingKeepsTheOthersWaiting() {
        runner.start(new GTSAMLocalizerConfig(), "");
        final long sessionID = coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        submitCycles(1, 3);

        coprocessor.publishResult(sessionID, createResultMessage(99));
        advanceSeconds(STALL_LIMIT_SECONDS + 0.1);
        final RunnerStatus status = runner.getStatus();
        assertEquals(3, status.queueDepth());
        assertTrue(status.isStalled());

        coprocessor.publishResult(sessionID, createResultMessage(2));
        assertEquals(1, runner.getStatus().queueDepth(), "the answered batch and the one before it are not waiting anymore");
    }

    @Test
    void aResultOfAnotherSessionIsIgnored() {
        runner.start(new GTSAMLocalizerConfig(), "");
        final long sessionID = coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        submitCycles(1, 1);

        coprocessor.publishResult(sessionID + 1, createResultMessage(1));
        final RunnerStatus status = runner.getStatus();
        assertNull(status.latestResult());
        assertEquals(1, status.queueDepth());
    }

    /**
     * An answer completes its request's future during the next status; an answer of another session does not; and a request without an
     * answer gives the answer of a runner without a localizer once the timeout is over.
     */
    @Test
    void requestsAreAnsweredInTheStatusOrGiveTheEmptyAnswerAfterTheTimeout() {
        runner.start(new GTSAMLocalizerConfig(), "");
        final long sessionID = coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        final CompletableFuture<String> answered = runner.exportMap();
        final CompletableFuture<List<String>> unanswered = runner.getWarnings();
        final List<CoprocessorMessages.Request> requests = coprocessor.readRequests();
        assertEquals(List.of(CoprocessorMessages.RequestKind.EXPORT_MAP, CoprocessorMessages.RequestKind.WARNINGS),
                requests.stream().map(CoprocessorMessages.Request::kind).toList());
        assertNotEquals(requests.get(0).requestID(), requests.get(1).requestID());

        final CoprocessorMessages.Request mapRequest = requests.get(0);
        coprocessor.publishResponse(new CoprocessorMessages.Response(sessionID + 1, mapRequest.requestID(), mapRequest.kind(), new byte[]{'x'}));
        runner.getStatus();
        assertFalse(answered.isDone(), "an answer of another session");
        coprocessor.publishResponse(new CoprocessorMessages.Response(sessionID, mapRequest.requestID(), mapRequest.kind(), new byte[]{'m'}));
        assertFalse(answered.isDone(), "answers are read in the status");
        runner.getStatus();
        assertEquals("m", answered.join());

        advanceSeconds(GTSAMCoprocessorRunner.REQUEST_TIMEOUT_SECONDS - 0.1);
        runner.getStatus();
        assertFalse(unanswered.isDone());
        advanceSeconds(0.2);
        runner.getStatus();
        assertEquals(List.of(), unanswered.join());
    }

    /**
     * Robot code asks for the warnings right after the start, often long before the coprocessor has booted. The request then waits for the
     * localizer to start instead of timing out, and one of a localizer that was replaced before it started gives the empty answer.
     */
    @Test
    void aRequestBeforeTheProgramStartedTheLocalizerWaitsForIt() {
        runner.start(new GTSAMLocalizerConfig(), "");
        final CompletableFuture<List<String>> replacedWarnings = runner.getWarnings();
        runner.start(new GTSAMLocalizerConfig(), "");
        assertEquals(List.of(), replacedWarnings.join());

        final CompletableFuture<List<String>> warnings = runner.getWarnings();
        submitCycles(1, 60);
        advanceSeconds(10 * GTSAMCoprocessorRunner.REQUEST_TIMEOUT_SECONDS);
        runner.getStatus();
        assertFalse(warnings.isDone());

        final long sessionID = coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        assertTrue(coprocessor.readRequests().isEmpty(), "it was made after batches that are still held");
        runner.getStatus();
        final CoprocessorMessages.Request request = coprocessor.readRequests().get(0);
        coprocessor.publishResponse(new CoprocessorMessages.Response(sessionID, request.requestID(), request.kind(), new byte[]{'w'}));
        runner.getStatus();
        assertEquals(List.of("w"), warnings.join());
    }

    /**
     * A program that goes silent never answers, however long robot code runs, so the batches remembered for it must be limited.
     */
    @Test
    void aSilentProgramStaysReportedWithoutFillingTheMemory() {
        runner.start(new GTSAMLocalizerConfig(), "");
        coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        for (long cycle = 1; cycle <= GTSAMCoprocessorRunner.MAXIMUM_WAITING_BATCHES + 500; cycle++) {
            submitCycles(cycle, cycle);
            advanceSeconds(0.02);
        }

        final RunnerStatus status = runner.getStatus();
        assertEquals(GTSAMCoprocessorRunner.MAXIMUM_WAITING_BATCHES, status.queueDepth());
        assertTrue(status.isStalled());
        assertTrue(status.isOverloaded());
    }

    @Test
    void closingCompletesTheRequestsAndDropsWhatComesAfter() {
        runner.start(new GTSAMLocalizerConfig(), "");
        coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        final CompletableFuture<String> pending = runner.exportCalibrationJson();

        runner.close();

        assertEquals("", pending.join());
        assertEquals("", runner.exportMap().join());
        assertTrue(runner.submit(TestBatches.createDrivingBatch(1, 1)).wasBatchDropped());
        assertEquals(1, runner.getStatus().droppedBatchCount());
    }

    @Test
    void batchesBeforeTheFirstStartAreDropped() {
        assertTrue(runner.submit(TestBatches.createDrivingBatch(1, 1)).wasBatchDropped());
        assertNull(runner.createEstimationReport().join());
    }
}
