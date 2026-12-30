package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMLocalizer;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;
import com.levyishai.gtsamlocalizer.OdometryStep;
import com.levyishai.gtsamlocalizer.SwerveModuleReading;
import com.levyishai.gtsamlocalizer.TestBatches;
import com.levyishai.gtsamlocalizer.TestFiles;
import com.levyishai.gtsamlocalizer.config.CameraConfig;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.networktables.NetworkTableInstance;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.stream.LongStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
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

    /**
     * @return the driving batch of a cycle, whose steps say what four modules read, as {@code GTSAMOdometryStepBuilder}'s do
     */
    private static GTSAMCycleBatch createBatchWithModuleReadings(long cycle) {
        final GTSAMCycleBatch drivingBatch = TestBatches.createDrivingBatch(cycle, 1, true);
        final GTSAMCycleBatch batch = new GTSAMCycleBatch(cycle, drivingBatch.getCycleTimeSeconds());
        for (OdometryStep step : drivingBatch.getOdometry())
            batch.addOdometry(new OdometryStep(step.startTimeSeconds(), step.endTimeSeconds(), step.motion(), step.standardDeviations(),
                    step.wheelYawChangeRadians(), step.kinematicResidualMeters(), step.isCollisionDetected(), step.isGyroJump(),
                    step.gyroYawChangeRadians(), Collections.nCopies(4, new SwerveModuleReading(0.004, 0.1, 0.2))));
        drivingBatch.getResets().forEach(batch::addReset);
        drivingBatch.getTagFrames().forEach(batch::addTagFrame);
        return batch;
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

    /**
     * Starts the runner and the program's session, and has the runner see that it started.
     */
    private long startSession() {
        runner.start(new GTSAMLocalizerConfig(), "");
        final long sessionID = coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        return sessionID;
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

    /**
     * Held batches of a session whose program restarted are dropped instead of sent to the program's new localizer.
     */
    @Test
    void aSessionLostWhileItsHeldBatchesAreSentSendsNoMore() {
        runner.start(new GTSAMLocalizerConfig(), "");
        submitCycles(1, 200);
        final CompletableFuture<List<String>> warnings = runner.getWarnings();
        coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        final int sentBatchCount = coprocessor.solveBatches().size();
        assertTrue(sentBatchCount < 200, "the held batches do not leave in one burst");

        coprocessor.startSession(SECOND_INSTANCE_ID);
        final RunnerStatus status = runner.getStatus();

        assertEquals(FaultCode.NATIVE_CALL_FAILED, status.faultCode());
        assertEquals(200 - sentBatchCount, status.droppedBatchCount());
        assertTrue(warnings.isDone(), "the held request is given up");
        assertEquals(List.of(), warnings.join());
        runner.getStatus();
        assertTrue(coprocessor.solveBatches().isEmpty());
        assertTrue(coprocessor.readRequests().isEmpty());
    }

    /**
     * A program can end the session without a restart, for a start message of another robot program on the same name. Its state then holds
     * another session, or none.
     */
    @Test
    void aSessionTheProgramDropsIsAFaultThatARestartClears() {
        startSession();
        submitCycles(1, 1);
        coprocessor.solveBatches();
        assertEquals(FaultCode.NONE, runner.getStatus().faultCode());

        coprocessor.dropSession(FIRST_INSTANCE_ID);
        final RunnerStatus status = runner.getStatus();
        assertEquals(FaultCode.NATIVE_CALL_FAILED, status.faultCode());
        assertTrue(new GTSAMFallbackPolicy().update(true, status).shouldRestart(), "the policy asks for a restart");
        assertTrue(runner.submit(TestBatches.createDrivingBatch(2, 1)).wasBatchDropped());

        // The state that says no session runs is still the newest when robot code restarts the localizer, and is no fault of the new one.
        runner.start(new GTSAMLocalizerConfig(), "");
        submitCycles(1, 1);
        assertEquals(FaultCode.NONE, runner.getStatus().faultCode());
        coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        coprocessor.solveBatches();
        assertTrue(runner.getStatus().latestResult().hasPose());
    }

    @Test
    void aStartTheProgramRefusesIsAFaultWithItsReasonAndSendsNothing() {
        runner.start(new GTSAMLocalizerConfig(), "");
        submitCycles(1, 120);
        final CompletableFuture<List<String>> warnings = runner.getWarnings();
        coprocessor.startSession(FIRST_INSTANCE_ID);
        coprocessor.publishState(FIRST_INSTANCE_ID, "The config message could not be read: why");

        final RunnerStatus status = runner.getStatus();
        assertEquals(FaultCode.CREATE_FAILED, status.faultCode());
        assertEquals("The config message could not be read: why", status.faultMessage());
        assertFalse(new GTSAMFallbackPolicy().update(true, status).shouldRestart(), "a restart cannot fix the config");
        assertTrue(warnings.isDone(), "the held request is given up");
        assertEquals(List.of(), warnings.join());
        assertTrue(runner.submit(TestBatches.createDrivingBatch(121, 1)).wasBatchDropped());
        assertEquals(FaultCode.CREATE_FAILED, runner.getStatus().faultCode());
        assertTrue(coprocessor.solveBatches().isEmpty());
        assertTrue(coprocessor.readRequests().isEmpty());
    }

    /**
     * A config the program can read but no localizer can be created from shows in the first result instead.
     */
    @Test
    void aConfigThatCannotCreateALocalizerSendsNothingAfterItsFirstResult() {
        final CameraConfig camera = new CameraConfig();
        camera.intrinsics[0] = 0; // invalid fx=0
        final GTSAMLocalizerConfig config = new GTSAMLocalizerConfig();
        config.cameras.put(0, camera);
        runner.start(config, "");
        coprocessor.startSession(FIRST_INSTANCE_ID);
        runner.getStatus();
        submitCycles(1, 1);
        assertEquals(1, coprocessor.solveBatches().size());

        assertEquals(FaultCode.CREATE_FAILED, runner.getStatus().faultCode());
        assertTrue(runner.submit(TestBatches.createDrivingBatch(2, 1)).wasBatchDropped());
        assertTrue(coprocessor.solveBatches().isEmpty());
        assertEquals(FaultCode.CREATE_FAILED, runner.getStatus().faultCode());
    }

    /**
     * After the connection was down, NetworkTables sends only the newest batch. Its result skips the lost ones, a reset perhaps among
     * them, so the localizer it comes from is not used: a fault asks for a restart, which works as any other.
     */
    @Test
    void aResultThatSkipsWaitingBatchesIsAFaultThatARestartClears() {
        final long sessionID = startSession();
        submitCycles(1, 1);
        coprocessor.solveBatches();
        assertEquals(FaultCode.NONE, runner.getStatus().faultCode());
        submitCycles(2, 100);

        coprocessor.publishResult(sessionID, createResultMessage(98));
        coprocessor.publishResult(sessionID, createResultMessage(99));
        final RunnerStatus status = runner.getStatus();

        assertEquals(FaultCode.NATIVE_CALL_FAILED, status.faultCode());
        assertTrue(status.faultMessage().contains("96 batches"), status.faultMessage());
        assertEquals(96, status.droppedBatchCount(), "batches 2 to 97");
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy();
        final FallbackDecision decision = policy.update(true, status);
        assertEquals(FallbackReason.FAULT, decision.reason());
        assertTrue(decision.shouldRestart(), "the policy asks for a restart");
        assertTrue(runner.submit(TestBatches.createDrivingBatch(101, 1)).wasBatchDropped());

        // The lost session's batches and results still on their way say nothing about the new session.
        runner.start(new GTSAMLocalizerConfig(), "");
        coprocessor.publishResult(sessionID, createResultMessage(100));
        submitCycles(1, 3);
        final RunnerStatus statusAfterRestart = runner.getStatus();
        assertEquals(FaultCode.NONE, statusAfterRestart.faultCode(), statusAfterRestart.faultMessage());
        assertNull(statusAfterRestart.latestResult());
        assertEquals(3, statusAfterRestart.queueDepth());
    }

    /**
     * A program that is slow, or a connection that only stood still, answers late but answers every batch, in order. That is no loss,
     * even when the runner has forgotten the oldest batches because more waited than it remembers.
     */
    @Test
    void lateResultsAreNotTakenForLostBatches() {
        startSession();
        submitCycles(1, GTSAMCoprocessorRunner.MAXIMUM_WAITING_BATCHES);
        assertEquals(GTSAMCoprocessorRunner.MAXIMUM_WAITING_BATCHES, coprocessor.solveBatches().size());
        submitCycles(GTSAMCoprocessorRunner.MAXIMUM_WAITING_BATCHES + 1, GTSAMCoprocessorRunner.MAXIMUM_WAITING_BATCHES + 100);
        assertEquals(100, coprocessor.solveBatches().size());

        final RunnerStatus status = runner.getStatus();

        assertEquals(FaultCode.NONE, status.faultCode(), status.faultMessage());
        assertEquals(GTSAMCoprocessorRunner.MAXIMUM_WAITING_BATCHES + 100, status.latestResult().cycleID());
        assertEquals(0, status.queueDepth());
        assertEquals(0, status.droppedBatchCount());
    }

    /**
     * A program that has fallen behind catches up on batches without tag frames, which keep their odometry. Once it has, batches go whole
     * again.
     */
    @Test
    void aProgramThatFallsBehindGetsBatchesWithoutVisionUntilItHasCaughtUp() {
        startSession();
        for (long cycle = 1; cycle <= BACKLOG_LIMIT; cycle++)
            assertEquals(SubmitReport.TAKEN, runner.submit(TestBatches.createDrivingBatch(cycle, 1, true)));

        final SubmitReport report = runner.submit(TestBatches.createDrivingBatch(BACKLOG_LIMIT + 1, 1, true));

        assertTrue(report.wasVisionDropped());
        assertFalse(report.wasBatchDropped());
        final RunnerStatus status = runner.getStatus();
        assertTrue(status.wasLatestVisionDropped());
        assertTrue(status.isOverloaded());
        assertEquals(1, status.droppedVisionCycleCount());
        assertArrayEquals(WireFormat.encodeBatch(TestBatches.createDrivingBatch(BACKLOG_LIMIT + 1, 1, false)), coprocessor.getNewestBatchMessage());

        coprocessor.solveBatches();
        assertFalse(runner.getStatus().isOverloaded());
        assertEquals(SubmitReport.TAKEN, runner.submit(TestBatches.createDrivingBatch(BACKLOG_LIMIT + 2, 1, true)));
        assertArrayEquals(WireFormat.encodeBatch(TestBatches.createDrivingBatch(BACKLOG_LIMIT + 2, 1, true)), coprocessor.getNewestBatchMessage());
    }

    /**
     * Batches that wait for a program that has not started yet say nothing about how fast it is, so they keep their tag frames.
     */
    @Test
    void batchesHeldForTheProgramKeepTheirVision() {
        runner.start(new GTSAMLocalizerConfig(), "");
        for (long cycle = 1; cycle <= BACKLOG_LIMIT + 10; cycle++)
            assertEquals(SubmitReport.TAKEN, runner.submit(TestBatches.createDrivingBatch(cycle, 1, true)));

        assertEquals(0, runner.getStatus().droppedVisionCycleCount());
    }

    /**
     * The localizer does not use what the swerve modules read, so the program does not get it and gives the same result. The batch file
     * holds it, for the calibrator.
     */
    @Test
    void moduleReadingsGoIntoTheBatchFileAndNotToTheProgram(@TempDir Path folder) {
        final Path batchFile = folder.resolve("batches.gtlb");
        startSession();
        runner.startWritingBatches(batchFile);

        runner.submit(createBatchWithModuleReadings(1));

        final byte[] wholeMessage = WireFormat.encodeBatch(createBatchWithModuleReadings(1));
        final byte[] sentMessage = coprocessor.getNewestBatchMessage();
        assertArrayEquals(WireFormat.encodeBatch(TestBatches.createDrivingBatch(1, 1, true)), sentMessage);
        assertTrue(sentMessage.length < wholeMessage.length);
        final List<byte[]> fileMessages = TestFiles.readBatchFileMessages(batchFile);
        assertEquals(3, fileMessages.size(), "the config, the map and the batch");
        assertArrayEquals(wholeMessage, fileMessages.get(2));
        try (GTSAMLocalizer first = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "");
             GTSAMLocalizer second = new GTSAMLocalizer(new GTSAMLocalizerConfig(), "")) {
            assertArrayEquals(first.processMessage(wholeMessage), second.processMessage(sentMessage));
        }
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

        assertEquals(FaultCode.NONE, status.faultCode(), status.faultMessage());

        coprocessor.publishResult(sessionID, createResultMessage(1));
        coprocessor.publishResult(sessionID, createResultMessage(1));
        final RunnerStatus statusAfterRepeat = runner.getStatus();
        assertEquals(2, statusAfterRepeat.queueDepth(), "a result that comes twice answers its batch once");
        assertEquals(FaultCode.NONE, statusAfterRepeat.faultCode(), statusAfterRepeat.faultMessage());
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
     * A request's callback runs inside the status, and may make another request, such as the same one again when its answer is empty.
     */
    @Test
    void aRequestThatTimesOutCanBeMadeAgainFromItsCallback() {
        startSession();
        final List<CompletableFuture<String>> repeatedRequests = new ArrayList<>();
        for (int i = 0; i < 3; i++)
            runner.exportMap().thenAccept(map -> repeatedRequests.add(runner.exportMap()));
        coprocessor.readRequests();

        advanceSeconds(GTSAMCoprocessorRunner.REQUEST_TIMEOUT_SECONDS + 0.1);
        runner.getStatus();

        assertEquals(3, repeatedRequests.size());
        assertEquals(3, coprocessor.readRequests().size());
        advanceSeconds(GTSAMCoprocessorRunner.REQUEST_TIMEOUT_SECONDS + 0.1);
        runner.getStatus();
        for (CompletableFuture<String> request : repeatedRequests)
            assertEquals("", request.join());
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
