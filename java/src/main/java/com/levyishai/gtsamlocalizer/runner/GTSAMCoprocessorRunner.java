package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawPublisher;
import edu.wpi.first.networktables.RawSubscriber;
import edu.wpi.first.networktables.TimestampedRaw;

import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.security.SecureRandom;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.function.Function;
import java.util.function.LongSupplier;

/**
 * Runs the localizer on a coprocessor that runs the {@code gtsamlocalizer-coprocessor} program: each cycle's batch goes to it over
 * NetworkTables, and its result comes back, usually a cycle later. The robot's CPU then does none of the solving. Every input still passes
 * through robot code, so its log holds them all, and both replay modes work as with the other runners.
 * <p>
 * What differs from the other runners:
 * <ul>
 * <li>The status reports a stall while results do not come (the network or the coprocessor is down, or has not started yet).</li>
 * <li>The status reports a fault that {@link GTSAMFallbackPolicy} answers with a restart when the session cannot go on: the program
 * restarted, which lost the localizer's history; the connection was down for so long that batches were lost, which a result that skips
 * batches still waiting for theirs shows; or the program started so long after robot code that the session's first batches, the reset
 * among them, were dropped. The restart sends the config, the map and robot code's reset again. Until robot code restarts the localizer,
 * batches are dropped and the newest result stays the last one.</li>
 * <li>While the backlog limit's number of batches wait for their results, submit drops the new batch's tag frames and pose candidates and
 * keeps its odometry, resets and commands, as {@link GTSAMAsyncRunner} does.</li>
 * <li>A batch goes to the program without the swerve modules' readings, which the localizer does not use; the batch file holds them.</li>
 * <li>A program of another library version never starts a localizer: the status reports {@link FaultCode#NATIVE_LIBRARY_UNAVAILABLE}
 * with both versions.</li>
 * <li>The solve times in the status are round trips: from submitting a batch to reading its result, with the network both ways and the
 * wait for the next {@link #getStatus()}.</li>
 * <li>The answers to the exports, the estimation report and the warnings are read in {@link #getStatus()}: a future completes during a
 * later call to it, so keep calling it every cycle and never wait for a future on the robot's main loop. A request made before the
 * program has started the localizer waits for that. One the program then does not answer within {@value #REQUEST_TIMEOUT_SECONDS} seconds
 * gives the answer of a runner without a localizer, as does a request to a closed runner, or to a localizer that was replaced or given up
 * before it started.</li>
 * <li>The batch file ({@link #startWritingBatches}) is written in {@link #submit}, on the thread that calls it, so on slow storage it can
 * hold up the robot's main loop.</li>
 * </ul>
 * Like the other runners, call every method from one thread, normally the robot's main loop. The runner flushes the NetworkTables instance
 * after what it publishes, so a batch leaves in the cycle it was submitted in.
 */
public class GTSAMCoprocessorRunner implements GTSAMLocalizerRunner {
    /** The default name, which the program uses when started without --name. */
    public static final String DEFAULT_NAME = "localizer";
    /** The default time a batch may wait for its result before the status reports a stall. */
    public static final double DEFAULT_STALL_LIMIT_SECONDS = 0.5;
    /** The default backlog limit: 0.5 s of a 50 Hz loop. */
    public static final int DEFAULT_BACKLOG_LIMIT = 25;
    /** How long an export, an estimation report or the warnings wait for the program's answer before they give the answer without one. */
    public static final double REQUEST_TIMEOUT_SECONDS = 2.0;
    /**
     * How many batches are held for a program that has not started their session yet. With more, the session's first batches would have
     * to be dropped, so the session is given up instead.
     */
    static final int MAXIMUM_HELD_BATCHES = 500;
    /**
     * How many batches are remembered as waiting for their results, far above any limit the status reports. A program that goes silent
     * never answers, and without a limit they would fill the memory.
     */
    static final int MAXIMUM_WAITING_BATCHES = 1024;
    /** How many held batches are sent in one {@link #getStatus()} once the program has started their session. */
    private static final int HELD_BATCHES_SENT_PER_STATUS = 50;

    private final NetworkTableInstance instance;
    private final RawPublisher
            startPublisher,
            batchPublisher,
            requestPublisher;
    private final RawSubscriber
            resultSubscriber,
            responseSubscriber,
            stateSubscriber;
    private final double stallLimitSeconds;
    private final int backlogLimit;
    private final LongSupplier nanosecondClock;
    private final SecureRandom random = new SecureRandom();
    /** The batches submitted and not answered yet, oldest first. */
    private final ArrayDeque<WaitingBatch> waitingBatches = new ArrayDeque<>();
    /**
     * The batch messages of a session the program has not started yet, sent once it has: NetworkTables only delivers a value to a
     * subscriber it already knows, and the program's subscriptions surely reached the robot once it answered the session's start.
     */
    private final ArrayDeque<byte[]> heldBatches = new ArrayDeque<>();
    /** The requests of a session the program has not started yet, sent after its held batches. */
    private final ArrayDeque<HeldRequest> heldRequests = new ArrayDeque<>();
    private final Map<Long, PendingRequest> pendingRequests = new HashMap<>();
    private final SolveTimeWindow roundTripTimes = new SolveTimeWindow();
    private final BatchFileRecorder batchFile = new BatchFileRecorder();
    private long sessionID = 0;
    private byte[]
            configMessage = null,
            mapMessage = null;
    private GTSAMLocalizerResult latestResult = null;
    private SubmitReport latestSubmitReport = SubmitReport.TAKEN;
    private boolean hasProgramStartedSession = false;
    /** The run of the program that started the session; another one means the program restarted. */
    private long programInstanceID = 0;
    /** Whether the session cannot go on, so nothing of it is sent anymore, and its batches are dropped until robot code starts a new one. */
    private boolean isSessionLost = false;
    private FaultCode faultCode = FaultCode.NONE;
    private String faultMessage = "";
    private long nextRequestID = 1;
    private long
            droppedVisionCycleCount = 0,
            droppedBatchCount = 0;
    private boolean isClosed = false;

    private static String toText(byte[] payload) {
        return new String(payload, StandardCharsets.UTF_8);
    }

    private static List<String> toLines(byte[] payload) {
        final String text = toText(payload);
        return text.isEmpty() ? List.of() : List.copyOf(Arrays.asList(text.split("\n")));
    }

    private static double secondsBetween(long startNanos, long endNanos) {
        return (endNanos - startNanos) / 1e9;
    }

    /**
     * @param instance          the robot's NetworkTables instance, normally {@code NetworkTableInstance.getDefault()}
     * @param name              the localizer's name, the program's --name, so one robot can run more than one
     * @param stallLimitSeconds how long a batch may wait for its result before the status reports a stall
     * @param backlogLimit      from this many batches waiting for their results on, submitted batches lose their tag frames and pose
     *                          candidates; while more than this many wait, the status reports an overload
     * @param nanosecondClock   the clock that times the limits, in nanoseconds, such as {@code System::nanoTime}
     */
    public GTSAMCoprocessorRunner(NetworkTableInstance instance, String name, double stallLimitSeconds, int backlogLimit,
                                  LongSupplier nanosecondClock) {
        this.instance = instance;
        this.stallLimitSeconds = stallLimitSeconds;
        this.backlogLimit = backlogLimit;
        this.nanosecondClock = nanosecondClock;
        final String prefix = CoprocessorMessages.TOPIC_PREFIX + name + "/";
        // Every value is sent, in order and without delay, even when two are the same: each batch and each result counts.
        final PubSubOption[] everyValue = {PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true),
                PubSubOption.pollStorage(CoprocessorMessages.POLL_STORAGE), PubSubOption.periodic(CoprocessorMessages.SEND_PERIOD_SECONDS)};
        startPublisher = instance.getRawTopic(prefix + CoprocessorMessages.START_TOPIC).publish(CoprocessorMessages.TYPE_STRING);
        batchPublisher = instance.getRawTopic(prefix + CoprocessorMessages.BATCH_TOPIC).publish(CoprocessorMessages.TYPE_STRING, everyValue);
        requestPublisher = instance.getRawTopic(prefix + CoprocessorMessages.REQUEST_TOPIC).publish(CoprocessorMessages.TYPE_STRING, everyValue);
        resultSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.RESULT_TOPIC)
                .subscribe(CoprocessorMessages.TYPE_STRING, new byte[0], everyValue);
        responseSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.RESPONSE_TOPIC)
                .subscribe(CoprocessorMessages.TYPE_STRING, new byte[0], everyValue);
        stateSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.STATE_TOPIC).subscribe(CoprocessorMessages.TYPE_STRING, new byte[0]);
    }

    /**
     * Creates a runner with the default name, stall limit and backlog limit.
     *
     * @param instance the robot's NetworkTables instance, normally {@code NetworkTableInstance.getDefault()}
     */
    public GTSAMCoprocessorRunner(NetworkTableInstance instance) {
        this(instance, DEFAULT_NAME, DEFAULT_STALL_LIMIT_SECONDS, DEFAULT_BACKLOG_LIMIT, System::nanoTime);
    }

    @Override
    public void start(GTSAMLocalizerConfig config, String mapText) {
        if (isClosed)
            return;
        try {
            configMessage = WireFormat.encodeConfig(config);
            mapMessage = WireFormat.encodeMap(mapText);
        } catch (Throwable throwable) {
            setFault(FaultCode.UNEXPECTED_EXCEPTION, "The config could not be encoded: " + throwable);
            return;
        }
        sessionID = createSessionID();
        latestResult = null;
        latestSubmitReport = SubmitReport.TAKEN;
        waitingBatches.clear();
        heldBatches.clear();
        giveUpHeldRequests();
        hasProgramStartedSession = false;
        isSessionLost = false;
        setFault(FaultCode.NONE, "");
        batchFile.write(configMessage);
        batchFile.write(mapMessage);
        send(startPublisher, CoprocessorMessages.encode(new CoprocessorMessages.Start(sessionID, configMessage, mapMessage)));
    }

    @Override
    public SubmitReport submit(GTSAMCycleBatch batch) {
        latestSubmitReport = sendOrHold(batch);
        return latestSubmitReport;
    }

    @Override
    public RunnerStatus getStatus() {
        final long now = nanosecondClock.getAsLong();
        if (!isClosed) {
            readState();
            sendHeldMessages();
            readResults(now);
            readResponses(now);
        }
        final boolean isStalled = !waitingBatches.isEmpty() && secondsBetween(waitingBatches.peekFirst().sentNanos(), now) > stallLimitSeconds;
        final boolean isOverloaded = waitingBatches.size() > backlogLimit;
        final SolveTimeWindow.Statistics roundTrips = roundTripTimes.getStatistics();
        return new RunnerStatus(latestResult, isStalled, isOverloaded, waitingBatches.size(), roundTrips.meanSeconds(), roundTrips.p99Seconds(),
                roundTrips.maximumSeconds(), droppedVisionCycleCount, droppedBatchCount, faultCode, faultMessage, batchFile.getError(),
                latestSubmitReport.wasBatchDropped(), latestSubmitReport.wasVisionDropped());
    }

    @Override
    public CompletableFuture<String> exportMap() {
        return request(CoprocessorMessages.RequestKind.EXPORT_MAP, GTSAMCoprocessorRunner::toText, "");
    }

    @Override
    public CompletableFuture<String> exportLayoutJson() {
        return request(CoprocessorMessages.RequestKind.EXPORT_LAYOUT_JSON, GTSAMCoprocessorRunner::toText, "");
    }

    @Override
    public CompletableFuture<String> exportCalibrationJson() {
        return request(CoprocessorMessages.RequestKind.EXPORT_CALIBRATION_JSON, GTSAMCoprocessorRunner::toText, "");
    }

    @Override
    public CompletableFuture<EstimationReport> createEstimationReport() {
        return request(CoprocessorMessages.RequestKind.ESTIMATION_REPORT,
                payload -> WireFormat.decodeResult(payload).estimationReport().orElse(null), null);
    }

    @Override
    public CompletableFuture<List<String>> getWarnings() {
        return request(CoprocessorMessages.RequestKind.WARNINGS, GTSAMCoprocessorRunner::toLines, List.of());
    }

    /**
     * Writes the batch file here, on the robot, which has every input; the coprocessor writes nothing.
     */
    @Override
    public void startWritingBatches(Path path) {
        if (isClosed)
            return;
        batchFile.start(path);
        if (configMessage != null) {
            batchFile.write(configMessage);
            batchFile.write(mapMessage);
        }
    }

    /**
     * For tests: the program honors it only when it was started with {@code --allow-fault-injection}.
     */
    @Override
    public void injectNativeFault() {
        request(CoprocessorMessages.RequestKind.INJECT_FAULT, payload -> payload, null);
    }

    @Override
    public void close() {
        if (isClosed)
            return;
        isClosed = true;
        for (PendingRequest request : pendingRequests.values())
            request.future().complete(null);
        pendingRequests.clear();
        giveUpHeldRequests();
        startPublisher.close();
        batchPublisher.close();
        requestPublisher.close();
        resultSubscriber.close();
        responseSubscriber.close();
        stateSubscriber.close();
        batchFile.close();
    }

    /**
     * @return a session ID no session of this runner had before: random, so it differs from another robot program's sessions too, and
     * never 0, which means no session
     */
    private long createSessionID() {
        long newSessionID;
        do {
            newSessionID = random.nextLong();
        } while (newSessionID == 0 || newSessionID == sessionID);
        return newSessionID;
    }

    /**
     * Sends a batch to the program, or holds it until the program has started the session. When the program has fallen behind, the batch
     * goes without its tag frames and pose candidates; the batches held for a program that has not started yet are no sign of that.
     */
    private SubmitReport sendOrHold(GTSAMCycleBatch batch) {
        if (isClosed || sessionID == 0 || isSessionLost)
            return dropBatch();
        final boolean shouldDropVision = !isHoldingBatches() && waitingBatches.size() >= backlogLimit;
        final GTSAMCycleBatch batchToSolve = shouldDropVision ? batch.createWithoutVision() : batch;
        final byte[] batchMessage;
        try {
            batchMessage = WireFormat.encodeBatchWithoutModuleReadings(batchToSolve);
        } catch (Throwable throwable) {
            setFault(FaultCode.UNEXPECTED_EXCEPTION, "A batch could not be encoded: " + throwable);
            return dropBatch();
        }
        if (isHoldingBatches() && heldBatches.size() >= MAXIMUM_HELD_BATCHES) {
            // A localizer that started without its first batches would never get robot code's reset. The batches still waiting keep the
            // status stalled, and once the program is there, a fault asks for a restart.
            giveUpSession();
            return dropBatch();
        }
        if (batchFile.isWriting())
            batchFile.write(WireFormat.encodeBatch(batchToSolve));
        if (shouldDropVision)
            droppedVisionCycleCount++;
        final byte[] message = CoprocessorMessages.encode(new CoprocessorMessages.Batch(sessionID, batchMessage));
        if (isHoldingBatches())
            heldBatches.addLast(message);
        else
            send(batchPublisher, message);
        waitingBatches.addLast(new WaitingBatch(batch.getCycleID(), nanosecondClock.getAsLong()));
        if (waitingBatches.size() > MAXIMUM_WAITING_BATCHES)
            waitingBatches.pollFirst();
        return new SubmitReport(shouldDropVision, false);
    }

    private SubmitReport dropBatch() {
        droppedBatchCount++;
        return SubmitReport.BATCH_DROPPED;
    }

    /**
     * Whether batches wait here instead of being sent: until the program has started the session, and then until the batches held so far
     * are sent, so the program gets them in order.
     */
    private boolean isHoldingBatches() {
        return !hasProgramStartedSession || !heldBatches.isEmpty();
    }

    /**
     * Gives up the session: what is held for the program is dropped, and nothing is sent anymore. Its requests are completed last, since
     * that may run robot code that starts a new session.
     */
    private void giveUpSession() {
        isSessionLost = true;
        droppedBatchCount += heldBatches.size();
        heldBatches.clear();
        giveUpHeldRequests();
    }

    private void giveUpHeldRequests() {
        // Completing a future runs the robot code that waits for it, which may make another request.
        final List<HeldRequest> requests = List.copyOf(heldRequests);
        heldRequests.clear();
        for (HeldRequest request : requests)
            request.future().complete(null);
    }

    private void readState() {
        final byte[] message = stateSubscriber.get();
        if (message.length == 0)
            return;
        final CoprocessorMessages.State state = CoprocessorMessages.decodeState(message).orElse(null);
        if (state == null) {
            reportUnreadableState(message);
            return;
        }
        if (!state.libraryVersion().equals(GTSAMLocalizerVersion.VERSION)) {
            setFault(FaultCode.NATIVE_LIBRARY_UNAVAILABLE, "The coprocessor runs GTSAMLocalizer " + state.libraryVersion() +
                    ", and robot code " + GTSAMLocalizerVersion.VERSION + "; install the same version on both");
            return;
        }
        if (hasProgramStartedSession && state.instanceID() != programInstanceID) {
            reportLostSession("The coprocessor program restarted and lost the localizer's history; restart the localizer");
            return;
        }
        // One run of the program publishes its states in order, so another session here means it dropped this one, not that it is old.
        if (hasProgramStartedSession && state.sessionID() != sessionID) {
            reportLostSession("The coprocessor program dropped the localizer for another robot program's, which uses the same localizer name; " +
                    "restart the localizer");
            return;
        }
        // A session the program does not run yet is still on its way to it.
        if (sessionID == 0 || state.sessionID() != sessionID)
            return;
        hasProgramStartedSession = true;
        programInstanceID = state.instanceID();
        if (!state.startError().isEmpty())
            reportCreationFailure(state.startError());
        else if (isSessionLost)
            reportLostSession("The coprocessor program started after the localizer's first batches were dropped; restart the localizer");
    }

    /**
     * A state that cannot be read comes from a program whose messages have another format, which is another library version.
     */
    private void reportUnreadableState(byte[] message) {
        final CoprocessorMessages.StateVersion version = CoprocessorMessages.decodeStateVersion(message).orElse(null);
        final String programVersion = version == null ? "another GTSAMLocalizer version" :
                "GTSAMLocalizer " + version.libraryVersion() + " (message format " + version.formatVersion() + ")";
        setFault(FaultCode.NATIVE_LIBRARY_UNAVAILABLE, "The coprocessor's messages cannot be read: it runs " + programVersion +
                ", and robot code " + GTSAMLocalizerVersion.VERSION + " (message format " + CoprocessorMessages.FORMAT_VERSION +
                "); install the same version on both");
    }

    private void reportCreationFailure(String message) {
        setFault(FaultCode.CREATE_FAILED, message);
        giveUpSession();
    }

    private void reportLostSession(String message) {
        if (faultCode == FaultCode.NONE)
            setFault(FaultCode.NATIVE_CALL_FAILED, message);
        giveUpSession();
    }

    /**
     * Sends held batches once the program has started their session, a limited number per call, so a long hold is not one burst, and then
     * the held requests.
     */
    private void sendHeldMessages() {
        if (!hasProgramStartedSession || (heldBatches.isEmpty() && heldRequests.isEmpty()))
            return;
        for (int i = 0; i < HELD_BATCHES_SENT_PER_STATUS && !heldBatches.isEmpty(); i++)
            batchPublisher.set(heldBatches.pollFirst());
        while (heldBatches.isEmpty() && !heldRequests.isEmpty()) {
            final HeldRequest request = heldRequests.pollFirst();
            publishRequest(request.kind(), request.future());
        }
        instance.flush();
    }

    private void readResults(long now) {
        for (TimestampedRaw value : resultSubscriber.readQueue()) {
            final CoprocessorMessages.Result message = CoprocessorMessages.decodeResult(value.value).orElse(null);
            if (message == null || message.sessionID() != sessionID || isSessionLost)
                continue;
            final GTSAMLocalizerResult result;
            try {
                result = WireFormat.decodeResult(message.resultMessage());
            } catch (RuntimeException exception) {
                setFault(FaultCode.NATIVE_CALL_FAILED, "A result from the coprocessor could not be read: " + exception);
                continue;
            }
            latestResult = result;
            if (result.isCreationFault())
                reportCreationFailure(result.faultMessage());
            answerBatch(result.cycleID(), now);
        }
    }

    /**
     * Takes the answered batch off the waiting ones. The program answers every batch with a result of its own, in order, however far
     * behind it is, and NetworkTables keeps that order. So a result that skips waiting batches proves that some of them, or their results,
     * were lost, as when the connection was down: NetworkTables then sends only the newest value again. The localizer may lack their
     * odometry, or a reset among them, so the session is given up. A result of a batch that is not waiting, such as one that comes twice,
     * changes nothing.
     */
    private void answerBatch(long cycleID, long now) {
        if (!isWaiting(cycleID))
            return;
        long lostBatchCount = 0;
        while (waitingBatches.peekFirst().cycleID() != cycleID) {
            waitingBatches.pollFirst();
            lostBatchCount++;
        }
        roundTripTimes.add(secondsBetween(waitingBatches.pollFirst().sentNanos(), now));
        if (lostBatchCount > 0) {
            droppedBatchCount += lostBatchCount;
            reportLostSession(lostBatchCount + " batches or their results were lost on the way to or from the coprocessor; restart the localizer");
        }
    }

    private boolean isWaiting(long cycleID) {
        for (WaitingBatch waiting : waitingBatches)
            if (waiting.cycleID() == cycleID)
                return true;
        return false;
    }

    private void readResponses(long now) {
        for (TimestampedRaw value : responseSubscriber.readQueue()) {
            final CoprocessorMessages.Response response = CoprocessorMessages.decodeResponse(value.value).orElse(null);
            if (response == null || response.sessionID() != sessionID)
                continue;
            final PendingRequest request = pendingRequests.remove(response.requestID());
            if (request != null)
                request.future().complete(response.payload());
        }
        giveUpOldRequests(now);
    }

    private void giveUpOldRequests(long now) {
        final List<PendingRequest> oldRequests = pendingRequests.values().stream()
                .filter(request -> secondsBetween(request.sentNanos(), now) > REQUEST_TIMEOUT_SECONDS).toList();
        // Completing a future runs the robot code that waits for it, which may make another request, so all are removed first.
        pendingRequests.values().removeAll(oldRequests);
        for (PendingRequest request : oldRequests)
            request.future().complete(null);
    }

    /**
     * Sends a request to the program, or holds it until the program has started the session.
     *
     * @param decode        turns the answer's payload into the value
     * @param answerWithout the value when no answer comes, or it cannot be decoded
     * @return the value, once a later {@link #getStatus()} has read the answer
     */
    private <T> CompletableFuture<T> request(CoprocessorMessages.RequestKind kind, Function<byte[], T> decode, T answerWithout) {
        if (isClosed || sessionID == 0)
            return CompletableFuture.completedFuture(answerWithout);
        final CompletableFuture<byte[]> future = new CompletableFuture<>();
        if (isSessionLost)
            future.complete(null);
        else if (isHoldingBatches())
            heldRequests.addLast(new HeldRequest(kind, future));
        else {
            publishRequest(kind, future);
            instance.flush();
        }
        return future.thenApply(payload -> {
            if (payload == null)
                return answerWithout;
            try {
                return decode.apply(payload);
            } catch (RuntimeException exception) {
                return answerWithout;
            }
        });
    }

    private void publishRequest(CoprocessorMessages.RequestKind kind, CompletableFuture<byte[]> future) {
        final long requestID = nextRequestID++;
        pendingRequests.put(requestID, new PendingRequest(future, nanosecondClock.getAsLong()));
        requestPublisher.set(CoprocessorMessages.encode(new CoprocessorMessages.Request(sessionID, requestID, kind)));
    }

    /**
     * Publishes a message and has NetworkTables send it now: left alone, a robot's NetworkTables sends what robot code published only
     * every 100 ms, which would add that much to every result's age. NetworkTables limits how often it flushes by itself.
     */
    private void send(RawPublisher publisher, byte[] message) {
        publisher.set(message);
        instance.flush();
    }

    private void setFault(FaultCode code, String message) {
        faultCode = code;
        faultMessage = message;
    }

    private record WaitingBatch(long cycleID, long sentNanos) {
    }

    private record PendingRequest(CompletableFuture<byte[]> future, long sentNanos) {
    }

    private record HeldRequest(CoprocessorMessages.RequestKind kind, CompletableFuture<byte[]> future) {
    }
}
