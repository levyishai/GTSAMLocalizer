package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.wireformat.BatchFileWriter;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawPublisher;
import edu.wpi.first.networktables.RawSubscriber;
import edu.wpi.first.networktables.TimestampedRaw;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.security.SecureRandom;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.function.Function;
import java.util.function.LongSupplier;

/**
 * Runs the localizer on a coprocessor, such as a Rubik Pi 3, that runs the {@code gtsamlocalizer-coprocessor} program: each cycle's batch goes
 * to it over NetworkTables, and its result comes back, usually a cycle later. The robot's CPU then does none of the solving, which matters
 * most on a RoboRIO and while learning the field or the cameras. Every input still passes through robot code, so its log holds them all,
 * and both replay modes work as with the other runners.
 * <p>
 * The status reports a stall while results stop coming (the network or the coprocessor is down) and a fault when the coprocessor
 * restarted, which lost the localizer's history: {@link GTSAMFallbackPolicy} then uses the other pose source and asks for a restart, which
 * sends the config, the map and robot code's reset again. A coprocessor that runs another library version never starts a localizer.
 * <p>
 * Like the other runners, call every method from one thread, normally the robot's main loop; the results are read in {@link #getStatus()}.
 */
public class GTSAMCoprocessorRunner implements GTSAMLocalizerRunner {
    /** The default name, which the program uses when started without --name. */
    public static final String DEFAULT_NAME = "localizer";
    /** The default time a batch may wait for its result before the status reports a stall. */
    public static final double DEFAULT_STALL_LIMIT_SECONDS = 0.5;
    /** The default number of batches waiting for results above which the status reports an overload. */
    public static final int DEFAULT_BACKLOG_LIMIT = 25;
    /** How long a request waits for its answer before it gives the empty answer. */
    private static final double REQUEST_TIMEOUT_SECONDS = 2.0;
    /** How many batches wait for the program to start their session, at most: 10 seconds of a 50 Hz loop; older ones are dropped. */
    private static final int MAXIMUM_BATCHES_BEFORE_START = 500;
    /** How many recent round trips the solve-time statistics cover: 5 seconds of a 50 Hz loop. */
    private static final int ROUND_TRIP_WINDOW = 250;

    private final RawPublisher startPublisher, batchPublisher, requestPublisher;
    private final RawSubscriber resultSubscriber, responseSubscriber, stateSubscriber;
    private final double stallLimitSeconds;
    private final int backlogLimit;
    private final LongSupplier nanosecondClock;
    private final SecureRandom random = new SecureRandom();

    private long sessionID = 0;
    private byte[] configMessage = null, mapMessage = null;
    private GTSAMLocalizerResult latestResult = null;
    private byte[] latestResultMessage = null;
    /** The batches sent and not answered yet, as {cycle ID, time sent}, oldest first. */
    private final ArrayDeque<long[]> waitingBatches = new ArrayDeque<>();
    /**
     * The batches of a session the program has not started yet, sent once it has: NetworkTables only delivers a value to a subscriber it
     * already knows, and the program's subscriptions surely reached the robot once it answered the session's start.
     */
    private final ArrayDeque<byte[]> batchesBeforeStart = new ArrayDeque<>();
    private final double[] recentRoundTripsSeconds = new double[ROUND_TRIP_WINDOW];
    private long roundTripCount = 0;
    private long acknowledgedHeartbeat = 0;
    private boolean hasAcknowledgedSession = false;
    private FaultCode faultCode = FaultCode.NONE;
    private String faultMessage = "";
    private long nextRequestID = 1;
    private final Map<Long, PendingRequest> pendingRequests = new HashMap<>();
    private BatchFileWriter batchFileWriter = null;
    private String batchFileError = "";
    private long droppedBatchCount = 0;
    private boolean isClosed = false;

    private record PendingRequest(CompletableFuture<byte[]> future, long sentNanos) {
    }

    /**
     * Creates a runner with the default name, stall limit and backlog limit.
     *
     * @param instance the robot's NetworkTables instance, normally {@code NetworkTableInstance.getDefault()}
     */
    public GTSAMCoprocessorRunner(NetworkTableInstance instance) {
        this(instance, DEFAULT_NAME, DEFAULT_STALL_LIMIT_SECONDS, DEFAULT_BACKLOG_LIMIT, System::nanoTime);
    }

    /**
     * @param instance          the robot's NetworkTables instance, normally {@code NetworkTableInstance.getDefault()}
     * @param name              the localizer's name, the program's --name, so one robot can run more than one
     * @param stallLimitSeconds how long a batch may wait for its result before the status reports a stall
     * @param backlogLimit      how many batches may wait for their results before the status reports an overload
     * @param nanosecondClock   the clock that times the limits, in nanoseconds, such as {@code System::nanoTime}
     */
    public GTSAMCoprocessorRunner(NetworkTableInstance instance, String name, double stallLimitSeconds, int backlogLimit,
                                  LongSupplier nanosecondClock) {
        this.stallLimitSeconds = stallLimitSeconds;
        this.backlogLimit = backlogLimit;
        this.nanosecondClock = nanosecondClock;
        final String prefix = "/GTSAMLocalizer/" + name + "/";
        // Every value is sent, in order, even when two are the same: each batch and each result counts.
        final PubSubOption[] everyValue = {PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(1024)};
        startPublisher = instance.getRawTopic(prefix + CoprocessorMessages.START_TOPIC).publish(CoprocessorMessages.TYPE_STRING);
        batchPublisher = instance.getRawTopic(prefix + CoprocessorMessages.BATCH_TOPIC).publish(CoprocessorMessages.TYPE_STRING, everyValue);
        requestPublisher = instance.getRawTopic(prefix + CoprocessorMessages.REQUEST_TOPIC).publish(CoprocessorMessages.TYPE_STRING, everyValue);
        resultSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.RESULT_TOPIC)
                .subscribe(CoprocessorMessages.TYPE_STRING, new byte[0], everyValue);
        responseSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.RESPONSE_TOPIC)
                .subscribe(CoprocessorMessages.TYPE_STRING, new byte[0], everyValue);
        stateSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.STATE_TOPIC).subscribe(CoprocessorMessages.TYPE_STRING, new byte[0]);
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
        long newSessionID;
        do {
            newSessionID = random.nextLong();
        } while (newSessionID == 0 || newSessionID == sessionID);
        sessionID = newSessionID;
        latestResult = null;
        latestResultMessage = null;
        waitingBatches.clear();
        batchesBeforeStart.clear();
        hasAcknowledgedSession = false;
        faultCode = FaultCode.NONE;
        faultMessage = "";
        writeToBatchFile(configMessage);
        writeToBatchFile(mapMessage);
        startPublisher.set(CoprocessorMessages.encodeStart(sessionID, configMessage, mapMessage));
    }

    @Override
    public SubmitReport submit(GTSAMCycleBatch batch) {
        if (isClosed || sessionID == 0) {
            droppedBatchCount++;
            return new SubmitReport(false, true);
        }
        final byte[] batchMessage;
        try {
            batchMessage = WireFormat.encodeBatch(batch);
        } catch (Throwable throwable) {
            setFault(FaultCode.UNEXPECTED_EXCEPTION, "A batch could not be encoded: " + throwable);
            droppedBatchCount++;
            return new SubmitReport(false, true);
        }
        writeToBatchFile(batchMessage);
        final byte[] message = CoprocessorMessages.encodeBatch(sessionID, batchMessage);
        if (hasAcknowledgedSession)
            batchPublisher.set(message);
        else
            holdUntilStarted(message);
        waitingBatches.addLast(new long[]{batch.getCycleID(), nanosecondClock.getAsLong()});
        return new SubmitReport(false, false);
    }

    @Override
    public RunnerStatus getStatus() {
        final long now = nanosecondClock.getAsLong();
        readState();
        readResults(now);
        readResponses(now);
        final boolean isWaitingTooLong = !waitingBatches.isEmpty() && secondsBetween(waitingBatches.peekFirst()[1], now) > stallLimitSeconds;
        final boolean isOverloaded = waitingBatches.size() > backlogLimit;
        final int count = (int) Math.min(roundTripCount, ROUND_TRIP_WINDOW);
        final double[] roundTrips = Arrays.copyOf(recentRoundTripsSeconds, count);
        Arrays.sort(roundTrips);
        final double mean = count == 0 ? 0 : Arrays.stream(roundTrips).sum() / count;
        final double p99 = count == 0 ? 0 : roundTrips[(int) Math.ceil(0.99 * count) - 1];
        final double maximum = count == 0 ? 0 : roundTrips[count - 1];
        return new RunnerStatus(latestResult, latestResultMessage, isWaitingTooLong, isOverloaded, waitingBatches.size(), mean, p99, maximum, 0,
                droppedBatchCount, faultCode, faultMessage, batchFileError);
    }

    private void holdUntilStarted(byte[] message) {
        batchesBeforeStart.addLast(message);
        if (batchesBeforeStart.size() > MAXIMUM_BATCHES_BEFORE_START) {
            batchesBeforeStart.pollFirst();
            waitingBatches.pollFirst();
            droppedBatchCount++;
        }
    }

    private void readState() {
        final byte[] value = stateSubscriber.get();
        if (value.length == 0)
            return;
        final CoprocessorMessages.State state = CoprocessorMessages.decodeState(value).orElse(null);
        if (state == null)
            return;
        final boolean isNew = state.heartbeat() != acknowledgedHeartbeat;
        if (!state.libraryVersion().equals(GTSAMLocalizerVersion.VERSION)) {
            setFault(FaultCode.NATIVE_LIBRARY_UNAVAILABLE, "The coprocessor runs GTSAMLocalizer " + state.libraryVersion() + ", and robot code " +
                    GTSAMLocalizerVersion.VERSION + "; install the same version on both");
            return;
        }
        if (sessionID == 0 || state.sessionID() != sessionID) {
            // A session the program ran and then lost means it restarted; a session it never ran yet is still on its way.
            if (hasAcknowledgedSession && isNew && faultCode == FaultCode.NONE)
                setFault(FaultCode.NATIVE_CALL_FAILED, "The coprocessor restarted and lost the localizer; restart it");
            acknowledgedHeartbeat = state.heartbeat();
            return;
        }
        if (!state.startError().isEmpty()) {
            setFault(FaultCode.CREATE_FAILED, state.startError());
        } else if (hasAcknowledgedSession && state.heartbeat() < acknowledgedHeartbeat && faultCode == FaultCode.NONE) {
            // The program counts its heartbeats from its own start, so a count that went back means it restarted, and started this session
            // again from robot code's start message, without the history before.
            setFault(FaultCode.NATIVE_CALL_FAILED, "The coprocessor restarted and lost the localizer's history; restart it");
        }
        hasAcknowledgedSession = true;
        acknowledgedHeartbeat = state.heartbeat();
        while (!batchesBeforeStart.isEmpty())
            batchPublisher.set(batchesBeforeStart.pollFirst());
    }

    private void readResults(long now) {
        for (TimestampedRaw value : resultSubscriber.readQueue()) {
            final CoprocessorMessages.Result result = CoprocessorMessages.decodeResult(value.value).orElse(null);
            if (result == null || result.sessionID() != sessionID)
                continue;
            try {
                latestResult = WireFormat.decodeResult(result.resultMessage());
                latestResultMessage = result.resultMessage();
            } catch (RuntimeException exception) {
                setFault(FaultCode.NATIVE_CALL_FAILED, "A result from the coprocessor could not be read: " + exception);
                continue;
            }
            if (latestResult.isFaulted() && (latestResult.faultMessage().startsWith("Invalid config:") ||
                    latestResult.faultMessage().startsWith("Invalid map:")))
                setFault(FaultCode.CREATE_FAILED, latestResult.faultMessage());
            answerBatch(latestResult.cycleID(), now);
        }
    }

    private void answerBatch(long cycleID, long now) {
        while (!waitingBatches.isEmpty()) {
            final long[] waiting = waitingBatches.pollFirst();
            if (waiting[0] == cycleID) {
                recentRoundTripsSeconds[(int) (roundTripCount++ % ROUND_TRIP_WINDOW)] = secondsBetween(waiting[1], now);
                return;
            }
        }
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
        final Iterator<PendingRequest> requests = pendingRequests.values().iterator();
        while (requests.hasNext()) {
            final PendingRequest request = requests.next();
            if (secondsBetween(request.sentNanos(), now) > REQUEST_TIMEOUT_SECONDS) {
                request.future().complete(null);
                requests.remove();
            }
        }
    }

    private <T> CompletableFuture<T> request(CoprocessorMessages.RequestKind kind, Function<byte[], T> decode, T answerWithout) {
        if (isClosed || sessionID == 0)
            return CompletableFuture.completedFuture(answerWithout);
        final long requestID = nextRequestID++;
        final CompletableFuture<byte[]> future = new CompletableFuture<>();
        pendingRequests.put(requestID, new PendingRequest(future, nanosecondClock.getAsLong()));
        requestPublisher.set(CoprocessorMessages.encodeRequest(sessionID, requestID, kind));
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

    private static String toText(byte[] payload) {
        return new String(payload, StandardCharsets.UTF_8);
    }

    /**
     * The answers come back in {@link #getStatus()}, so a future completes on a later call to it, or with the empty answer if the coprocessor
     * does not answer within 2 s.
     */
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
        return request(CoprocessorMessages.RequestKind.WARNINGS, payload -> {
            final String text = toText(payload);
            return text.isEmpty() ? List.of() : List.copyOf(Arrays.asList(text.split("\n")));
        }, List.of());
    }

    /**
     * Writes the batch file here, on the robot, which has every input; the coprocessor writes nothing.
     */
    @Override
    public void startWritingBatches(Path path) {
        closeBatchFile();
        try {
            batchFileWriter = new BatchFileWriter(path);
            batchFileError = "";
            if (configMessage != null) {
                writeToBatchFile(configMessage);
                writeToBatchFile(mapMessage);
            }
        } catch (IOException exception) {
            batchFileWriter = null;
            batchFileError = exception.toString();
        }
    }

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
        startPublisher.close();
        batchPublisher.close();
        requestPublisher.close();
        resultSubscriber.close();
        responseSubscriber.close();
        stateSubscriber.close();
        closeBatchFile();
    }

    private void setFault(FaultCode code, String message) {
        faultCode = code;
        faultMessage = message;
    }

    private void writeToBatchFile(byte[] message) {
        if (batchFileWriter == null)
            return;
        try {
            batchFileWriter.writeMessage(message);
        } catch (IOException exception) {
            batchFileError = exception.toString();
            closeBatchFile();
        }
    }

    private void closeBatchFile() {
        if (batchFileWriter == null)
            return;
        try {
            batchFileWriter.close();
        } catch (IOException exception) {
            batchFileError = exception.toString();
        }
        batchFileWriter = null;
    }

    private static double secondsBetween(long startNanos, long endNanos) {
        return (endNanos - startNanos) / 1e9;
    }
}
