package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMLocalizer;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.RawPublisher;
import edu.wpi.first.networktables.RawSubscriber;
import edu.wpi.first.networktables.TimestampedRaw;

import java.util.ArrayList;
import java.util.List;

/**
 * The coprocessor program's side of the messages, for tests of the runner without the program or a network: it shares the runner's
 * NetworkTables instance, and a test moves it one step at a time, so the test decides what the runner sees and when. Its results come from
 * a real localizer.
 */
final class InProcessCoprocessor implements AutoCloseable {
    private final RawSubscriber
            startSubscriber,
            batchSubscriber,
            requestSubscriber;
    private final RawPublisher
            resultPublisher,
            responsePublisher,
            statePublisher;
    private GTSAMLocalizer localizer = null;
    private long sessionID = 0;
    private long heartbeat = 0;

    InProcessCoprocessor(NetworkTableInstance instance, String name) {
        final String prefix = CoprocessorMessages.TOPIC_PREFIX + name + "/";
        final PubSubOption[] everyValue = {PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true),
                PubSubOption.pollStorage(CoprocessorMessages.POLL_STORAGE), PubSubOption.periodic(CoprocessorMessages.SEND_PERIOD_SECONDS)};
        startSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.START_TOPIC)
                .subscribe(CoprocessorMessages.TYPE_STRING, new byte[0], everyValue);
        batchSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.BATCH_TOPIC)
                .subscribe(CoprocessorMessages.TYPE_STRING, new byte[0], everyValue);
        requestSubscriber = instance.getRawTopic(prefix + CoprocessorMessages.REQUEST_TOPIC)
                .subscribe(CoprocessorMessages.TYPE_STRING, new byte[0], everyValue);
        resultPublisher = instance.getRawTopic(prefix + CoprocessorMessages.RESULT_TOPIC).publish(CoprocessorMessages.TYPE_STRING, everyValue);
        responsePublisher = instance.getRawTopic(prefix + CoprocessorMessages.RESPONSE_TOPIC).publish(CoprocessorMessages.TYPE_STRING, everyValue);
        statePublisher = instance.getRawTopic(prefix + CoprocessorMessages.STATE_TOPIC).publish(CoprocessorMessages.TYPE_STRING);
    }

    /**
     * Starts the session of robot code's newest start message with a new localizer, as a run of the program with this instance ID, and
     * publishes the state that says so.
     *
     * @return the session
     */
    long startSession(long instanceID) {
        final byte[] message = startSubscriber.get();
        final CoprocessorMessages.Start start = CoprocessorMessages.decodeStart(message).orElseThrow();
        if (localizer != null)
            localizer.close();
        localizer = new GTSAMLocalizer(start.configMessage(), start.mapMessage());
        sessionID = start.sessionID();
        publishState(instanceID, "");
        return sessionID;
    }

    /**
     * Publishes the state of a run of the program with this instance ID, for the session it has.
     */
    void publishState(long instanceID, String startError) {
        publishStateMessage(CoprocessorMessages.encode(
                new CoprocessorMessages.State(GTSAMLocalizerVersion.VERSION, instanceID, sessionID, ++heartbeat, startError)));
    }

    /**
     * Ends the session without starting another, as this run of the program does for a start message it cannot read, and publishes the
     * state that says so.
     */
    void dropSession(long instanceID) {
        sessionID = 0;
        publishState(instanceID, "");
    }

    void publishStateMessage(byte[] message) {
        statePublisher.set(message);
    }

    /**
     * Solves the batches that came, in order, and publishes their results. The runner sends batches only of a session the program has
     * started, so a batch of another session fails the test.
     *
     * @return the cycle IDs of the batches that came
     */
    List<Long> solveBatches() {
        final List<Long> cycleIDs = new ArrayList<>();
        for (TimestampedRaw value : batchSubscriber.readQueue()) {
            final CoprocessorMessages.Batch batch = CoprocessorMessages.decodeBatch(value.value).orElseThrow();
            if (batch.sessionID() != sessionID)
                throw new AssertionError("A batch of session " + batch.sessionID() + " came while session " + sessionID + " runs");
            final byte[] resultMessage = localizer.processMessage(batch.batchMessage());
            cycleIDs.add(WireFormat.decodeResult(resultMessage).cycleID());
            publishResult(sessionID, resultMessage);
        }
        return cycleIDs;
    }

    /**
     * @return the batch message that came last, as the localizer gets it
     */
    byte[] getNewestBatchMessage() {
        return CoprocessorMessages.decodeBatch(batchSubscriber.get()).orElseThrow().batchMessage();
    }

    void publishResult(long sessionID, byte[] resultMessage) {
        resultPublisher.set(CoprocessorMessages.encode(new CoprocessorMessages.Result(sessionID, resultMessage)));
    }

    /**
     * @return the requests that came since the last call
     */
    List<CoprocessorMessages.Request> readRequests() {
        final List<CoprocessorMessages.Request> requests = new ArrayList<>();
        for (TimestampedRaw value : requestSubscriber.readQueue())
            requests.add(CoprocessorMessages.decodeRequest(value.value).orElseThrow());
        return requests;
    }

    void publishResponse(CoprocessorMessages.Response response) {
        responsePublisher.set(CoprocessorMessages.encode(response));
    }

    @Override
    public void close() {
        if (localizer != null)
            localizer.close();
        startSubscriber.close();
        batchSubscriber.close();
        requestSubscriber.close();
        resultPublisher.close();
        responsePublisher.close();
        statePublisher.close();
    }
}
