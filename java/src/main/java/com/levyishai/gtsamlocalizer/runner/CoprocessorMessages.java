/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

import java.io.ByteArrayOutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.Optional;

/**
 * The messages between {@link GTSAMCoprocessorRunner} and the coprocessor program, each the value of one NetworkTables topic, in the format
 * of the core's CoprocessorProtocol (core/include/gtsamlocalizer/CoprocessorProtocol.h): a magic byte, the message's kind, the format
 * version, then its fields, integers little-endian, byte strings and texts as a 32-bit length and their bytes. The golden files in
 * core/test/data/coprocessor keep both sides the same.
 * <p>
 * A message of another format version is refused whole, except for the start of a {@link State}, which keeps its layout in every version
 * ({@link #decodeStateVersion}), so each side can name the other's version when they differ.
 */
final class CoprocessorMessages {
    static final int FORMAT_VERSION = 1;
    /** Every topic is under this prefix and the localizer's name: /GTSAMLocalizer/&lt;name&gt;/&lt;topic&gt;. */
    static final String TOPIC_PREFIX = "/GTSAMLocalizer/";
    /** The topics. Robot code publishes the first three; the program the last three. */
    static final String
            START_TOPIC = "Start",
            BATCH_TOPIC = "Batches",
            REQUEST_TOPIC = "Requests",
            RESULT_TOPIC = "Results",
            RESPONSE_TOPIC = "Responses",
            STATE_TOPIC = "State";
    /** The NetworkTables type string of every topic. */
    static final String TYPE_STRING = "gtsamlocalizer";
    /** How many values a subscriber of batches, requests, results or responses keeps between two reads. */
    static final int POLL_STORAGE = 1024;
    /**
     * How long NetworkTables may hold a batch, request, result or response before it sends it, in seconds. Its default, 0.1, would add that
     * much to every result's age.
     */
    static final double SEND_PERIOD_SECONDS = 0.005;

    private static final byte MAGIC = 0x47;
    private static final byte
            START = 1,
            BATCH = 2,
            REQUEST = 3,
            RESULT = 4,
            RESPONSE = 5,
            STATE = 6;
    private static final int HEADER_SIZE = 3;

    static byte[] encode(Start message) {
        return new Writer(START).writeInt64(message.sessionID()).writeBytes(message.configMessage()).writeBytes(message.mapMessage())
                .toByteArray();
    }

    static byte[] encode(Batch message) {
        return new Writer(BATCH).writeInt64(message.sessionID()).writeBytes(message.batchMessage()).toByteArray();
    }

    static byte[] encode(Request message) {
        return new Writer(REQUEST).writeInt64(message.sessionID()).writeInt64(message.requestID()).writeUint8(message.kind().number)
                .toByteArray();
    }

    static byte[] encode(Result message) {
        return new Writer(RESULT).writeInt64(message.sessionID()).writeBytes(message.resultMessage()).toByteArray();
    }

    static byte[] encode(Response message) {
        return new Writer(RESPONSE).writeInt64(message.sessionID()).writeInt64(message.requestID()).writeUint8(message.kind().number)
                .writeBytes(message.payload()).toByteArray();
    }

    static byte[] encode(State message) {
        // The library version comes first: it is the part decodeStateVersion reads in every format version.
        return new Writer(STATE).writeString(message.libraryVersion()).writeInt64(message.instanceID()).writeInt64(message.sessionID())
                .writeInt64(message.heartbeat()).writeString(message.startError()).toByteArray();
    }

    static Optional<Start> decodeStart(byte[] bytes) {
        final Reader reader = new Reader(bytes, START);
        final Start message = new Start(reader.readInt64(), reader.readBytes(), reader.readBytes());
        return reader.isWhole() ? Optional.of(message) : Optional.empty();
    }

    static Optional<Batch> decodeBatch(byte[] bytes) {
        final Reader reader = new Reader(bytes, BATCH);
        final Batch message = new Batch(reader.readInt64(), reader.readBytes());
        return reader.isWhole() ? Optional.of(message) : Optional.empty();
    }

    static Optional<Request> decodeRequest(byte[] bytes) {
        final Reader reader = new Reader(bytes, REQUEST);
        final long sessionID = reader.readInt64(), requestID = reader.readInt64();
        final Optional<RequestKind> kind = RequestKind.fromNumber(reader.readUint8());
        return reader.isWhole() && kind.isPresent() ? Optional.of(new Request(sessionID, requestID, kind.get())) : Optional.empty();
    }

    static Optional<Result> decodeResult(byte[] bytes) {
        final Reader reader = new Reader(bytes, RESULT);
        final Result message = new Result(reader.readInt64(), reader.readBytes());
        return reader.isWhole() ? Optional.of(message) : Optional.empty();
    }

    static Optional<Response> decodeResponse(byte[] bytes) {
        final Reader reader = new Reader(bytes, RESPONSE);
        final long sessionID = reader.readInt64(), requestID = reader.readInt64();
        final Optional<RequestKind> kind = RequestKind.fromNumber(reader.readUint8());
        final byte[] payload = reader.readBytes();
        return reader.isWhole() && kind.isPresent() ? Optional.of(new Response(sessionID, requestID, kind.get(), payload)) : Optional.empty();
    }

    static Optional<State> decodeState(byte[] bytes) {
        final Reader reader = new Reader(bytes, STATE);
        final State message = new State(reader.readString(), reader.readInt64(), reader.readInt64(), reader.readInt64(), reader.readString());
        return reader.isWhole() ? Optional.of(message) : Optional.empty();
    }

    /**
     * @return the format version and library version of a State of any format version, or nothing for bytes that are not a State
     */
    static Optional<StateVersion> decodeStateVersion(byte[] bytes) {
        if (!hasHeader(bytes, STATE))
            return Optional.empty();
        final int formatVersion = Byte.toUnsignedInt(bytes[2]);
        final Reader reader = new Reader(bytes, STATE, formatVersion);
        final String libraryVersion = reader.readString();
        return reader.hasEveryField() ? Optional.of(new StateVersion(formatVersion, libraryVersion)) : Optional.empty();
    }

    private static boolean hasHeader(byte[] bytes, byte kind) {
        return bytes.length >= HEADER_SIZE && bytes[0] == MAGIC && bytes[1] == kind;
    }

    private CoprocessorMessages() {
    }

    /** A new localizer: its session and the config and map messages to create it from. */
    record Start(long sessionID, byte[] configMessage, byte[] mapMessage) {
    }

    record Batch(long sessionID, byte[] batchMessage) {
    }

    record Request(long sessionID, long requestID, RequestKind kind) {
    }

    record Result(long sessionID, byte[] resultMessage) {
    }

    /** A request's answer: the JNI library's answer to the same call, as bytes. */
    record Response(long sessionID, long requestID, RequestKind kind, byte[] payload) {
    }

    /**
     * What the program is doing: its library version, which run of the program this is (a random number it picks when it starts, never 0),
     * the session it runs (0 for none), a count that grows with each publication, and why the newest start message could not start a
     * session, if it could not.
     */
    record State(String libraryVersion, long instanceID, long sessionID, long heartbeat, String startError) {
    }

    /** The start of a State of any format version: the version it was written in, and the library that wrote it. */
    record StateVersion(int formatVersion, String libraryVersion) {
    }

    private static final class Writer {
        private final ByteArrayOutputStream bytes = new ByteArrayOutputStream();

        Writer(byte kind) {
            bytes.write(MAGIC);
            bytes.write(kind);
            bytes.write(FORMAT_VERSION);
        }

        Writer writeInt64(long value) {
            bytes.writeBytes(ByteBuffer.allocate(Long.BYTES).order(ByteOrder.LITTLE_ENDIAN).putLong(value).array());
            return this;
        }

        Writer writeUint8(byte value) {
            bytes.write(value);
            return this;
        }

        Writer writeBytes(byte[] values) {
            bytes.writeBytes(ByteBuffer.allocate(Integer.BYTES).order(ByteOrder.LITTLE_ENDIAN).putInt(values.length).array());
            bytes.writeBytes(values);
            return this;
        }

        Writer writeString(String value) {
            return writeBytes(value.getBytes(StandardCharsets.UTF_8));
        }

        byte[] toByteArray() {
            return bytes.toByteArray();
        }
    }

    /** Reads fields in order; after a field past the end it is failed, and every later read gives zeros. */
    private static final class Reader {
        private final ByteBuffer buffer;
        private boolean isOk;

        /** Reads a message of this format version. */
        Reader(byte[] bytes, byte kind) {
            this(bytes, kind, FORMAT_VERSION);
        }

        /** Reads a message of the given format version, for the fields that keep their layout in every version. */
        Reader(byte[] bytes, byte kind, int formatVersion) {
            buffer = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
            isOk = hasHeader(bytes, kind) && Byte.toUnsignedInt(bytes[2]) == formatVersion;
            if (isOk)
                buffer.position(HEADER_SIZE);
        }

        long readInt64() {
            return take(Long.BYTES) ? buffer.getLong() : 0;
        }

        byte readUint8() {
            return take(1) ? buffer.get() : 0;
        }

        byte[] readBytes() {
            if (!take(Integer.BYTES))
                return new byte[0];
            final long length = Integer.toUnsignedLong(buffer.getInt());
            if (!take(length))
                return new byte[0];
            final byte[] values = new byte[(int) length];
            buffer.get(values);
            return values;
        }

        String readString() {
            return new String(readBytes(), StandardCharsets.UTF_8);
        }

        /** Whether every field read so far was there. */
        boolean hasEveryField() {
            return isOk;
        }

        /** Whether every field was there and nothing follows them. */
        boolean isWhole() {
            return isOk && !buffer.hasRemaining();
        }

        private boolean take(long count) {
            if (!isOk || buffer.remaining() < count)
                isOk = false;
            return isOk;
        }
    }

    /** What a request asks for, with the core's numbers. */
    enum RequestKind {
        EXPORT_MAP(1),
        EXPORT_LAYOUT_JSON(2),
        EXPORT_CALIBRATION_JSON(3),
        ESTIMATION_REPORT(4),
        WARNINGS(5),
        /** For tests: the next batch fails inside the solver. The program refuses it unless it was started to allow it. */
        INJECT_FAULT(6);

        private final byte number;

        static Optional<RequestKind> fromNumber(byte number) {
            for (RequestKind kind : values())
                if (kind.number == number)
                    return Optional.of(kind);
            return Optional.empty();
        }

        RequestKind(int number) {
            this.number = (byte) number;
        }
    }
}
