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
 */
final class CoprocessorMessages {
    static final int FORMAT_VERSION = 1;
    static final String TYPE_STRING = "gtsamlocalizer";
    static final String START_TOPIC = "Start", BATCH_TOPIC = "Batches", REQUEST_TOPIC = "Requests", RESULT_TOPIC = "Results",
            RESPONSE_TOPIC = "Responses", STATE_TOPIC = "State";

    private static final byte MAGIC = 0x47;
    private static final byte START = 1, BATCH = 2, REQUEST = 3, RESULT = 4, RESPONSE = 5, STATE = 6;

    /** What a request asks for, with the core's numbers. */
    enum RequestKind {
        EXPORT_MAP(1), EXPORT_LAYOUT_JSON(2), EXPORT_CALIBRATION_JSON(3), ESTIMATION_REPORT(4), WARNINGS(5), INJECT_FAULT(6);

        private final byte number;

        RequestKind(int number) {
            this.number = (byte) number;
        }

        static Optional<RequestKind> fromNumber(byte number) {
            for (RequestKind kind : values())
                if (kind.number == number)
                    return Optional.of(kind);
            return Optional.empty();
        }
    }

    record Result(long sessionID, byte[] resultMessage) {
    }

    record Response(long sessionID, long requestID, RequestKind kind, byte[] payload) {
    }

    record State(long sessionID, long heartbeat, String libraryVersion, String startError) {
    }

    private CoprocessorMessages() {
    }

    static byte[] encodeStart(long sessionID, byte[] configMessage, byte[] mapMessage) {
        return new Writer(START).integer(sessionID).data(configMessage).data(mapMessage).toBytes();
    }

    static byte[] encodeBatch(long sessionID, byte[] batchMessage) {
        return new Writer(BATCH).integer(sessionID).data(batchMessage).toBytes();
    }

    static byte[] encodeRequest(long sessionID, long requestID, RequestKind kind) {
        return new Writer(REQUEST).integer(sessionID).integer(requestID).oneByte(kind.number).toBytes();
    }

    static Optional<Result> decodeResult(byte[] bytes) {
        final Reader reader = new Reader(bytes, RESULT);
        final Result result = new Result(reader.integer(), reader.data());
        return reader.isWhole() ? Optional.of(result) : Optional.empty();
    }

    static Optional<Response> decodeResponse(byte[] bytes) {
        final Reader reader = new Reader(bytes, RESPONSE);
        final long sessionID = reader.integer(), requestID = reader.integer();
        final Optional<RequestKind> kind = RequestKind.fromNumber(reader.oneByte());
        final byte[] payload = reader.data();
        return reader.isWhole() && kind.isPresent() ? Optional.of(new Response(sessionID, requestID, kind.get(), payload)) : Optional.empty();
    }

    static Optional<State> decodeState(byte[] bytes) {
        final Reader reader = new Reader(bytes, STATE);
        final State state = new State(reader.integer(), reader.integer(), reader.text(), reader.text());
        return reader.isWhole() ? Optional.of(state) : Optional.empty();
    }

    private static final class Writer {
        private final ByteArrayOutputStream bytes = new ByteArrayOutputStream();

        Writer(byte kind) {
            bytes.write(MAGIC);
            bytes.write(kind);
            bytes.write(FORMAT_VERSION);
        }

        Writer integer(long value) {
            bytes.writeBytes(ByteBuffer.allocate(Long.BYTES).order(ByteOrder.LITTLE_ENDIAN).putLong(value).array());
            return this;
        }

        Writer oneByte(byte value) {
            bytes.write(value);
            return this;
        }

        Writer data(byte[] values) {
            bytes.writeBytes(ByteBuffer.allocate(Integer.BYTES).order(ByteOrder.LITTLE_ENDIAN).putInt(values.length).array());
            bytes.writeBytes(values);
            return this;
        }

        byte[] toBytes() {
            return bytes.toByteArray();
        }
    }

    /** Reads fields in order; after a field past the end it is failed, and every later read gives zeros. */
    private static final class Reader {
        private final ByteBuffer buffer;
        private boolean isOk;

        Reader(byte[] bytes, byte kind) {
            buffer = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
            isOk = bytes.length >= 3 && bytes[0] == MAGIC && bytes[1] == kind && bytes[2] == FORMAT_VERSION;
            if (isOk)
                buffer.position(3);
        }

        long integer() {
            return take(Long.BYTES) ? buffer.getLong() : 0;
        }

        byte oneByte() {
            return take(1) ? buffer.get() : 0;
        }

        byte[] data() {
            if (!take(Integer.BYTES))
                return new byte[0];
            final long length = Integer.toUnsignedLong(buffer.getInt());
            if (!take(length))
                return new byte[0];
            final byte[] values = new byte[(int) length];
            buffer.get(values);
            return values;
        }

        String text() {
            return new String(data(), StandardCharsets.UTF_8);
        }

        boolean isWhole() {
            return isOk && !buffer.hasRemaining();
        }

        private boolean take(long count) {
            if (!isOk || buffer.remaining() < count)
                isOk = false;
            return isOk;
        }
    }
}
