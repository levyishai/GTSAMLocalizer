/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.TestFiles;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Optional;
import java.util.function.Function;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The coprocessor messages, against the golden files the core's tests write (core/test/data/coprocessor), so the robot side and the program
 * agree byte for byte. The messages here are the ones the core's CoprocessorTest writes the files from.
 */
class CoprocessorMessagesTest {
    private static final CoprocessorMessages.Start START = new CoprocessorMessages.Start(0x0102030405060708L, new byte[]{1, 2}, new byte[]{3});
    private static final CoprocessorMessages.Batch BATCH = new CoprocessorMessages.Batch(-2, new byte[]{4, 5, 6});
    private static final CoprocessorMessages.Request REQUEST =
            new CoprocessorMessages.Request(-2, 77, CoprocessorMessages.RequestKind.EXPORT_CALIBRATION_JSON);
    private static final CoprocessorMessages.Result RESULT = new CoprocessorMessages.Result(-2, new byte[]{7});
    private static final CoprocessorMessages.Response RESPONSE =
            new CoprocessorMessages.Response(-2, 77, CoprocessorMessages.RequestKind.EXPORT_CALIBRATION_JSON, new byte[]{'{', '}'});
    private static final CoprocessorMessages.State STATE =
            new CoprocessorMessages.State("26.0.0-alpha-3", 0x1112131415161718L, -2, 12, "why");

    private static <T> void assertOnlyTheWholeMessageReadsBack(byte[] message, Function<byte[], Optional<T>> decode, String name) {
        assertTrue(decode.apply(message).isPresent(), name);
        for (int size = 0; size < message.length; size++)
            assertTrue(decode.apply(Arrays.copyOf(message, size)).isEmpty(), name + " cut off at " + size);
        assertTrue(decode.apply(Arrays.copyOf(message, message.length + 1)).isEmpty(), name + " with a byte after it");
        final byte[] otherVersion = message.clone();
        otherVersion[2] = CoprocessorMessages.FORMAT_VERSION + 1;
        assertTrue(decode.apply(otherVersion).isEmpty(), name + " of another format version");
        final byte[] otherKind = message.clone();
        otherKind[1] = (byte) (otherKind[1] % 6 + 1);
        assertTrue(decode.apply(otherKind).isEmpty(), name + " as another kind of message");
    }

    @Test
    void messagesAreTheCoresBytes() {
        assertArrayEquals(TestFiles.readCoprocessorGoldenFile("start.bin"), CoprocessorMessages.encode(START));
        assertArrayEquals(TestFiles.readCoprocessorGoldenFile("batch.bin"), CoprocessorMessages.encode(BATCH));
        assertArrayEquals(TestFiles.readCoprocessorGoldenFile("request.bin"), CoprocessorMessages.encode(REQUEST));
        assertArrayEquals(TestFiles.readCoprocessorGoldenFile("result.bin"), CoprocessorMessages.encode(RESULT));
        assertArrayEquals(TestFiles.readCoprocessorGoldenFile("response.bin"), CoprocessorMessages.encode(RESPONSE));
        assertArrayEquals(TestFiles.readCoprocessorGoldenFile("state.bin"), CoprocessorMessages.encode(STATE));
    }

    @Test
    void theCoresBytesReadBack() {
        final CoprocessorMessages.Start start = CoprocessorMessages.decodeStart(TestFiles.readCoprocessorGoldenFile("start.bin")).orElseThrow();
        assertEquals(START.sessionID(), start.sessionID());
        assertArrayEquals(START.configMessage(), start.configMessage());
        assertArrayEquals(START.mapMessage(), start.mapMessage());

        final CoprocessorMessages.Batch batch = CoprocessorMessages.decodeBatch(TestFiles.readCoprocessorGoldenFile("batch.bin")).orElseThrow();
        assertEquals(BATCH.sessionID(), batch.sessionID());
        assertArrayEquals(BATCH.batchMessage(), batch.batchMessage());

        assertEquals(REQUEST, CoprocessorMessages.decodeRequest(TestFiles.readCoprocessorGoldenFile("request.bin")).orElseThrow());

        final CoprocessorMessages.Result result = CoprocessorMessages.decodeResult(TestFiles.readCoprocessorGoldenFile("result.bin")).orElseThrow();
        assertEquals(RESULT.sessionID(), result.sessionID());
        assertArrayEquals(RESULT.resultMessage(), result.resultMessage());

        final CoprocessorMessages.Response response =
                CoprocessorMessages.decodeResponse(TestFiles.readCoprocessorGoldenFile("response.bin")).orElseThrow();
        assertEquals(RESPONSE.sessionID(), response.sessionID());
        assertEquals(RESPONSE.requestID(), response.requestID());
        assertEquals(RESPONSE.kind(), response.kind());
        assertArrayEquals(RESPONSE.payload(), response.payload());

        assertEquals(STATE, CoprocessorMessages.decodeState(TestFiles.readCoprocessorGoldenFile("state.bin")).orElseThrow());
    }

    @Test
    void onlyAWholeMessageOfItsKindAndVersionReadsBack() {
        assertOnlyTheWholeMessageReadsBack(CoprocessorMessages.encode(START), CoprocessorMessages::decodeStart, "Start");
        assertOnlyTheWholeMessageReadsBack(CoprocessorMessages.encode(BATCH), CoprocessorMessages::decodeBatch, "Batch");
        assertOnlyTheWholeMessageReadsBack(CoprocessorMessages.encode(REQUEST), CoprocessorMessages::decodeRequest, "Request");
        assertOnlyTheWholeMessageReadsBack(CoprocessorMessages.encode(RESULT), CoprocessorMessages::decodeResult, "Result");
        assertOnlyTheWholeMessageReadsBack(CoprocessorMessages.encode(RESPONSE), CoprocessorMessages::decodeResponse, "Response");
        assertOnlyTheWholeMessageReadsBack(CoprocessorMessages.encode(STATE), CoprocessorMessages::decodeState, "State");
    }

    /**
     * Each side names the other's version when their formats differ, so the start of a State reads back in any format version, whatever
     * follows it.
     */
    @Test
    void aStateOfAnotherFormatVersionStillNamesItsVersions() {
        final byte[] state = CoprocessorMessages.encode(STATE);
        final byte[] otherVersion = Arrays.copyOf(state, state.length - 2);
        otherVersion[2] = CoprocessorMessages.FORMAT_VERSION + 1;

        assertTrue(CoprocessorMessages.decodeState(otherVersion).isEmpty());
        final CoprocessorMessages.StateVersion version = CoprocessorMessages.decodeStateVersion(otherVersion).orElseThrow();
        assertEquals(CoprocessorMessages.FORMAT_VERSION + 1, version.formatVersion());
        assertEquals(STATE.libraryVersion(), version.libraryVersion());

        assertTrue(CoprocessorMessages.decodeStateVersion(CoprocessorMessages.encode(RESULT)).isEmpty(), "another kind of message");
        assertTrue(CoprocessorMessages.decodeStateVersion(Arrays.copyOf(state, 5)).isEmpty(), "cut off inside the library version");
    }
}
