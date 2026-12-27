package com.levyishai.gtsamlocalizer.runner;

import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The coprocessor messages, against the golden files the core's tests write (core/test/data/coprocessor), so the robot side and the program
 * agree byte for byte.
 */
class CoprocessorMessagesTest {
    private static byte[] readGoldenFile(String name) throws IOException {
        return Files.readAllBytes(Path.of(System.getProperty("gtsamlocalizer.coreTestDataDirectory"), "coprocessor", name + ".bin"));
    }

    @Test
    void robotCodesMessagesAreTheCoresBytes() throws IOException {
        assertArrayEquals(readGoldenFile("start"), CoprocessorMessages.encodeStart(0x0102030405060708L, new byte[]{1, 2}, new byte[]{3}));
        assertArrayEquals(readGoldenFile("batch"), CoprocessorMessages.encodeBatch(-2, new byte[]{4, 5, 6}));
        assertArrayEquals(readGoldenFile("request"), CoprocessorMessages.encodeRequest(-2, 77, CoprocessorMessages.RequestKind.EXPORT_CALIBRATION_JSON));
    }

    @Test
    void theProgramsMessagesReadBack() throws IOException {
        final CoprocessorMessages.Result result = CoprocessorMessages.decodeResult(readGoldenFile("result")).orElseThrow();
        assertEquals(-2, result.sessionID());
        assertArrayEquals(new byte[]{7}, result.resultMessage());

        final CoprocessorMessages.Response response = CoprocessorMessages.decodeResponse(readGoldenFile("response")).orElseThrow();
        assertEquals(77, response.requestID());
        assertEquals(CoprocessorMessages.RequestKind.EXPORT_CALIBRATION_JSON, response.kind());
        assertEquals("{}", new String(response.payload(), StandardCharsets.UTF_8));

        final CoprocessorMessages.State state = CoprocessorMessages.decodeState(readGoldenFile("state")).orElseThrow();
        assertEquals(12, state.heartbeat());
        assertEquals("26.0.0-alpha-3", state.libraryVersion());
        assertEquals("why", state.startError());
    }

    @Test
    void otherBytesAreRefused() throws IOException {
        final byte[] state = readGoldenFile("state");
        assertTrue(CoprocessorMessages.decodeResult(state).isEmpty(), "another kind of message");
        for (int size = 0; size < state.length; size++)
            assertTrue(CoprocessorMessages.decodeState(java.util.Arrays.copyOf(state, size)).isEmpty(), "cut off at " + size);
        final byte[] longer = java.util.Arrays.copyOf(state, state.length + 1);
        assertTrue(CoprocessorMessages.decodeState(longer).isEmpty(), "with bytes after it");
    }
}
