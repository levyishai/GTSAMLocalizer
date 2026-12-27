package com.levyishai.gtsamlocalizer.runner;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;

class RunnerStatusTest {
    private static RunnerStatus createStatus(byte[] latestResultMessage) {
        return new RunnerStatus(null, latestResultMessage, false, false, 0, 0, 0, 0, 0, 0, FaultCode.NONE, "", "");
    }

    /**
     * What a reader does to the bytes it was given must not reach the status, or the next reader.
     */
    @Test
    void theResultMessageIsReadAsACopy() {
        final RunnerStatus status = createStatus(new byte[]{1, 2, 3});

        final byte[] firstRead = status.latestResultMessage();
        firstRead[0] = 77;

        assertNotSame(firstRead, status.latestResultMessage());
        assertArrayEquals(new byte[]{1, 2, 3}, status.latestResultMessage());
    }

    @Test
    void statusesWithTheSameResultMessageAreEqual() {
        assertEquals(createStatus(new byte[]{1, 2, 3}), createStatus(new byte[]{1, 2, 3}));
        assertEquals(createStatus(new byte[]{1, 2, 3}).hashCode(), createStatus(new byte[]{1, 2, 3}).hashCode());
    }

    @Test
    void aStatusWithoutAResultHasNoMessage() {
        assertNull(createStatus(null).latestResultMessage());
    }
}
