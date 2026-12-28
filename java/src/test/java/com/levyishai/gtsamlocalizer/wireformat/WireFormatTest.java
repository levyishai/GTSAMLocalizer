/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.wireformat;

import com.levyishai.gtsamlocalizer.TestFiles;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import org.junit.jupiter.api.Test;

import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * The Java side of the binary format against the native golden files: the config, map and batch Java writes are byte for byte the native
 * ones, and the native result reads back into every field.
 */
class WireFormatTest {
    /**
     * @return the message with its root record cut to the given number of bytes of fields, as a writer that stopped there would leave it
     */
    private static byte[] cutRootRecord(byte[] message, int keptSize) {
        final int rootRecordLengthOffset = 3, recordLengthSize = 4;
        final byte[] cut = Arrays.copyOf(message, rootRecordLengthOffset + recordLengthSize + keptSize);
        for (int i = 0; i < recordLengthSize; i++)
            cut[rootRecordLengthOffset + i] = (byte) (keptSize >>> (8 * i));
        return cut;
    }

    private static int indexOf(byte[] bytes, byte[] part) {
        for (int offset = 0; offset + part.length <= bytes.length; offset++)
            if (Arrays.equals(bytes, offset, offset + part.length, part, 0, part.length))
                return offset;
        throw new AssertionError("The bytes do not hold the part");
    }

    @Test
    void configMatchesTheNativeGoldenFile() {
        assertArrayEquals(TestFiles.readGoldenFile("config.bin"), WireFormat.encodeConfig(DistinctValues.createDistinctConfig()));
    }

    /**
     * The defaults are written separately on both sides, so the default config's bytes check that they match.
     */
    @Test
    void defaultConfigMatchesTheNativeDefaults() {
        assertArrayEquals(TestFiles.readGoldenFile("default-config.bin"), WireFormat.encodeConfig(new GTSAMLocalizerConfig()));
    }

    @Test
    void mapMatchesTheNativeGoldenFile() {
        assertArrayEquals(TestFiles.readGoldenFile("map.bin"), WireFormat.encodeMap("GTSAMLocalizer map\nversion 1\n"));
    }

    @Test
    void batchMatchesTheNativeGoldenFile() {
        assertArrayEquals(TestFiles.readGoldenFile("batch.bin"), WireFormat.encodeBatch(DistinctValues.createDistinctBatch()));
    }

    @Test
    void everyFieldOfTheNativeResultReadsBack() {
        final GTSAMLocalizerResult result = WireFormat.decodeResult(TestFiles.readGoldenFile("result.bin"));

        assertEquals(DistinctValues.createDistinctResult(), result);
    }

    @Test
    void everyCutOffResultIsRefused() {
        final byte[] message = TestFiles.readGoldenFile("result.bin");
        for (int size = 0; size < message.length; size++) {
            final byte[] cutOff = Arrays.copyOf(message, size);
            assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(cutOff), "cut to " + size + " bytes");
        }
    }

    /**
     * A record whose own length ends in the middle of a field is corrupt, not an older writer's record. Here the result's last field, the
     * factor count, keeps 5 of its 8 bytes.
     */
    @Test
    void fieldCutByItsRecordIsRefused() {
        final byte[] message = TestFiles.readGoldenFile("result.bin");
        final byte[] cut = Arrays.copyOf(message, message.length - 3);
        final int rootRecordLengthOffset = 3;
        final long rootRecordLength = TestFiles.readLittleEndian(message, rootRecordLengthOffset, 4) - 3;
        for (int i = 0; i < 4; i++)
            cut[rootRecordLengthOffset + i] = (byte) (rootRecordLength >>> (8 * i));

        assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(cut));
    }

    /**
     * Random damage gives a result or a WireFormatException, never another exception.
     */
    @Test
    void damagedResultsOnlyThrowWireFormatExceptions() {
        final byte[] message = TestFiles.readGoldenFile("result.bin");
        final Random random = new Random(5990);
        for (int trial = 0; trial < 3000; trial++) {
            final byte[] damaged = message.clone();
            final int damageCount = 1 + random.nextInt(4);
            for (int i = 0; i < damageCount; i++)
                damaged[random.nextInt(damaged.length)] = (byte) random.nextInt(256);
            try {
                WireFormat.decodeResult(damaged);
            } catch (WireFormatException exception) {
                // Refused, as it should be.
            }
        }
    }

    @Test
    void otherMessagesAreRefused() {
        final byte[] batch = WireFormat.encodeBatch(DistinctValues.createDistinctBatch());
        assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(batch));

        final byte[] newerVersion = TestFiles.readGoldenFile("result.bin");
        newerVersion[1] = (byte) (WireFormat.FORMAT_VERSION + 1);
        assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(newerVersion));

        final byte[] message = TestFiles.readGoldenFile("result.bin");
        final byte[] trailing = Arrays.copyOf(message, message.length + 1);
        assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(trailing));
    }

    @Test
    void emptyRootRecordIsRefused() {
        final byte[] emptyResult = new byte[]{4, 1, 0, 0, 0, 0, 0};

        assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(emptyResult));
    }

    @Test
    void resultCutInsideItsPoseIsRefused() {
        // The cycle ID, whether there is a pose, the pose's time, and its x and y.
        final byte[] cut = cutRootRecord(TestFiles.readGoldenFile("result.bin"), 8 + 1 + 8 + 8 + 8);

        final WireFormatException exception = assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(cut));
        assertEquals("Pose fields are cut off", exception.getMessage());
    }

    @Test
    void resultCutInsideItsCovarianceIsRefused() {
        // The cycle ID, whether there is a pose, the pose's time, the pose, whether there is a covariance, and two of its 36 values.
        final byte[] cut = cutRootRecord(TestFiles.readGoldenFile("result.bin"), 8 + 1 + 8 + 7 * 8 + 1 + 2 * 8);

        final WireFormatException exception = assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(cut));
        assertEquals("Covariance is cut off", exception.getMessage());
    }

    /**
     * A text is decoded strictly: bytes that are not UTF-8 are refused, not replaced. Here the fault message's first byte becomes one that
     * starts no UTF-8 sequence.
     */
    @Test
    void textThatIsNotValidUtf8IsRefused() {
        final byte[] message = TestFiles.readGoldenFile("result.bin");
        final byte[] faultMessage = WireFormat.decodeResult(message).faultMessage().getBytes(StandardCharsets.UTF_8);
        final int faultMessageOffset = indexOf(message, faultMessage);
        message[faultMessageOffset] = (byte) 0xFF;

        final WireFormatException exception = assertThrows(WireFormatException.class, () -> WireFormat.decodeResult(message));
        assertEquals("A string is not valid UTF-8", exception.getMessage());
    }
}
