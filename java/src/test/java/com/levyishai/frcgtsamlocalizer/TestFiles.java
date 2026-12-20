package com.levyishai.frcgtsamlocalizer;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * Files the native tests write for the Java tests: the binary format's golden files, and a simulator run as a batch file with its results.
 */
public final class TestFiles {
    private static final int BATCH_FILE_FIXED_HEADER_SIZE = 8 + 2 + 4;

    private TestFiles() {
    }

    public static byte[] readGoldenFile(String fileName) {
        return readFile(Path.of(System.getProperty("frcgtsamlocalizer.coreTestDataDirectory"), "wireformat", fileName));
    }

    /**
     * @param fileName a file the native simulator tests write, which must have run first
     */
    public static Path getTestOutputPath(String fileName) {
        return Path.of(System.getProperty("frcgtsamlocalizer.testOutputDirectory"), fileName);
    }

    /**
     * Reads the entries of a batch file: the messages after its header.
     */
    public static List<byte[]> readBatchFileMessages(Path path) {
        final byte[] bytes = readFile(path);
        final int versionLength = (int) readLittleEndian(bytes, 10, 4);
        int position = BATCH_FILE_FIXED_HEADER_SIZE + versionLength;
        final List<byte[]> messages = new ArrayList<>();
        while (position < bytes.length) {
            final int size = (int) readLittleEndian(bytes, position, 4);
            position += 4;
            final byte[] message = new byte[size];
            System.arraycopy(bytes, position, message, 0, size);
            messages.add(message);
            position += size;
        }
        return messages;
    }

    public static long readLittleEndian(byte[] bytes, int position, int byteCount) {
        long value = 0;
        for (int i = 0; i < byteCount; i++)
            value |= (bytes[position + i] & 0xFFL) << (8 * i);
        return value;
    }

    private static byte[] readFile(Path path) {
        try {
            return Files.readAllBytes(path);
        } catch (IOException exception) {
            throw new UncheckedIOException("Could not read " + path + "; the native tests write it, so run them first", exception);
        }
    }
}
