package com.levyishai.gtsamlocalizer.wireformat;

import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;

import java.io.BufferedOutputStream;
import java.io.Closeable;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Writes a batch file, which the offline tools read: a header (a magic word, the file format version and the library version), then one
 * entry per message, each with its length. The messages are a CONFIG and a MAP for each localizer created, then its BATCH messages in order.
 * Entries are appended one at a time, so a file whose writer stopped still gives every whole entry before that.
 */
public class BatchFileWriter implements Closeable {
    public static final int FORMAT_VERSION = 1;
    private static final byte[] MAGIC = {'G', 'T', 'L', 'B', 'A', 'T', 'C', 'H'};

    private final OutputStream stream;

    public BatchFileWriter(Path path) throws IOException {
        stream = new BufferedOutputStream(Files.newOutputStream(path));
        try {
            stream.write(MAGIC);
            writeLittleEndian(FORMAT_VERSION, 2);
            final byte[] version = GTSAMLocalizerVersion.VERSION.getBytes(StandardCharsets.UTF_8);
            writeLittleEndian(version.length, 4);
            stream.write(version);
        } catch (IOException exception) {
            stream.close();
            throw exception;
        }
    }

    /**
     * Writes one entry and flushes it, so a replay that stops without closing the file still leaves every whole entry in it.
     */
    public void writeMessage(byte[] message) throws IOException {
        writeLittleEndian(message.length, 4);
        stream.write(message);
        stream.flush();
    }

    @Override
    public void close() throws IOException {
        stream.close();
    }

    private void writeLittleEndian(long value, int byteCount) throws IOException {
        for (int i = 0; i < byteCount; i++)
            stream.write((int) (value >>> (8 * i)) & 0xFF);
    }
}
