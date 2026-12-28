/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
 * Writes a batch file, which the offline tools read, and from which a localizer's run can be solved again. The file is a header (an
 * 8-byte magic word, the file format version and the library version), then one entry per message: its length as a 4-byte little-endian
 * count, then the message. The messages are a CONFIG and a MAP for each localizer started, then the BATCH messages it processed, in order.
 * Each entry is flushed as it is written, so a file whose writer stopped early still holds every whole entry written before that.
 * <p>
 * Runners write batch files for you ({@link com.levyishai.gtsamlocalizer.runner.GTSAMLocalizerRunner#startWritingBatches}); use this
 * class directly only to write one by hand. It is not thread-safe.
 */
public class BatchFileWriter implements Closeable {
    /** The version of the file's layout, written in its header. */
    public static final int FORMAT_VERSION = 1;
    private static final byte[] MAGIC = {'G', 'T', 'L', 'B', 'A', 'T', 'C', 'H'};

    private final OutputStream stream;

    /**
     * Creates the file, replacing any file at the path, and writes its header.
     *
     * @param path the file to write
     * @throws IOException if the file cannot be created or written
     */
    public BatchFileWriter(Path path) throws IOException {
        stream = new BufferedOutputStream(Files.newOutputStream(path));
        try {
            stream.write(MAGIC);
            writeLittleEndian(FORMAT_VERSION, 2);
            final byte[] version = GTSAMLocalizerVersion.VERSION.getBytes(StandardCharsets.UTF_8);
            writeLittleEndian(version.length, 4);
            stream.write(version);
            stream.flush();
        } catch (IOException | RuntimeException exception) {
            try {
                stream.close();
            } catch (IOException closeException) {
                exception.addSuppressed(closeException);
            }
            throw exception;
        }
    }

    /**
     * Writes one entry and flushes it.
     *
     * @param message a message of the binary format, such as one from {@link WireFormat#encodeBatch}
     * @throws IOException if the file cannot be written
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
