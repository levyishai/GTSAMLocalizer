/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.wireformat.BatchFileWriter;

import java.io.IOException;
import java.nio.file.Path;

/**
 * The batch file a runner writes, if any. A file that cannot be created or written is closed and writing stops, without an exception:
 * {@link #getError()} says why, for {@link RunnerStatus#batchFileError()}. It is not thread-safe.
 */
final class BatchFileRecorder implements AutoCloseable {
    private BatchFileWriter writer = null;
    private String error = "";

    /**
     * Starts a new file, closing the one before.
     *
     * @param path the file to create or replace
     */
    void start(Path path) {
        close();
        try {
            writer = new BatchFileWriter(path);
            error = "";
        } catch (IOException exception) {
            error = exception.toString();
        }
    }

    /**
     * Writes a message to the file, if one is being written.
     */
    void write(byte[] message) {
        if (writer == null)
            return;
        try {
            writer.writeMessage(message);
        } catch (IOException exception) {
            error = exception.toString();
            close();
        }
    }

    /**
     * @return why the file could not be written, or an empty text
     */
    String getError() {
        return error;
    }

    @Override
    public void close() {
        if (writer == null)
            return;
        try {
            writer.close();
        } catch (IOException exception) {
            error = exception.toString();
        }
        writer = null;
    }
}
