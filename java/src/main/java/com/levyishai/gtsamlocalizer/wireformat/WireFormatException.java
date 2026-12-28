/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.wireformat;

/**
 * Thrown for bytes that are not a valid message of the binary format: cut off, damaged, of another type or format version, or with extra
 * bytes after the message.
 */
public class WireFormatException extends RuntimeException {
    /**
     * @param message what is wrong with the bytes
     */
    public WireFormatException(String message) {
        super(message);
    }

    /**
     * @param message what is wrong with the bytes
     * @param cause   the underlying cause
     */
    public WireFormatException(String message, Throwable cause) {
        super(message, cause);
    }
}
