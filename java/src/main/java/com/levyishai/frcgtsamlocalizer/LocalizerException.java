package com.levyishai.frcgtsamlocalizer;

/**
 * The localizer cannot be used: its native library is missing, or a native call failed.
 */
public class LocalizerException extends RuntimeException {
    public LocalizerException(String message) {
        super(message);
    }
}
