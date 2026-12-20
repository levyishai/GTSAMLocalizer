package com.levyishai.gtsamlocalizer;

/**
 * The localizer cannot be used: its native library is missing, or a native call failed.
 */
public class GTSAMLocalizerException extends RuntimeException {
    public GTSAMLocalizerException(String message) {
        super(message);
    }
}
