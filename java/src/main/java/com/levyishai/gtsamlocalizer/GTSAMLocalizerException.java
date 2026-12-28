package com.levyishai.gtsamlocalizer;

/**
 * Thrown when the localizer cannot be used from Java: its native library cannot be loaded, a native call fails, or the localizer is closed.
 * Problems inside the solver never throw; they show as faulted results.
 */
public class GTSAMLocalizerException extends RuntimeException {
    /**
     * @param message what went wrong
     */
    public GTSAMLocalizerException(String message) {
        super(message);
    }
}
