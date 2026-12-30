package com.levyishai.gtsamlocalizer.runner;

/**
 * A failure outside the native solver, reported in {@link RunnerStatus#faultCode()}. A failure inside the native solver comes back as a
 * faulted result instead ({@code GTSAMLocalizerResult.isFaulted()}).
 */
public enum FaultCode {
    /** No failure. */
    NONE,
    /**
     * The native library is missing, cannot load, or has another version than the Java library; or, with a coprocessor, its program has
     * another version. A restart cannot fix this.
     */
    NATIVE_LIBRARY_UNAVAILABLE,
    /** The native localizer could not be created from the config. A restart with the same config cannot fix this. */
    CREATE_FAILED,
    /**
     * A native call failed, or its result could not be read; or, with a coprocessor, its localizer cannot go on, because its program
     * restarted or batches were lost on the way.
     */
    NATIVE_CALL_FAILED,
    /** Any other exception, such as a config or batch that could not be encoded. */
    UNEXPECTED_EXCEPTION
}
