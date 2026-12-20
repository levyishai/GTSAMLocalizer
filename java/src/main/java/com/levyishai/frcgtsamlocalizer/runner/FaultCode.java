package com.levyishai.frcgtsamlocalizer.runner;

/**
 * A failure on the Java side of the localizer. A failure inside the native core comes back as a FAULT result instead.
 */
public enum FaultCode {
    NONE,
    /** The native library is missing, cannot load, or has another version. A restart cannot fix this. */
    NATIVE_LIBRARY_UNAVAILABLE,
    /** The native localizer could not be created from the config. */
    CREATE_FAILED,
    /** A native call failed, or its result could not be read. */
    NATIVE_CALL_FAILED,
    /** Any other exception on the Java side. */
    UNEXPECTED_EXCEPTION
}
