package com.levyishai.frcgtsamlocalizer.jni;

/**
 * The native functions, as the JNI library exports them. Call {@link NativeLibrary#load()} first: until it succeeds, calling any of these
 * fails. Every function with a handle must be called from one thread at a time, and never after {@link #destroy(long)}.
 */
public final class FRCGtsamLocalizerJNI {
    private FRCGtsamLocalizerJNI() {
    }

    public static native String getVersion();

    /**
     * @param configMessage a config message
     * @param mapMessage    a map message, which may hold an empty text for no map
     * @return the handle of a new localizer, or 0 if the config message cannot be read
     */
    public static native long create(byte[] configMessage, byte[] mapMessage);

    /**
     * @return the result message: a FAULT result when the batch message cannot be read or the native code failed
     */
    public static native byte[] process(long handle, byte[] batchMessage);

    /** @return the map's text in UTF-8, or nothing when faulted */
    public static native byte[] exportMap(long handle);

    /** @return the layout JSON in UTF-8, or nothing when faulted */
    public static native byte[] exportLayoutJson(long handle);

    /** @return the calibration JSON in UTF-8, or nothing when faulted */
    public static native byte[] exportCalibrationJson(long handle);

    /** @return a result message that holds only the estimation report now */
    public static native byte[] createEstimationReport(long handle);

    /** @return the warnings about the config and the map in UTF-8, one per line */
    public static native byte[] getWarnings(long handle);

    /** For tests: makes the next process call fail inside the native code. */
    public static native void injectNativeFault(long handle);

    public static native void destroy(long handle);
}
