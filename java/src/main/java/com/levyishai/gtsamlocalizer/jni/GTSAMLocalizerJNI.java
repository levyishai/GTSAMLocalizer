/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.jni;

/**
 * The native library's functions. Most code uses {@link com.levyishai.gtsamlocalizer.GTSAMLocalizer} instead, which wraps these. Call
 * {@link NativeLibrary#load()} first: until it succeeds, any call throws an {@link UnsatisfiedLinkError}. Messages are byte arrays in the
 * library's binary format (see {@link com.levyishai.gtsamlocalizer.wireformat.WireFormat}), and texts are UTF-8 byte arrays. No function
 * throws a native failure into Java; each returns 0, null, an empty array, or a faulted result instead. Call the functions that take a
 * handle from one thread at a time, and never after {@link #destroy(long)}.
 */
public final class GTSAMLocalizerJNI {
    private GTSAMLocalizerJNI() {
    }

    /**
     * @return the native library's version, which must equal the Java library's
     */
    public static native String getVersion();

    /**
     * Creates a localizer. A config the localizer cannot use gives a localizer whose results are faulted and say why. A map that cannot be
     * read gives a warning, and the localizer starts from the config's tags.
     *
     * @param configMessage a config message
     * @param mapMessage    a map message, whose text may be empty for no map
     * @return the new localizer's handle, or 0 if the config message cannot be read
     */
    public static native long create(byte[] configMessage, byte[] mapMessage);

    /**
     * Solves one batch.
     *
     * @param handle       a localizer's handle
     * @param batchMessage a batch message
     * @return the result message, which is a faulted result when the batch message cannot be read or the native code failed, or null if
     * even that could not be made
     */
    public static native byte[] process(long handle, byte[] batchMessage);

    /**
     * @param handle a localizer's handle
     * @return the map's text, an empty array when the localizer is faulted, or null if the export failed
     */
    public static native byte[] exportMap(long handle);

    /**
     * @param handle a localizer's handle
     * @return the map's tags as WPILib AprilTagFieldLayout JSON, an empty array when the localizer is faulted, or null if the export failed
     */
    public static native byte[] exportLayoutJson(long handle);

    /**
     * @param handle a localizer's handle
     * @return every quantity's start value, estimate and standard deviations as JSON, an empty array when the localizer is faulted, or null
     * if the export failed
     */
    public static native byte[] exportCalibrationJson(long handle);

    /**
     * @param handle a localizer's handle
     * @return a result message that holds only the estimation report now, regardless of the config's report interval, or null if it failed
     */
    public static native byte[] createEstimationReport(long handle);

    /**
     * @param handle a localizer's handle
     * @return the warnings about the config and the map, one per line, or null if they could not be read
     */
    public static native byte[] getWarnings(long handle);

    /**
     * For tests: makes the next process call fail inside the native code, which must give a faulted result.
     *
     * @param handle a localizer's handle
     */
    public static native void injectNativeFault(long handle);

    /**
     * Frees a localizer. Its handle must not be used afterwards.
     *
     * @param handle a localizer's handle
     */
    public static native void destroy(long handle);
}
