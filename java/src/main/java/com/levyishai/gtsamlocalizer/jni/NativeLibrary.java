/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.jni;

import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;

import java.util.Optional;

/**
 * Loads the native library once, on first use, and checks that its version equals the Java library's, so a stale native file, such as one
 * left in a Maven cache, is caught at once. A library that cannot be used becomes a reason, not an exception. Nothing loads it until a
 * localizer is created, so robot code that never creates one runs without it.
 */
public final class NativeLibrary {
    /** The native library's name, as {@link System#loadLibrary(String)} takes it. */
    public static final String LIBRARY_NAME = "gtsamlocalizerjni";
    private static boolean HAS_TRIED_LOADING = false;
    private static String LOAD_FAILURE = null;

    private NativeLibrary() {
    }

    /**
     * Loads the library on the first call, and gives the same answer on every later call. Safe to call from any thread.
     *
     * @return nothing if the library is loaded and has the right version, or why it cannot be used
     */
    public static synchronized Optional<String> load() {
        if (!HAS_TRIED_LOADING) {
            LOAD_FAILURE = tryLoading();
            HAS_TRIED_LOADING = true;
        }
        return Optional.ofNullable(LOAD_FAILURE);
    }

    private static String tryLoading() {
        try {
            System.loadLibrary(LIBRARY_NAME);
            final String nativeVersion = GTSAMLocalizerJNI.getVersion();
            if (!GTSAMLocalizerVersion.VERSION.equals(nativeVersion))
                return "The native library has version " + nativeVersion + ", but the Java library has " + GTSAMLocalizerVersion.VERSION;
            return null;
        } catch (LinkageError | RuntimeException exception) {
            return "The native library " + LIBRARY_NAME + " could not be loaded: " + exception;
        }
    }
}
