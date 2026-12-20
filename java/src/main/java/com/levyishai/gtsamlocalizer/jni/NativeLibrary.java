package com.levyishai.gtsamlocalizer.jni;

import com.levyishai.gtsamlocalizer.GTSAMLocalizerVersion;

import java.util.Optional;

/**
 * Loads the JNI library once, on first use, and checks that it has the Java library's version, so stale native files in a Maven cache are
 * found at once. A missing library becomes a reason, not an exception, and nothing loads it unless a localizer is created.
 */
public final class NativeLibrary {
    public static final String LIBRARY_NAME = "gtsamlocalizerjni";
    private static boolean HAS_TRIED_LOADING = false;
    private static String LOAD_FAILURE = null;

    private NativeLibrary() {
    }

    /**
     * @return nothing if the library is loaded and has the right version, or why it cannot be used
     */
    public static synchronized Optional<String> load() {
        if (!HAS_TRIED_LOADING) {
            HAS_TRIED_LOADING = true;
            LOAD_FAILURE = tryLoading();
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
        } catch (LinkageError | SecurityException exception) {
            return "The native library " + LIBRARY_NAME + " could not be loaded: " + exception;
        }
    }
}
