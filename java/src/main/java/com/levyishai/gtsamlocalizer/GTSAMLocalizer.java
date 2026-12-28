/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.jni.GTSAMLocalizerJNI;
import com.levyishai.gtsamlocalizer.jni.NativeLibrary;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;

import java.lang.ref.Cleaner;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HexFormat;
import java.util.List;

/**
 * The localizer: it fuses odometry with the corners of detected AprilTags in a GTSAM fixed-lag smoother, and can also estimate tag poses,
 * camera mounts, camera intrinsics, camera time offsets and the odometry scale. Each {@link #process} call solves one cycle's batch and
 * returns that cycle's result.
 * <p>
 * It is synchronous: a call returns when its work is done. Its methods are synchronized, which keeps the native localizer alive for the
 * length of each native call, so calls from several threads are safe and run one at a time, but batches must still come in cycle order. To
 * keep solving off the robot loop, use a {@link com.levyishai.gtsamlocalizer.runner.GTSAMLocalizerRunner}, which owns a localizer. Close it
 * to free its native memory; one that is never closed is freed when it is garbage collected.
 * <p>
 * Problems inside the native solver never throw. An invalid config, or a failure while solving, puts the localizer in a fault state: every
 * later result is faulted ({@link GTSAMLocalizerResult#isFaulted()}) until a new localizer is created. Problems on the Java side, such as a
 * native library that cannot be loaded or a call after {@link #close()}, throw a {@link GTSAMLocalizerException}.
 */
public class GTSAMLocalizer implements AutoCloseable {
    private static final Cleaner CLEANER = Cleaner.create();

    private final long handle;
    private final Cleaner.Cleanable cleanable;
    private boolean isClosed = false;

    /**
     * Hashes a map's text, to log which map a localizer started from.
     *
     * @param mapText a map's text, as {@link #exportMap()} returns it
     * @return the text's SHA-256 hash, in lowercase hexadecimal
     */
    public static String calculateMapHash(String mapText) {
        try {
            return HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(mapText.getBytes(StandardCharsets.UTF_8)));
        } catch (NoSuchAlgorithmException exception) {
            throw new IllegalStateException("Every Java platform has SHA-256", exception);
        }
    }

    private static String toText(byte[] utf8, String functionName) {
        return new String(requireResult(utf8, functionName), StandardCharsets.UTF_8);
    }

    private static byte[] requireResult(byte[] result, String functionName) {
        if (result == null)
            throw new GTSAMLocalizerException("The native " + functionName + " failed");
        return result;
    }

    /**
     * Creates a localizer. An invalid config does not throw: the localizer starts in its fault state, with the reason in its results' fault
     * message.
     *
     * @param config  the settings, copied, so later changes to them have no effect
     * @param mapText a saved map's text to start from, as {@link #exportMap()} returns it, or an empty text for none. Its values replace
     *                the config's, and each quantity estimated again starts from what the map learned. A map that cannot be read is
     *                ignored, with a warning in {@link #getWarnings()}
     * @throws GTSAMLocalizerException if the native library cannot be loaded
     */
    public GTSAMLocalizer(GTSAMLocalizerConfig config, String mapText) {
        this(WireFormat.encodeConfig(config), WireFormat.encodeMap(mapText));
    }

    /**
     * Creates a localizer from encoded messages, as {@link WireFormat} writes them and batch files hold them.
     *
     * @param configMessage an encoded config
     * @param mapMessage    an encoded map, whose text may be empty
     * @throws GTSAMLocalizerException if the native library cannot be loaded, or the config message cannot be decoded
     */
    public GTSAMLocalizer(byte[] configMessage, byte[] mapMessage) {
        NativeLibrary.load().ifPresent(reason -> {
            throw new GTSAMLocalizerException(reason);
        });
        handle = GTSAMLocalizerJNI.create(configMessage, mapMessage);
        if (handle == 0)
            throw new GTSAMLocalizerException("The native localizer could not be created from the config message");
        cleanable = CLEANER.register(this, new NativeHandleCleanup(handle));
    }

    /**
     * Solves one cycle's batch. Batches must come in cycle order.
     *
     * @param batch the cycle's inputs
     * @return the cycle's result, which is faulted while the localizer is in its fault state
     * @throws GTSAMLocalizerException if the localizer is closed, or the native call fails
     */
    public GTSAMLocalizerResult process(GTSAMCycleBatch batch) {
        return WireFormat.decodeResult(processMessage(WireFormat.encodeBatch(batch)));
    }

    /**
     * Solves one cycle's batch in its encoded form. Decoding the returned bytes with {@link WireFormat#decodeResult} gives what
     * {@link #process} returns, so the bytes can be logged as they are.
     *
     * @param batchMessage an encoded batch
     * @return the encoded result
     * @throws GTSAMLocalizerException if the localizer is closed, or the native call fails
     */
    public synchronized byte[] processMessage(byte[] batchMessage) {
        return requireResult(GTSAMLocalizerJNI.process(getOpenHandle(), batchMessage), "process");
    }

    /**
     * Exports the map: every tag pose, camera mount, camera intrinsics, camera time offset and the odometry scale, with the uncertainty of
     * the estimated ones. After {@link GTSAMCycleBatch#freezeMap()}, it is the map as it was frozen. Exporting changes nothing in the localizer.
     *
     * @return the map's text, to save and pass to a later localizer, or an empty text when faulted
     * @throws GTSAMLocalizerException if the localizer is closed
     */
    public synchronized String exportMap() {
        return toText(GTSAMLocalizerJNI.exportMap(getOpenHandle()), "exportMap");
    }

    /**
     * @return the map's tag poses as WPILib AprilTagFieldLayout JSON, or an empty text when faulted
     * @throws GTSAMLocalizerException if the localizer is closed
     */
    public synchronized String exportLayoutJson() {
        return toText(GTSAMLocalizerJNI.exportLayoutJson(getOpenHandle()), "exportLayoutJson");
    }

    /**
     * @return JSON with every quantity's starting value, current estimate and standard deviations, to review a calibration and copy values
     * into robot code, or an empty text when faulted
     * @throws GTSAMLocalizerException if the localizer is closed
     */
    public synchronized String exportCalibrationJson() {
        return toText(GTSAMLocalizerJNI.exportCalibrationJson(getOpenHandle()), "exportCalibrationJson");
    }

    /**
     * @return the estimation report now, regardless of the config's report interval
     * @throws GTSAMLocalizerException if the localizer is closed, or the native call fails
     */
    public synchronized EstimationReport createEstimationReport() {
        final byte[] message = requireResult(GTSAMLocalizerJNI.createEstimationReport(getOpenHandle()), "createEstimationReport");
        return WireFormat.decodeResult(message).estimationReport()
                .orElseThrow(() -> new GTSAMLocalizerException("The native estimation report is missing"));
    }

    /**
     * @return warnings about the config and the map, such as estimated quantities that trade off against each other, or a map that could
     * not be read; empty when there are none
     * @throws GTSAMLocalizerException if the localizer is closed
     */
    public synchronized List<String> getWarnings() {
        final String text = toText(GTSAMLocalizerJNI.getWarnings(getOpenHandle()), "getWarnings");
        return text.isEmpty() ? List.of() : List.of(text.split("\n"));
    }

    /**
     * For testing fault handling: makes the next {@link #process} call fail inside the native solver, which puts the localizer in its fault
     * state, as a real failure would.
     *
     * @throws GTSAMLocalizerException if the localizer is closed
     */
    public synchronized void injectNativeFault() {
        GTSAMLocalizerJNI.injectNativeFault(getOpenHandle());
    }

    /**
     * Frees the native localizer. Later calls throw a {@link GTSAMLocalizerException}; closing again does nothing.
     */
    @Override
    public synchronized void close() {
        if (isClosed)
            return;
        isClosed = true;
        cleanable.clean();
    }

    private long getOpenHandle() {
        if (isClosed)
            throw new GTSAMLocalizerException("The localizer is closed");
        return handle;
    }

    /**
     * Frees the native localizer. It holds only the handle, never the localizer object, so the object can be garbage collected.
     */
    private static final class NativeHandleCleanup implements Runnable {
        private final long handle;

        private NativeHandleCleanup(long handle) {
            this.handle = handle;
        }

        @Override
        public void run() {
            // A Cleanable runs its action at most once, whether from close() or from the garbage collector.
            GTSAMLocalizerJNI.destroy(handle);
        }
    }
}
