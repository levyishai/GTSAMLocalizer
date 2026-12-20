package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.jni.GTSAMLocalizerJNI;
import com.levyishai.gtsamlocalizer.jni.NativeLibrary;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;

import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.Arrays;
import java.util.HexFormat;
import java.util.List;

/**
 * The localizer itself: synchronous, with no threads. One call takes one loop cycle's batch, solves it, and returns the result. It is not
 * thread-safe: use it from one thread, or through a runner, which owns one.
 * <p>
 * The native core never throws. An invalid config, or any failure inside, puts it in FAULT, after which its results say so, until a new
 * one is created. Failures on the Java side, such as a missing native library, throw a {@link GTSAMLocalizerException}.
 */
public class GTSAMLocalizer implements AutoCloseable {
    private final long handle;
    private boolean isClosed = false;

    /**
     * @param mapText a map's text, as {@link #exportMap()} gives it
     * @return the text's SHA-256 hash in hexadecimal, for the boot log, so any log can be tied to the exact map it ran with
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
     * @param config  the config
     * @param mapText a saved map's text to start from, or an empty text. A map that cannot be read gives a warning and the config's layout
     * @throws GTSAMLocalizerException if the native library cannot be used
     */
    public GTSAMLocalizer(GTSAMLocalizerConfig config, String mapText) {
        this(WireFormat.encodeConfig(config), WireFormat.encodeMap(mapText));
    }

    /**
     * Creates a localizer from messages of the binary format, as a batch file holds them.
     *
     * @throws GTSAMLocalizerException if the native library cannot be used, or the config message cannot be read
     */
    public GTSAMLocalizer(byte[] configMessage, byte[] mapMessage) {
        NativeLibrary.load().ifPresent(reason -> {
            throw new GTSAMLocalizerException(reason);
        });
        handle = GTSAMLocalizerJNI.create(configMessage, mapMessage);
        if (handle == 0)
            throw new GTSAMLocalizerException("The native localizer could not be created from the config message");
    }

    public GTSAMLocalizerResult process(CycleBatch batch) {
        return WireFormat.decodeResult(processMessage(WireFormat.encodeBatch(batch)));
    }

    /**
     * @param batchMessage a batch message
     * @return the result message
     */
    public byte[] processMessage(byte[] batchMessage) {
        return requireResult(GTSAMLocalizerJNI.process(getOpenHandle(), batchMessage), "process");
    }

    /**
     * @return the map's text, to save and load later, or an empty text when faulted. It changes nothing, so a replay computes the same
     */
    public String exportMap() {
        return toText(GTSAMLocalizerJNI.exportMap(getOpenHandle()), "exportMap");
    }

    /**
     * @return the map's tags in WPILib's AprilTagFieldLayout JSON format, or an empty text when faulted
     */
    public String exportLayoutJson() {
        return toText(GTSAMLocalizerJNI.exportLayoutJson(getOpenHandle()), "exportLayoutJson");
    }

    /**
     * @return every quantity's start value, estimate and standard deviations, to review and paste into robot code, or an empty text when
     * faulted
     */
    public String exportCalibrationJson() {
        return toText(GTSAMLocalizerJNI.exportCalibrationJson(getOpenHandle()), "exportCalibrationJson");
    }

    /**
     * @return the estimation report now, whatever the report interval
     */
    public EstimationReport createEstimationReport() {
        final byte[] message = requireResult(GTSAMLocalizerJNI.createEstimationReport(getOpenHandle()), "createEstimationReport");
        return WireFormat.decodeResult(message).estimationReport()
                .orElseThrow(() -> new GTSAMLocalizerException("The native estimation report is missing"));
    }

    /**
     * @return warnings about the config and the map, such as estimated quantities that trade off against each other
     */
    public List<String> getWarnings() {
        final String text = toText(GTSAMLocalizerJNI.getWarnings(getOpenHandle()), "getWarnings");
        return text.isEmpty() ? List.of() : Arrays.asList(text.split("\n"));
    }

    /**
     * For tests: makes the next process call fail inside the native code, which must give a FAULT result.
     */
    public void injectNativeFault() {
        GTSAMLocalizerJNI.injectNativeFault(getOpenHandle());
    }

    @Override
    public void close() {
        if (isClosed)
            return;
        isClosed = true;
        GTSAMLocalizerJNI.destroy(handle);
    }

    private long getOpenHandle() {
        if (isClosed)
            throw new GTSAMLocalizerException("The localizer is closed");
        return handle;
    }
}
