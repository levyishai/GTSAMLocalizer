package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMLocalizer;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerException;
import com.levyishai.gtsamlocalizer.jni.NativeLibrary;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;

import java.nio.file.Path;
import java.util.List;
import java.util.function.Function;

/**
 * The work both runners share, on one thread: it owns the native localizer and the batch file, catches every failure, and keeps the newest
 * result and the recent solve times. It is not thread-safe; a runner hands others a {@link Snapshot}.
 */
class LocalizerWorker implements AutoCloseable {
    private final SolveTimeWindow solveTimes = new SolveTimeWindow();
    private final BatchFileRecorder batchFile = new BatchFileRecorder();
    private GTSAMLocalizer localizer = null;
    private byte[] configMessage = null;
    private byte[] mapMessage = null;
    private GTSAMLocalizerResult latestResult = null;
    private byte[] latestResultMessage = null;
    private FaultCode faultCode = FaultCode.NONE;
    private String faultMessage = "";

    /**
     * The worker's state at one moment, to hand to another thread.
     */
    record Snapshot(GTSAMLocalizerResult latestResult, byte[] latestResultMessage, double meanSolveTimeSeconds, double p99SolveTimeSeconds,
                    double maximumSolveTimeSeconds, FaultCode faultCode, String faultMessage, String batchFileError) {
    }

    /**
     * Starts a localizer, replacing the running one.
     */
    void start(byte[] configMessage, byte[] mapMessage) {
        closeLocalizer();
        this.configMessage = configMessage;
        this.mapMessage = mapMessage;
        latestResult = null;
        latestResultMessage = null;
        faultCode = FaultCode.NONE;
        faultMessage = "";

        final String unavailableReason = NativeLibrary.load().orElse(null);
        if (unavailableReason != null) {
            setFault(FaultCode.NATIVE_LIBRARY_UNAVAILABLE, unavailableReason);
            return;
        }
        try {
            localizer = new GTSAMLocalizer(configMessage, mapMessage);
            batchFile.write(configMessage);
            batchFile.write(mapMessage);
        } catch (GTSAMLocalizerException exception) {
            setFault(FaultCode.CREATE_FAILED, exception.getMessage());
        } catch (Throwable throwable) {
            setFault(FaultCode.UNEXPECTED_EXCEPTION, throwable.toString());
        }
    }

    /**
     * Processes one batch, unless the worker is faulted, and keeps its result. The batch goes into the batch file first, so a batch that
     * makes the native code fail is in the file too.
     */
    void process(byte[] batchMessage) {
        if (localizer == null || faultCode != FaultCode.NONE)
            return;
        batchFile.write(batchMessage);
        try {
            final long startNanos = System.nanoTime();
            final byte[] resultMessage = localizer.processMessage(batchMessage);
            solveTimes.add((System.nanoTime() - startNanos) / 1e9);
            latestResult = WireFormat.decodeResult(resultMessage);
            latestResultMessage = resultMessage;
            if (latestResult.isFaulted() && (latestResult.faultMessage().startsWith("Invalid config:") ||
                    latestResult.faultMessage().startsWith("Invalid map:")))
                setFault(FaultCode.CREATE_FAILED, latestResult.faultMessage());
        } catch (RuntimeException exception) {
            setFault(FaultCode.NATIVE_CALL_FAILED, exception.toString());
        } catch (Throwable throwable) {
            setFault(FaultCode.UNEXPECTED_EXCEPTION, throwable.toString());
        }
    }

    String exportMap() {
        return callLocalizer(GTSAMLocalizer::exportMap, "");
    }

    String exportLayoutJson() {
        return callLocalizer(GTSAMLocalizer::exportLayoutJson, "");
    }

    String exportCalibrationJson() {
        return callLocalizer(GTSAMLocalizer::exportCalibrationJson, "");
    }

    EstimationReport createEstimationReport() {
        return callLocalizer(GTSAMLocalizer::createEstimationReport, null);
    }

    List<String> getWarnings() {
        return callLocalizer(GTSAMLocalizer::getWarnings, List.of());
    }

    /**
     * Starts the batch file with the current config and map. Call it right after the localizer starts: batches processed before it are not
     * in the file, so a file started later would replay from a fresh localizer.
     */
    void startWritingBatches(Path path) {
        batchFile.start(path);
        if (localizer != null) {
            batchFile.write(configMessage);
            batchFile.write(mapMessage);
        }
    }

    void injectNativeFault() {
        if (localizer != null)
            localizer.injectNativeFault();
    }

    void setFault(FaultCode code, String message) {
        faultCode = code;
        faultMessage = message;
    }

    Snapshot createSnapshot() {
        final SolveTimeWindow.Statistics statistics = solveTimes.createStatistics();
        return new Snapshot(latestResult, latestResultMessage, statistics.meanSeconds(), statistics.p99Seconds(), statistics.maximumSeconds(),
                faultCode, faultMessage, batchFile.getError());
    }

    @Override
    public void close() {
        closeLocalizer();
        batchFile.close();
    }

    private <T> T callLocalizer(Function<GTSAMLocalizer, T> call, T valueWithoutLocalizer) {
        if (localizer == null)
            return valueWithoutLocalizer;
        try {
            return call.apply(localizer);
        } catch (Throwable throwable) {
            return valueWithoutLocalizer;
        }
    }

    private void closeLocalizer() {
        if (localizer == null)
            return;
        localizer.close();
        localizer = null;
    }
}
