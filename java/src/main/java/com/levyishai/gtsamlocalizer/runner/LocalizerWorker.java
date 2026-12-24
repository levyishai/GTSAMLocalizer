package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMLocalizer;
import com.levyishai.gtsamlocalizer.GTSAMLocalizerException;
import com.levyishai.gtsamlocalizer.jni.NativeLibrary;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.wireformat.BatchFileWriter;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;

import java.io.IOException;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.List;
import java.util.function.Function;

/**
 * The work both runners share, on one thread: it owns the native localizer and the batch file, catches every failure, and keeps the newest
 * result and the recent solve times. It is not thread-safe; a runner hands others a {@link Snapshot}.
 */
class LocalizerWorker implements AutoCloseable {
    /** How many recent solves the solve-time statistics cover: 5 seconds of a 50 Hz loop. */
    private static final int SOLVE_TIME_WINDOW = 250;

    private final double[] recentSolveTimesSeconds = new double[SOLVE_TIME_WINDOW];
    private GTSAMLocalizer localizer = null;
    private byte[] configMessage = null;
    private byte[] mapMessage = null;
    private BatchFileWriter batchFileWriter = null;
    private String batchFileError = "";
    private GTSAMLocalizerResult latestResult = null;
    private byte[] latestResultMessage = null;
    private FaultCode faultCode = FaultCode.NONE;
    private String faultMessage = "";
    private long solveCount = 0;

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
            writeToBatchFile(configMessage);
            writeToBatchFile(mapMessage);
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
        writeToBatchFile(batchMessage);
        try {
            final long startNanos = System.nanoTime();
            final byte[] resultMessage = localizer.processMessage(batchMessage);
            recordSolveTime((System.nanoTime() - startNanos) / 1e9);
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
        closeBatchFile();
        try {
            batchFileWriter = new BatchFileWriter(path);
            batchFileError = "";
            if (localizer != null) {
                writeToBatchFile(configMessage);
                writeToBatchFile(mapMessage);
            }
        } catch (IOException exception) {
            batchFileWriter = null;
            batchFileError = exception.toString();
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
        final int count = (int) Math.min(solveCount, SOLVE_TIME_WINDOW);
        final double[] solveTimesSeconds = Arrays.copyOf(recentSolveTimesSeconds, count);
        Arrays.sort(solveTimesSeconds);
        final double meanSolveTimeSeconds = count == 0 ? 0 : Arrays.stream(solveTimesSeconds).sum() / count;
        final double p99SolveTimeSeconds = count == 0 ? 0 : solveTimesSeconds[(int) Math.ceil(0.99 * count) - 1];
        final double maximumSolveTimeSeconds = count == 0 ? 0 : solveTimesSeconds[count - 1];
        return new Snapshot(latestResult, latestResultMessage, meanSolveTimeSeconds, p99SolveTimeSeconds, maximumSolveTimeSeconds, faultCode,
                faultMessage, batchFileError);
    }

    @Override
    public void close() {
        closeLocalizer();
        closeBatchFile();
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

    private void recordSolveTime(double seconds) {
        recentSolveTimesSeconds[(int) (solveCount % SOLVE_TIME_WINDOW)] = seconds;
        solveCount++;
    }

    private void writeToBatchFile(byte[] message) {
        if (batchFileWriter == null)
            return;
        try {
            batchFileWriter.writeMessage(message);
        } catch (IOException exception) {
            batchFileError = exception.toString();
            closeBatchFile();
        }
    }

    private void closeLocalizer() {
        if (localizer == null)
            return;
        localizer.close();
        localizer = null;
    }

    private void closeBatchFile() {
        if (batchFileWriter == null)
            return;
        try {
            batchFileWriter.close();
        } catch (IOException exception) {
            batchFileError = exception.toString();
        }
        batchFileWriter = null;
    }
}
