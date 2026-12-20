package com.levyishai.frcgtsamlocalizer.runner;

import com.levyishai.frcgtsamlocalizer.Localizer;
import com.levyishai.frcgtsamlocalizer.LocalizerException;
import com.levyishai.frcgtsamlocalizer.jni.NativeLibrary;
import com.levyishai.frcgtsamlocalizer.result.EstimationReport;
import com.levyishai.frcgtsamlocalizer.result.LocalizerResult;
import com.levyishai.frcgtsamlocalizer.wireformat.BatchFileWriter;
import com.levyishai.frcgtsamlocalizer.wireformat.WireFormat;

import java.io.IOException;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.function.Function;

/**
 * The work both runners share, on one thread: it owns the native localizer and the batch file, catches every failure, and keeps the newest
 * result and the recent solve times. It is not thread-safe; a runner hands others a {@link Snapshot}.
 */
class LocalizerWorker implements AutoCloseable {
    /** How many recent solves the solve-time statistics cover: 5 seconds of a 50 Hz loop. */
    private static final int SOLVE_TIME_WINDOW = 250;

    private final double[] recentSolveTimesSeconds = new double[SOLVE_TIME_WINDOW];
    private Localizer localizer = null;
    private byte[] configMessage = null;
    private byte[] mapMessage = null;
    private BatchFileWriter batchFileWriter = null;
    private String batchFileError = "";
    private LocalizerResult latestResult = null;
    private byte[] latestResultMessage = null;
    private FaultCode faultCode = FaultCode.NONE;
    private String faultMessage = "";
    private int solveCount = 0;

    /**
     * The worker's state at one moment, to hand to another thread.
     */
    record Snapshot(LocalizerResult latestResult, byte[] latestResultMessage, double meanSolveTimeSeconds, double p99SolveTimeSeconds,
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
            localizer = new Localizer(configMessage, mapMessage);
            writeToBatchFile(configMessage);
            writeToBatchFile(mapMessage);
        } catch (LocalizerException exception) {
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
        } catch (RuntimeException exception) {
            setFault(FaultCode.NATIVE_CALL_FAILED, exception.toString());
        } catch (Throwable throwable) {
            setFault(FaultCode.UNEXPECTED_EXCEPTION, throwable.toString());
        }
    }

    String exportMap() {
        return callLocalizer(Localizer::exportMap, "");
    }

    String exportLayoutJson() {
        return callLocalizer(Localizer::exportLayoutJson, "");
    }

    String exportCalibrationJson() {
        return callLocalizer(Localizer::exportCalibrationJson, "");
    }

    EstimationReport createEstimationReport() {
        return callLocalizer(Localizer::createEstimationReport, null);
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
        final int count = Math.min(solveCount, SOLVE_TIME_WINDOW);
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

    private <T> T callLocalizer(Function<Localizer, T> call, T valueWithoutLocalizer) {
        if (localizer == null)
            return valueWithoutLocalizer;
        try {
            return call.apply(localizer);
        } catch (Throwable throwable) {
            return valueWithoutLocalizer;
        }
    }

    private void recordSolveTime(double seconds) {
        recentSolveTimesSeconds[solveCount % SOLVE_TIME_WINDOW] = seconds;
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
