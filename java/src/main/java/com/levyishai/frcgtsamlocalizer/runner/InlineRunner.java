package com.levyishai.frcgtsamlocalizer.runner;

import com.levyishai.frcgtsamlocalizer.CycleBatch;
import com.levyishai.frcgtsamlocalizer.config.LocalizerConfig;
import com.levyishai.frcgtsamlocalizer.result.EstimationReport;
import com.levyishai.frcgtsamlocalizer.wireformat.WireFormat;

import java.nio.file.Path;
import java.util.concurrent.CompletableFuture;

/**
 * Runs the localizer on the caller's thread: each submitted batch is solved before submit returns, so its result is in the status at once.
 * For a robot whose solves fit in its loop, and for re-solve replay, where it gives the same results on every run.
 */
public class InlineRunner implements LocalizerRunner {
    private final LocalizerWorker worker = new LocalizerWorker();

    @Override
    public void start(LocalizerConfig config, String mapText) {
        try {
            worker.start(WireFormat.encodeConfig(config), WireFormat.encodeMap(mapText));
        } catch (Throwable throwable) {
            worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, "The config could not be encoded: " + throwable);
        }
    }

    @Override
    public SubmitReport submit(CycleBatch batch) {
        try {
            worker.process(WireFormat.encodeBatch(batch));
        } catch (Throwable throwable) {
            worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, "A batch could not be encoded: " + throwable);
            return new SubmitReport(false, true);
        }
        return new SubmitReport(false, false);
    }

    @Override
    public RunnerStatus getStatus() {
        final LocalizerWorker.Snapshot snapshot = worker.createSnapshot();
        return new RunnerStatus(snapshot.latestResult(), snapshot.latestResultMessage(), false, false, 0, snapshot.meanSolveTimeSeconds(),
                snapshot.p99SolveTimeSeconds(), snapshot.maximumSolveTimeSeconds(), 0, 0, snapshot.faultCode(), snapshot.faultMessage(),
                snapshot.batchFileError());
    }

    @Override
    public CompletableFuture<String> exportMap() {
        return CompletableFuture.completedFuture(worker.exportMap());
    }

    @Override
    public CompletableFuture<String> exportLayoutJson() {
        return CompletableFuture.completedFuture(worker.exportLayoutJson());
    }

    @Override
    public CompletableFuture<String> exportCalibrationJson() {
        return CompletableFuture.completedFuture(worker.exportCalibrationJson());
    }

    @Override
    public CompletableFuture<EstimationReport> createEstimationReport() {
        return CompletableFuture.completedFuture(worker.createEstimationReport());
    }

    @Override
    public void startWritingBatches(Path path) {
        worker.startWritingBatches(path);
    }

    @Override
    public void injectNativeFault() {
        worker.injectNativeFault();
    }

    @Override
    public void close() {
        worker.close();
    }
}
