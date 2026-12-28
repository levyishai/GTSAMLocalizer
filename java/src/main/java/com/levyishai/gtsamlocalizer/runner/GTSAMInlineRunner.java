/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;
import com.levyishai.gtsamlocalizer.wireformat.WireFormat;

import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.CompletableFuture;

/**
 * Runs the localizer on the caller's thread: submit solves the batch before it returns, so its result is in the status at once, and the
 * status never reports a stall or an overload. Use it when solves fit comfortably in the loop, and to solve logged batches again in a
 * replay, where the results then do not depend on timing.
 */
public class GTSAMInlineRunner implements GTSAMLocalizerRunner {
    private final LocalizerWorker worker = new LocalizerWorker();
    private boolean isClosed = false;
    private long droppedBatchCount = 0;
    private SubmitReport latestSubmitReport = SubmitReport.TAKEN;

    @Override
    public void start(GTSAMLocalizerConfig config, String mapText) {
        if (isClosed)
            return;
        latestSubmitReport = SubmitReport.TAKEN;
        try {
            worker.start(WireFormat.encodeConfig(config), WireFormat.encodeMap(mapText));
        } catch (Throwable throwable) {
            worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, "The config could not be encoded: " + throwable);
        }
    }

    @Override
    public SubmitReport submit(GTSAMCycleBatch batch) {
        latestSubmitReport = process(batch);
        return latestSubmitReport;
    }

    @Override
    public RunnerStatus getStatus() {
        final LocalizerWorker.Snapshot snapshot = worker.createSnapshot();
        return new RunnerStatus(snapshot.latestResult(), false, false, 0, snapshot.meanSolveTimeSeconds(), snapshot.p99SolveTimeSeconds(),
                snapshot.maximumSolveTimeSeconds(), 0, droppedBatchCount, snapshot.faultCode(), snapshot.faultMessage(), snapshot.batchFileError(),
                latestSubmitReport.wasBatchDropped(), latestSubmitReport.wasVisionDropped());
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
    public CompletableFuture<List<String>> getWarnings() {
        return CompletableFuture.completedFuture(worker.getWarnings());
    }

    @Override
    public void startWritingBatches(Path path) {
        if (isClosed)
            return;
        worker.startWritingBatches(path);
    }

    @Override
    public void injectNativeFault() {
        worker.injectNativeFault();
    }

    @Override
    public void close() {
        isClosed = true;
        worker.close();
    }

    private SubmitReport process(GTSAMCycleBatch batch) {
        if (isClosed) {
            droppedBatchCount++;
            return SubmitReport.BATCH_DROPPED;
        }
        try {
            worker.process(WireFormat.encodeBatch(batch));
        } catch (Throwable throwable) {
            worker.setFault(FaultCode.UNEXPECTED_EXCEPTION, "A batch could not be encoded: " + throwable);
            droppedBatchCount++;
            return SubmitReport.BATCH_DROPPED;
        }
        return SubmitReport.TAKEN;
    }
}
