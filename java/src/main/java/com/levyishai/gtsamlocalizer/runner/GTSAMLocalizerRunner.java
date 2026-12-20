package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.CycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;

import java.nio.file.Path;
import java.util.concurrent.CompletableFuture;

/**
 * Runs a localizer for the robot's main loop: inline on the loop's own thread, or on a solver thread of its own, so the loop never waits.
 * Each loop, robot code submits that cycle's batch and reads the status, which holds the newest finished result. Which result is finished in
 * a given loop depends on timing, so robot code logs the status as an input, and a replay reads the same values.
 * <p>
 * Every method is called from the main loop. Failures never throw: they show in the status.
 */
public interface GTSAMLocalizerRunner extends AutoCloseable {
    /**
     * Starts a localizer, replacing the running one (a restart). The new one has no result until it processes a batch.
     *
     * @param config  the config
     * @param mapText a saved map's text to start from, or an empty text
     */
    void start(GTSAMLocalizerConfig config, String mapText);

    SubmitReport submit(CycleBatch batch);

    RunnerStatus getStatus();

    /** @return the map's text, to save, or an empty text when faulted */
    CompletableFuture<String> exportMap();

    /** @return the map's tags in WPILib's AprilTagFieldLayout JSON format, or an empty text when faulted */
    CompletableFuture<String> exportLayoutJson();

    /** @return every quantity's start value, estimate and standard deviations, for review, or an empty text when faulted */
    CompletableFuture<String> exportCalibrationJson();

    /** @return the estimation report now, whatever the report interval */
    CompletableFuture<EstimationReport> createEstimationReport();

    /**
     * Writes every batch the localizer processes, after the current config and map, to a batch file for the offline tools. Only a replay
     * calls this, so robot code on the robot is unchanged.
     */
    void startWritingBatches(Path path);

    /**
     * For tests: makes the next batch fail inside the native code, which must give a FAULT result.
     */
    void injectNativeFault();

    @Override
    void close();
}
