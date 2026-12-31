package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig;
import com.levyishai.gtsamlocalizer.result.EstimationReport;

import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.CompletableFuture;

/**
 * Runs a localizer for the robot's main loop. {@link GTSAMInlineRunner} solves on the loop's own thread; {@link GTSAMAsyncRunner} solves on
 * a thread of its own, so the loop never waits for a solve; {@link GTSAMCoprocessorRunner} sends the batches to a coprocessor, which solves
 * them. Each cycle, robot code submits that cycle's batch and reads the status, which holds the newest finished result.
 * <p>
 * Call every method from one thread, normally the robot's main loop. No method throws: failures, a missing native library included, show in
 * the status, and {@link GTSAMFallbackPolicy} decides from the status when to use another pose source instead.
 * <p>
 * The exports, the estimation report and the warnings come as futures. Never wait for one on the robot's main loop: read it once it is
 * done. {@link GTSAMCoprocessorRunner} completes its futures only inside {@link #getStatus()}, so waiting for one there would never end.
 * <p>
 * With a solver thread or a coprocessor, which result is finished in a given cycle depends on timing. With AdvantageKit, log the status as
 * an input every cycle, so a replay reads the logged status instead of solving again: {@link RunnerStatus} is a WPILib protobuf type, with
 * the result inside, so it is one field of the inputs.
 */
public interface GTSAMLocalizerRunner extends AutoCloseable {
    /**
     * Starts a new localizer, replacing and freeing the running one. The new localizer has no result until it processes a batch. A config
     * the localizer cannot use, or a missing native library, shows as a fault in the status. A map text that cannot be read is ignored, the
     * localizer starts from the config's tags, and {@link #getWarnings()} says so.
     *
     * @param config  the localizer's settings, read during this call, so later changes to the object have no effect
     * @param mapText an empty text, to start from the config's tags. Only a localizer that goes on learning from an earlier run needs a
     *                map's text, as {@link #exportMap()} gives it. The map's values replace the config's, the cameras' included
     */
    void start(GTSAMLocalizerConfig config, String mapText);

    /**
     * Hands over one cycle's batch, which is solved after every batch submitted before it. Submit one batch per cycle, once it is complete.
     * A runner that drops a whole batch because it has fallen behind keeps the batch's reset, reinitialization request and map freeze for
     * the next batch it takes, unless a later reset replaces the kept one, so a reset is given once. A batch dropped for another reason
     * (the runner is closed, the batch cannot be encoded, or a coprocessor has no session) leaves nothing: no batch is taken after it
     * until the localizer starts again, or the batch itself is the problem.
     *
     * @param batch the cycle's batch, read during this call, so the caller may reuse it afterwards
     * @return what happened to the batch, which with a solver thread depends on timing; the status reports the same of the latest batch
     */
    SubmitReport submit(GTSAMCycleBatch batch);

    /**
     * @return the runner's state now, with the newest finished result, for robot code to use and log every cycle
     */
    RunnerStatus getStatus();

    /**
     * Exports what the running localizer holds as a map's text, with how sure it is of each value, to pass to {@link #start} of a later run
     * that goes on learning. To use the learned tags as they are, as in a match, use {@link #exportLayoutJson()}, which the rest of the robot
     * code and PhotonVision read too. No export changes the localizer, and each export's future completes after every batch submitted before
     * the call is solved. The future may fail once the runner is closed.
     *
     * @return the map's text, or an empty text when no localizer is running, it is faulted, or the export failed
     */
    CompletableFuture<String> exportMap();

    /**
     * @return the learned tags as WPILib AprilTagFieldLayout JSON, which AprilTagFieldLayout and PhotonVision can load, and which a later
     * run's config is made from; or an empty text when no localizer is running, it is faulted, or the export failed
     */
    CompletableFuture<String> exportLayoutJson();

    /**
     * @return every quantity's start value, estimate and standard deviations as JSON, to review before copying values into robot code
     * (nothing is applied automatically), or an empty text when no localizer is running, it is faulted, or the export failed
     */
    CompletableFuture<String> exportCalibrationJson();

    /**
     * @return the estimation report now, regardless of the config's report interval, or null when no localizer is running or the report
     * failed
     */
    CompletableFuture<EstimationReport> createEstimationReport();

    /**
     * @return the running localizer's warnings about its config and map, such as a map text that could not be read, which are fixed when it
     * starts, so reading them once after {@link #start} is enough; an empty list when no localizer is running
     */
    CompletableFuture<List<String>> getWarnings();

    /**
     * Starts writing a batch file for the offline tools: the current config and map, then every batch the localizer processes, each written
     * before it is solved and flushed at once. Call it right after {@link #start}, so the file replays from the same start. A file that
     * cannot be written does not stop the localizer: the reason shows in {@link RunnerStatus#batchFileError()}. Only
     * {@link GTSAMAsyncRunner} writes on a thread of its own; the other runners write in {@link #submit}.
     *
     * @param path the file to create or replace
     */
    void startWritingBatches(Path path);

    /**
     * For tests: makes the next batch fail inside the native code, which must give a faulted result.
     */
    void injectNativeFault();

    /**
     * Stops the runner and frees its localizer and batch file. Batches submitted afterwards are not solved.
     */
    @Override
    void close();
}
