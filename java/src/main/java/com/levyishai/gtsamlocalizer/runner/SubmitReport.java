package com.levyishai.gtsamlocalizer.runner;

/**
 * What happened to a submitted batch. With a solver thread it depends on how far behind the solver was, so with AdvantageKit, log it with
 * the status.
 *
 * @param wasVisionDropped whether the batch's tag frames and pose candidates were dropped because the solver had fallen behind. Its
 *                         odometry, resets and commands are kept
 * @param wasBatchDropped  whether the whole batch was dropped, because the solver's queue was full, the runner was closed, or the batch
 *                         could not be encoded
 */
public record SubmitReport(boolean wasVisionDropped, boolean wasBatchDropped) {
}
