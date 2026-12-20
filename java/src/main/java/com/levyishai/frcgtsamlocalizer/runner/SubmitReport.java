package com.levyishai.frcgtsamlocalizer.runner;

/**
 * What happened to a submitted batch. It depends on how far behind the solver was, so robot code logs it, and a replay can repeat it.
 *
 * @param wasVisionDropped whether the batch's tag frames and pose candidates were dropped, because the solver had fallen behind. Its
 *                         odometry, resets and commands are never dropped this way
 * @param wasBatchDropped  whether the whole batch was dropped, because the solver's queue was full
 */
public record SubmitReport(boolean wasVisionDropped, boolean wasBatchDropped) {
}
