package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;

/**
 * The runner's state, for the robot to log each loop: everything the fallback policy decides from.
 *
 * @param latestResult            the newest finished result, or null before the first one after a start
 * @param latestResultMessage     the same result's bytes, which robot code logs as an input and decodes again in replay, or null
 * @param isStalled               whether batches are waiting and the oldest has waited longer than the stall limit
 * @param isOverloaded            whether the solver's queue filled up and whole batches were dropped, until it drained
 * @param queueDepth              the batches waiting for the solver
 * @param meanSolveTimeSeconds    the mean time of the recent solves, and likewise the next two
 * @param droppedVisionCycleCount the cycles whose tag frames and candidates were dropped, since the runner was created
 * @param droppedBatchCount       the whole batches dropped, since the runner was created
 * @param faultCode               a failure on the Java side, or NONE
 * @param faultMessage            what failed, or an empty text
 * @param batchFileError          why writing the batch file stopped, or an empty text
 */
public record RunnerStatus(GTSAMLocalizerResult latestResult, byte[] latestResultMessage, boolean isStalled, boolean isOverloaded, int queueDepth,
                           double meanSolveTimeSeconds, double p99SolveTimeSeconds, double maximumSolveTimeSeconds,
                           long droppedVisionCycleCount, long droppedBatchCount, FaultCode faultCode, String faultMessage,
                           String batchFileError) {
}
